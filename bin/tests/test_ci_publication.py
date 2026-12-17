"""Contracts for jobs that share the gh-pages branch."""

from pathlib import Path
import re
import json
import os
import subprocess
import textwrap

from pytest import mark

ROOT = Path(__file__).resolve().parents[2]


def test_dependency_gate_verifies_pinned_upstream():
    workflow = (ROOT / ".github/workflows/ci.yaml").read_text()
    job = workflow.split("  validate-workspace-dependencies:\n", 1)[1]
    step = job.split("      - name: Validate dependency policy\n", 1)[1].split(
        "      - name:", 1
    )[0]
    assert (
        "run: python3 bin/validate_workspace_dependencies.py --verify-upstream" in step
    )
    assert "GITHUB_TOKEN: ${{ github.token }}" in step
    assert "continue-on-error:" not in step


def test_pages_writers_share_a_repository_wide_lock():
    """Different PRs must not push the same branch concurrently."""
    groups = []
    for filename, job in (
        ("ci.yaml", "publish-and-comment"),
        ("cleanup-pr-reports.yaml", "cleanup-reports"),
    ):
        workflow = (ROOT / ".github/workflows" / filename).read_text()
        section = re.split(
            r"\n  [a-z][a-z0-9-]*:", workflow.split(f"  {job}:", 1)[1], maxsplit=1
        )[0]
        match = re.search(r"group: (.+)", section)
        assert match is not None
        group = match.group(1)
        groups.append(group)
        assert "${{" not in group
        assert "cancel-in-progress: false" in section
        assert "queue: max" in section
    assert groups[0] == groups[1]


@mark.parametrize("state", ["open", "closed"])
def test_cleanup_rechecks_live_pr_state_after_queueing(state):
    workflow = (ROOT / ".github/workflows/cleanup-pr-reports.yaml").read_text()
    step = workflow.split("      - name: Check current PR state\n", 1)[1].split(
        "      - name: Check out gh-pages\n", 1
    )[0]
    script = textwrap.dedent(step.split("          script: |\n", 1)[1])
    harness = """
const context = {repo: {owner: 'Example', repo: 'workspace'}, issue: {number: 894}};
const github = {rest: {pulls: {get: async (args) => {
  if (args.pull_number !== 894) throw Error('wrong PR');
  return {data: {state: process.env.PR_STATE}};
}}}};
const core = {setOutput: (name, value) => console.log(`${name}=${value}`)};
(async () => { SCRIPT })().catch(e => {console.error(e); process.exit(1);});
""".replace(
        "SCRIPT", script
    )
    result = subprocess.run(
        ["node", "-e", harness],
        capture_output=True,
        text=True,
        check=True,
        env={**os.environ, "PR_STATE": state},
    )
    assert f"closed={str(state == 'closed').lower()}" in result.stdout
    for name in ("Check out gh-pages", "Remove pr-<num>/ subtree"):
        guarded = workflow.split(f"      - name: {name}\n", 1)[1].split(
            "      - name:", 1
        )[0]
        assert "if: steps.current-pr.outputs.closed == 'true'" in guarded
    assert "pull-requests: read" in workflow


@mark.parametrize("outcome", ["success", "failure", "cancelled", "skipped"])
def test_report_comment_links_only_published_pages(outcome):
    workflow = (ROOT / ".github/workflows/ci.yaml").read_text()
    step = workflow.split("      - name: Post PR comment\n", 1)[1].split(
        "\n  ensure-no-ssh-in-gitmodules:", 1
    )[0]
    script = textwrap.dedent(step.split("          script: |\n", 1)[1])
    harness = """
const context = {repo: {owner: 'Example', repo: 'workspace'}, runId: 123, issue: {number: 894}};
const github = {rest: {issues: {createComment: async ({body}) => console.log(body)}}};
(async () => { SCRIPT })().catch(e => {console.error(e); process.exit(1);});
""".replace(
        "SCRIPT", script
    )
    result = subprocess.run(
        ["node", "-e", harness],
        capture_output=True,
        text=True,
        check=True,
        env={
            **os.environ,
            "BASE": "pr-894/run-123",
            "DEPLOY_OUTCOME": outcome,
            "STATUS_MAP": json.dumps(
                {"lab_sim": {"jazzy": {"status": "passed", "passed": 31}}}
            ),
        },
    )
    assert "31 passed" in result.stdout
    assert ("github.io" in result.stdout) is (outcome == "success")
    assert "https://github.com/Example/workspace/actions/runs/123" in result.stdout
    if outcome == "success":
        assert "unverified Pages link" in result.stdout
        assert "pushed to gh-pages" in result.stdout
        assert "view HTML report</a>" not in result.stdout
    else:
        assert "not pushed to gh-pages" in result.stdout
