// Copyright 2026 PickNik Inc.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the PickNik Inc. nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include <factory_sim/get_joint_state_from_topic.hpp>
#include <factory_sim/is_bracket_pick_start_current.hpp>
#include <factory_sim/is_lookahead_enabled.hpp>
#include <factory_sim/pad_planning_scene_for_motion.hpp>
#include <factory_sim/register_point_clouds_from_yaw_seeds.hpp>
#include <moveit_pro_behavior_interface/shared_resources_node_loader.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace factory_sim
{
class PickBehaviorsLoader final : public moveit_pro::behaviors::SharedResourcesNodeLoaderBase
{
public:
  void registerBehaviors(BT::BehaviorTreeFactory& factory,
                         const std::shared_ptr<moveit_pro::behaviors::BehaviorContext>& resources) override
  {
    moveit_pro::behaviors::registerBehavior<PadPlanningSceneForMotion>(factory, "PadPlanningSceneForMotion", resources);
    moveit_pro::behaviors::registerBehavior<IsBracketPickStartCurrent>(factory, "IsBracketPickStartCurrent");
    moveit_pro::behaviors::registerBehavior<IsLookaheadEnabled>(factory, "IsLookaheadEnabled");
    moveit_pro::behaviors::registerBehavior<GetJointStateFromTopic>(factory, "GetJointStateFromTopic", resources);
    moveit_pro::behaviors::registerBehavior<RegisterPointCloudsFromYawSeeds>(factory, "RegisterPointCloudsFromYawSeeds",
                                                                             resources);
  }
};
}  // namespace factory_sim

PLUGINLIB_EXPORT_CLASS(factory_sim::PickBehaviorsLoader, moveit_pro::behaviors::SharedResourcesNodeLoaderBase);
