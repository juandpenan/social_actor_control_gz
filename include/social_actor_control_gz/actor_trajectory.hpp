#ifndef SOCIAL_ACTOR_CONTROL_GZ__ACTOR_TRAJECTORY_HPP_
#define SOCIAL_ACTOR_CONTROL_GZ__ACTOR_TRAJECTORY_HPP_

#include <cstddef>
#include <string>
#include <vector>

#include <gz/math/Pose3.hh>

namespace social_actor_control_gz
{

struct ActorWaypoint
{
  double time{0.0};
  gz::math::Pose3d pose{gz::math::Pose3d::Zero};
};

struct ActorTrajectory
{
  std::string animationName;
  bool loop{false};
  std::vector<ActorWaypoint> waypoints;

  bool Valid() const;
  double StartTime() const;
  double EndTime() const;
  double Duration() const;
  gz::math::Pose3d PoseAt(double _elapsed) const;
  double AnimationTimeAt(double _elapsed) const;
};

ActorTrajectory MakeTrajectory(
  const std::string &_animationName,
  bool _loop,
  std::vector<ActorWaypoint> _waypoints);

}  // namespace social_actor_control_gz

#endif  // SOCIAL_ACTOR_CONTROL_GZ__ACTOR_TRAJECTORY_HPP_
