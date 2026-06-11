#include "social_actor_control_gz/actor_trajectory.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace social_actor_control_gz
{
namespace
{
double Clamp(double _value, double _min, double _max)
{
  return std::max(_min, std::min(_value, _max));
}

gz::math::Pose3d InterpolatePose(
  const gz::math::Pose3d &_from,
  const gz::math::Pose3d &_to,
  double _ratio)
{
  const auto ratio = Clamp(_ratio, 0.0, 1.0);
  gz::math::Vector3d pos =
    _from.Pos() + (_to.Pos() - _from.Pos()) * ratio;
  gz::math::Quaterniond rot = gz::math::Quaterniond::Slerp(
    ratio, _from.Rot(), _to.Rot(), true);
  return {pos, rot};
}

double NormalizeTime(double _elapsed, double _start, double _end, bool _loop)
{
  if (_elapsed <= _start)
  {
    return _start;
  }

  if (_elapsed >= _end)
  {
    if (!_loop)
    {
      return _end;
    }

    const auto duration = _end - _start;
    if (duration <= 0.0)
    {
      return _start;
    }

    return _start + std::fmod(_elapsed - _start, duration);
  }

  return _elapsed;
}
}  // namespace

bool ActorTrajectory::Valid() const
{
  return !this->waypoints.empty();
}

double ActorTrajectory::StartTime() const
{
  return this->Valid() ? this->waypoints.front().time : 0.0;
}

double ActorTrajectory::EndTime() const
{
  return this->Valid() ? this->waypoints.back().time : 0.0;
}

double ActorTrajectory::Duration() const
{
  return std::max(0.0, this->EndTime() - this->StartTime());
}

gz::math::Pose3d ActorTrajectory::PoseAt(double _elapsed) const
{
  if (this->waypoints.empty())
  {
    return gz::math::Pose3d::Zero;
  }

  if (this->waypoints.size() == 1U)
  {
    return this->waypoints.front().pose;
  }

  const auto localTime = NormalizeTime(
    _elapsed, this->StartTime(), this->EndTime(), this->loop);

  if (localTime <= this->StartTime())
  {
    return this->waypoints.front().pose;
  }

  if (localTime >= this->EndTime())
  {
    return this->waypoints.back().pose;
  }

  auto next = std::upper_bound(
    this->waypoints.begin(), this->waypoints.end(), localTime,
    [](double _time, const ActorWaypoint &_waypoint)
    {
      return _time < _waypoint.time;
    });

  if (next == this->waypoints.begin())
  {
    return next->pose;
  }

  const auto prev = next - 1;
  const auto segmentDuration = next->time - prev->time;
  if (segmentDuration <= 0.0)
  {
    return next->pose;
  }

  return InterpolatePose(
    prev->pose, next->pose, (localTime - prev->time) / segmentDuration);
}

double ActorTrajectory::AnimationTimeAt(double _elapsed) const
{
  if (!this->Valid())
  {
    return 0.0;
  }

  return NormalizeTime(
    _elapsed, this->StartTime(), this->EndTime(), this->loop);
}

ActorTrajectory MakeTrajectory(
  const std::string &_animationName,
  bool _loop,
  std::vector<ActorWaypoint> _waypoints)
{
  std::sort(
    _waypoints.begin(), _waypoints.end(),
    [](const ActorWaypoint &_lhs, const ActorWaypoint &_rhs)
    {
      return _lhs.time < _rhs.time;
    });

  ActorTrajectory trajectory;
  trajectory.animationName = _animationName;
  trajectory.loop = _loop;
  trajectory.waypoints = std::move(_waypoints);
  return trajectory;
}

}  // namespace social_actor_control_gz
