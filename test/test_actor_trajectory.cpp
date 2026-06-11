#include "social_actor_control_gz/actor_trajectory.hpp"

#include <gtest/gtest.h>

using social_actor_control_gz::ActorWaypoint;
using social_actor_control_gz::MakeTrajectory;

namespace
{
constexpr double kTolerance = 1e-6;

void ExpectPosition(
  const gz::math::Pose3d &_pose, double _x, double _y, double _z)
{
  EXPECT_NEAR(_x, _pose.Pos().X(), kTolerance);
  EXPECT_NEAR(_y, _pose.Pos().Y(), kTolerance);
  EXPECT_NEAR(_z, _pose.Pos().Z(), kTolerance);
}
}  // namespace

TEST(ActorTrajectory, ClampsBeforeFirstWaypoint)
{
  auto trajectory = MakeTrajectory(
    "walk", false,
    {
      {2.0, gz::math::Pose3d(1, 0, 0, 0, 0, 0)},
      {4.0, gz::math::Pose3d(3, 0, 0, 0, 0, 0)},
    });

  ExpectPosition(trajectory.PoseAt(0.5), 1.0, 0.0, 0.0);
}

TEST(ActorTrajectory, InterpolatesBetweenWaypoints)
{
  auto trajectory = MakeTrajectory(
    "walk", false,
    {
      {0.0, gz::math::Pose3d(0, 0, 0, 0, 0, 0)},
      {10.0, gz::math::Pose3d(10, 5, 0, 0, 0, 0)},
    });

  ExpectPosition(trajectory.PoseAt(2.5), 2.5, 1.25, 0.0);
}

TEST(ActorTrajectory, ClampsAfterFinalWaypoint)
{
  auto trajectory = MakeTrajectory(
    "walk", false,
    {
      {0.0, gz::math::Pose3d(0, 0, 0, 0, 0, 0)},
      {2.0, gz::math::Pose3d(0, 2, 0, 0, 0, 0)},
    });

  ExpectPosition(trajectory.PoseAt(10.0), 0.0, 2.0, 0.0);
}

TEST(ActorTrajectory, LoopsAfterFinalWaypoint)
{
  auto trajectory = MakeTrajectory(
    "walk", true,
    {
      {0.0, gz::math::Pose3d(0, 0, 0, 0, 0, 0)},
      {4.0, gz::math::Pose3d(4, 0, 0, 0, 0, 0)},
    });

  ExpectPosition(trajectory.PoseAt(5.0), 1.0, 0.0, 0.0);
}

TEST(ActorTrajectory, SortsWaypoints)
{
  auto trajectory = MakeTrajectory(
    "walk", false,
    {
      {10.0, gz::math::Pose3d(10, 0, 0, 0, 0, 0)},
      {0.0, gz::math::Pose3d(0, 0, 0, 0, 0, 0)},
    });

  ExpectPosition(trajectory.PoseAt(5.0), 5.0, 0.0, 0.0);
}
