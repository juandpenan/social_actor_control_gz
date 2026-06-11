#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <functional>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/convert/Pose.hh>
#include <gz/msgs/pose_v.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/msgs/world_control.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Actor.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Actor.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/transport/Node.hh>

#include "social_actor_control_gz/actor_command.hpp"
#include "social_actor_control_gz/actor_trajectory.hpp"

namespace social_actor_control_gz
{
namespace
{
using gz::sim::components::Actor;
using gz::sim::components::Name;
using gz::sim::components::Pose;

double Seconds(std::chrono::steady_clock::duration _duration)
{
  return std::chrono::duration<double>(_duration).count();
}

std::chrono::steady_clock::duration DurationFromSeconds(double _seconds)
{
  return std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(_seconds));
}

std::string JsonEscape(const std::string &_value)
{
  std::string escaped;
  escaped.reserve(_value.size());
  for (const auto ch : _value)
  {
    if (ch == '"' || ch == '\\')
    {
      escaped.push_back('\\');
    }
    escaped.push_back(ch);
  }
  return escaped;
}

std::string JsonResponse(const CommandResult &_result)
{
  std::ostringstream stream;
  stream << "{\"success\":" << (_result.success ? "true" : "false")
         << ",\"message\":\"" << JsonEscape(_result.message) << "\"}";
  return stream.str();
}

std::optional<std::string> ExtractJsonString(
  const std::string &_json,
  const std::string &_key)
{
  const auto key = "\"" + _key + "\"";
  auto keyPos = _json.find(key);
  if (keyPos == std::string::npos)
  {
    return std::nullopt;
  }

  auto colon = _json.find(':', keyPos + key.size());
  if (colon == std::string::npos)
  {
    return std::nullopt;
  }

  auto firstQuote = _json.find('"', colon + 1);
  if (firstQuote == std::string::npos)
  {
    return std::nullopt;
  }

  std::string value;
  bool escaped = false;
  for (auto i = firstQuote + 1; i < _json.size(); ++i)
  {
    const auto ch = _json[i];
    if (escaped)
    {
      value.push_back(ch);
      escaped = false;
      continue;
    }
    if (ch == '\\')
    {
      escaped = true;
      continue;
    }
    if (ch == '"')
    {
      return value;
    }
    value.push_back(ch);
  }

  return std::nullopt;
}

std::optional<ActorCommand> ParseJsonCommand(const std::string &_json)
{
  auto actorName = ExtractJsonString(_json, "actor_name");
  auto commandText = ExtractJsonString(_json, "command");
  if (!actorName || !commandText)
  {
    return std::nullopt;
  }

  ActorCommandType command;
  if (!ParseCommand(*commandText, command))
  {
    return std::nullopt;
  }

  return ActorCommand{*actorName, command};
}

ActorTrajectory TrajectoryFromSdfActor(const sdf::Actor &_actor)
{
  for (uint64_t trajIdx = 0; trajIdx < _actor.TrajectoryCount(); ++trajIdx)
  {
    const auto *trajectory = _actor.TrajectoryByIndex(trajIdx);
    if (trajectory == nullptr || trajectory->WaypointCount() == 0)
    {
      continue;
    }

    std::vector<ActorWaypoint> waypoints;
    waypoints.reserve(trajectory->WaypointCount());
    for (uint64_t wpIdx = 0; wpIdx < trajectory->WaypointCount(); ++wpIdx)
    {
      const auto *waypoint = trajectory->WaypointByIndex(wpIdx);
      if (waypoint != nullptr)
      {
        waypoints.push_back({waypoint->Time(), waypoint->Pose()});
      }
    }

    if (!waypoints.empty())
    {
      return MakeTrajectory(trajectory->Type(), _actor.ScriptLoop(), waypoints);
    }
  }

  return {};
}
}  // namespace

class ActorControlSystem:
  public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate
{
  struct ActorState
  {
    gz::sim::Entity entity{gz::sim::kNullEntity};
    gz::sim::Actor actor;
    ActorTrajectory trajectory;
    gz::math::Pose3d initialTrajectoryPose{gz::math::Pose3d::Zero};
    gz::math::Pose3d lastCommandedPose{gz::math::Pose3d::Zero};
    bool active{false};
    bool configuredAutostart{false};
    double startSimTime{0.0};
    double elapsedAtStop{0.0};
  };

  public: void Configure(
    const gz::sim::Entity &_entity,
    const std::shared_ptr<const sdf::Element> &_sdf,
    gz::sim::EntityComponentManager &_ecm,
    gz::sim::EventManager &/*_eventMgr*/) override
  {
    this->worldName = "default";
    if (auto name = _ecm.Component<Name>(_entity); name != nullptr)
    {
      this->worldName = name->Data();
    }

    this->defaultAutostart = false;
    if (_sdf && _sdf->HasElement("autostart"))
    {
      this->defaultAutostart = _sdf->Get<bool>("autostart");
    }

    this->AdvertiseGenericService();
    this->posePub = this->node.Advertise<gz::msgs::Pose_V>(
      "/world/" + this->worldName + "/actor_control/pose");
  }

  public: void PreUpdate(
    const gz::sim::UpdateInfo &_info,
    gz::sim::EntityComponentManager &_ecm) override
  {
    if (!this->actorsCached)
    {
      this->actorsCached = this->CacheActors(_ecm);
      if (this->actorsCached)
      {
        this->AdvertiseActorServices();
      }
    }

    const auto simSeconds = Seconds(_info.simTime);
    this->ApplyQueuedCommands(simSeconds);

    for (auto &[name, actorState] : this->actors)
    {
      if (!actorState.trajectory.Valid())
      {
        continue;
      }

      if (!actorState.active)
      {
        this->SetActorPose(
          _ecm, actorState,
          actorState.trajectory.PoseAt(actorState.elapsedAtStop));
        actorState.actor.SetAnimationName(
          _ecm, actorState.trajectory.animationName);
        actorState.actor.SetAnimationTime(
          _ecm,
          DurationFromSeconds(
            actorState.trajectory.AnimationTimeAt(actorState.elapsedAtStop)));
        continue;
      }

      if (_info.paused)
      {
        continue;
      }

      const auto elapsed = simSeconds - actorState.startSimTime;
      actorState.elapsedAtStop = elapsed;
      this->SetActorPose(
        _ecm, actorState, actorState.trajectory.PoseAt(elapsed));
      actorState.actor.SetAnimationName(_ecm, actorState.trajectory.animationName);
      actorState.actor.SetAnimationTime(
        _ecm,
        DurationFromSeconds(actorState.trajectory.AnimationTimeAt(elapsed)));

      if (!actorState.trajectory.loop &&
          elapsed >= actorState.trajectory.EndTime())
      {
        actorState.active = false;
        actorState.elapsedAtStop = actorState.trajectory.EndTime();
      }
    }

    this->PublishActorPoses(_ecm);
  }

  private: bool CacheActors(gz::sim::EntityComponentManager &_ecm)
  {
    bool foundActor = false;
    _ecm.Each<Actor, Name>(
      [this, &foundActor, &_ecm](const gz::sim::Entity &_entity,
                                 const Actor *_actorComponent,
                                 const Name *_nameComponent)
      {
        const auto actorName = _nameComponent->Data();
        auto trajectory = TrajectoryFromSdfActor(_actorComponent->Data());

        ActorState state;
        state.entity = _entity;
        state.actor = gz::sim::Actor(_entity);
        state.trajectory = std::move(trajectory);
        if (auto pose = state.actor.Pose(_ecm); pose.has_value())
        {
          state.initialTrajectoryPose = *pose;
        }
        state.configuredAutostart = this->defaultAutostart;
        state.active = this->defaultAutostart && state.trajectory.Valid();
        state.startSimTime = 0.0;
        state.elapsedAtStop = 0.0;

        this->actors.emplace(actorName, std::move(state));
        foundActor = true;
        return true;
      });
    return foundActor;
  }

  private: void SetActorPose(
    gz::sim::EntityComponentManager &_ecm,
    ActorState &_actorState,
    const gz::math::Pose3d &_pose)
  {
    // gz-sim renders actors at: components::Pose + components::TrajectoryPose
    // Keep Pose as the initial anchor and set TrajectoryPose to the offset.
    auto trajectoryPose =
      _actorState.initialTrajectoryPose.Inverse() * _pose;
    _actorState.actor.SetTrajectoryPose(_ecm, trajectoryPose);
    _actorState.lastCommandedPose = _pose;
  }

  private: void PublishActorPoses(gz::sim::EntityComponentManager &/*_ecm*/)
  {
    if (!this->posePub.Valid())
    {
      return;
    }

    gz::msgs::Pose_V poses;
    for (const auto &[actorName, actorState] : this->actors)
    {
      auto *pose = poses.add_pose();
      pose->set_name(actorName);
      pose->set_id(actorState.entity);
      gz::msgs::Set(pose, actorState.lastCommandedPose);
    }

    this->posePub.Publish(poses);
  }

  private: void AdvertiseGenericService()
  {
    const auto genericService =
      "/world/" + this->worldName + "/actor_control";
    this->node.Advertise<gz::msgs::StringMsg, gz::msgs::StringMsg>(
      genericService,
      [this](const gz::msgs::StringMsg &_request,
             gz::msgs::StringMsg &_reply)
      {
        const auto parsed = ParseJsonCommand(_request.data());
        if (!parsed)
        {
          _reply.set_data(JsonResponse(
            {false, "expected JSON with actor_name and command"}));
          return true;
        }

        _reply.set_data(JsonResponse(this->EnqueueCommand(*parsed)));
        return true;
      });
  }

  private: void AdvertiseActorServices()
  {
    for (const auto &[actorName, actorState] : this->actors)
    {
      (void)actorState;
      this->AdvertiseControlWorldService(actorName, ActorCommandType::Start);
      this->AdvertiseControlWorldService(actorName, ActorCommandType::Stop);
      this->AdvertiseControlWorldService(actorName, ActorCommandType::Reset);
    }
  }

  private: void AdvertiseControlWorldService(
    const std::string &_actorName,
    ActorCommandType _command)
  {
    const auto service = "/world/" + this->worldName + "/actors/" +
      _actorName + "/" + ToString(_command);

    this->node.Advertise<gz::msgs::WorldControl, gz::msgs::Boolean>(
      service,
      [this, _actorName, _command](
        const gz::msgs::WorldControl &/*_request*/,
        gz::msgs::Boolean &_reply)
      {
        const auto result = this->EnqueueCommand({_actorName, _command});
        _reply.set_data(result.success);
        return true;
      });
  }

  private: CommandResult EnqueueCommand(const ActorCommand &_command)
  {
    if (this->actors.find(_command.actorName) == this->actors.end())
    {
      return {false, "unknown actor: " + _command.actorName};
    }

    if (!this->actors.at(_command.actorName).trajectory.Valid())
    {
      return {false, "actor has no SDF trajectory: " + _command.actorName};
    }

    std::lock_guard<std::mutex> lock(this->commandMutex);
    this->commands.push_back(_command);

    return {
      true,
      std::string("queued ") + ToString(_command.command) +
        " for actor " + _command.actorName};
  }

  private: void ApplyQueuedCommands(double _simSeconds)
  {
    std::deque<ActorCommand> localCommands;
    {
      std::lock_guard<std::mutex> lock(this->commandMutex);
      localCommands.swap(this->commands);
    }

    for (const auto &command : localCommands)
    {
      auto actorIt = this->actors.find(command.actorName);
      if (actorIt == this->actors.end())
      {
        continue;
      }

      auto &actorState = actorIt->second;
      switch (command.command)
      {
        case ActorCommandType::Start:
          actorState.active = true;
          actorState.startSimTime = _simSeconds - actorState.elapsedAtStop;
          break;
        case ActorCommandType::Stop:
          actorState.active = false;
          actorState.elapsedAtStop =
            std::max(0.0, _simSeconds - actorState.startSimTime);
          break;
        case ActorCommandType::Reset:
          actorState.active = false;
          actorState.startSimTime = _simSeconds;
          actorState.elapsedAtStop = 0.0;
          break;
      }
    }
  }

  private: std::string worldName{"default"};
  private: bool defaultAutostart{false};
  private: gz::transport::Node node;
  private: gz::transport::Node::Publisher posePub;
  private: std::unordered_map<std::string, ActorState> actors;
  private: bool actorsCached{false};
  private: std::mutex commandMutex;
  private: std::deque<ActorCommand> commands;
};

}  // namespace social_actor_control_gz

GZ_ADD_PLUGIN(
  social_actor_control_gz::ActorControlSystem,
  gz::sim::System,
  gz::sim::ISystemConfigure,
  gz::sim::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(
  social_actor_control_gz::ActorControlSystem,
  "social_actor_control_gz::ActorControlSystem")
