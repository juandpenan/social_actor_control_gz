#ifndef SOCIAL_ACTOR_CONTROL_GZ__ACTOR_COMMAND_HPP_
#define SOCIAL_ACTOR_CONTROL_GZ__ACTOR_COMMAND_HPP_

#include <string>

namespace social_actor_control_gz
{

enum class ActorCommandType
{
  Start,
  Stop,
  Reset
};

struct ActorCommand
{
  std::string actorName;
  ActorCommandType command{ActorCommandType::Start};
};

struct CommandResult
{
  bool success{false};
  std::string message;
};

const char *ToString(ActorCommandType _command);
bool ParseCommand(const std::string &_command, ActorCommandType &_out);

}  // namespace social_actor_control_gz

#endif  // SOCIAL_ACTOR_CONTROL_GZ__ACTOR_COMMAND_HPP_
