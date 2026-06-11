#include "social_actor_control_gz/actor_command.hpp"

#include <algorithm>
#include <cctype>

namespace social_actor_control_gz
{

const char *ToString(ActorCommandType _command)
{
  switch (_command)
  {
    case ActorCommandType::Start:
      return "start";
    case ActorCommandType::Stop:
      return "stop";
    case ActorCommandType::Reset:
      return "reset";
  }
  return "unknown";
}

bool ParseCommand(const std::string &_command, ActorCommandType &_out)
{
  std::string command = _command;
  std::transform(
    command.begin(), command.end(), command.begin(),
    [](unsigned char _char)
    {
      return static_cast<char>(std::tolower(_char));
    });

  if (command == "start" || command == "1")
  {
    _out = ActorCommandType::Start;
    return true;
  }
  if (command == "stop" || command == "2")
  {
    _out = ActorCommandType::Stop;
    return true;
  }
  if (command == "reset" || command == "3")
  {
    _out = ActorCommandType::Reset;
    return true;
  }

  return false;
}

}  // namespace social_actor_control_gz
