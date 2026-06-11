/// \brief ROS 2 ↔ gz-transport bridge node for actor control.
///
/// Exposes a single ROS 2 service (`/actor_control`) using the
/// `social_actor_control_interfaces/srv/ActorCommand` type.
/// Internally calls the Gazebo plugin's gz-transport service
/// (`/world/{world}/actor_control`) using JSON-over-StringMsg.

#include <chrono>
#include <memory>
#include <sstream>
#include <string>

#include <gz/msgs/stringmsg.pb.h>
#include <gz/transport/Node.hh>

#include <rclcpp/rclcpp.hpp>
#include <social_actor_control_interfaces/srv/actor_command.hpp>

namespace social_actor_control_gz
{

class ActorControlBridgeNode : public rclcpp::Node
{
public:
  ActorControlBridgeNode()
  : Node("actor_control_bridge")
  {
    this->declare_parameter<std::string>("world_name", "restaurant_patio");
    this->world_name_ = this->get_parameter("world_name").as_string();

    this->gz_service_ = "/world/" + this->world_name_ + "/actor_control";

    this->ros_service_ = this->create_service<
      social_actor_control_interfaces::srv::ActorCommand>(
      "actor_control",
      std::bind(
        &ActorControlBridgeNode::HandleActorCommand, this,
        std::placeholders::_1, std::placeholders::_2));

    RCLCPP_INFO(
      this->get_logger(),
      "Actor control bridge ready. ROS service: /actor_control → "
      "gz-transport: %s", this->gz_service_.c_str());
  }

private:
  void HandleActorCommand(
    const social_actor_control_interfaces::srv::ActorCommand::Request::SharedPtr _request,
    social_actor_control_interfaces::srv::ActorCommand::Response::SharedPtr _response)
  {
    // Map the uint8 command to a string
    std::string command_str;
    switch (_request->command)
    {
      case social_actor_control_interfaces::srv::ActorCommand::Request::START:
        command_str = "start";
        break;
      case social_actor_control_interfaces::srv::ActorCommand::Request::STOP:
        command_str = "stop";
        break;
      case social_actor_control_interfaces::srv::ActorCommand::Request::RESET:
        command_str = "reset";
        break;
      default:
        _response->success = false;
        _response->message = "Unknown command: " +
          std::to_string(_request->command);
        return;
    }

    // Build JSON request for the Gazebo plugin
    std::ostringstream json;
    json << "{\"actor_name\":\"" << _request->actor_name
         << "\",\"command\":\"" << command_str << "\"}";

    gz::msgs::StringMsg gz_request;
    gz_request.set_data(json.str());

    gz::msgs::StringMsg gz_reply;
    bool result = false;
    const unsigned int timeout_ms = 3000;

    RCLCPP_DEBUG(
      this->get_logger(),
      "Calling gz service %s with: %s",
      this->gz_service_.c_str(), json.str().c_str());

    result = this->gz_node_.Request(
      this->gz_service_, gz_request, timeout_ms, gz_reply, result);

    if (!result)
    {
      _response->success = false;
      _response->message =
        "gz-transport service call failed (timeout or unavailable): " +
        this->gz_service_;
      RCLCPP_WARN(this->get_logger(), "%s", _response->message.c_str());
      return;
    }

    // Parse the JSON response from the plugin:
    // {"success":true/false,"message":"..."}
    const auto &reply_data = gz_reply.data();

    // Simple parsing — look for "success":true/false
    _response->success = reply_data.find("\"success\":true") !=
      std::string::npos;

    // Extract message field
    auto msg_pos = reply_data.find("\"message\":\"");
    if (msg_pos != std::string::npos)
    {
      auto start = msg_pos + 11;  // length of "message":"
      auto end = reply_data.find('"', start);
      if (end != std::string::npos)
      {
        _response->message = reply_data.substr(start, end - start);
      }
    }

    if (_response->success)
    {
      RCLCPP_INFO(
        this->get_logger(), "Actor '%s' → %s: %s",
        _request->actor_name.c_str(), command_str.c_str(),
        _response->message.c_str());
    }
    else
    {
      RCLCPP_WARN(
        this->get_logger(), "Actor '%s' → %s failed: %s",
        _request->actor_name.c_str(), command_str.c_str(),
        _response->message.c_str());
    }
  }

  std::string world_name_;
  std::string gz_service_;
  gz::transport::Node gz_node_;
  rclcpp::Service<social_actor_control_interfaces::srv::ActorCommand>::SharedPtr
    ros_service_;
};

}  // namespace social_actor_control_gz

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(
    std::make_shared<social_actor_control_gz::ActorControlBridgeNode>());
  rclcpp::shutdown();
  return 0;
}
