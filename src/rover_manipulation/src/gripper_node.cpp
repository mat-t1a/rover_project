// gripper_node: gripper of Armando in simulation, attach and detach of the samples from the
// contact sensor.
//
// The gripper is commanded directly through its position controller (no other interface):
//   /armando_gripper_controller/commands (std_msgs/Float64MultiArray, actuator position)
// This node only watches those commands and the contact sensors of palm and fingers:
//   command <= close_threshold and contact with a model <sample_prefix>*
//       -> DetachableJoint attach of that model (/armando/gripper/<model>/attach)
//   command >= open_threshold with a model attached
//       -> DetachableJoint detach (/armando/gripper/<model>/detach)
//   ~/attached (std_msgs/String, transient local): attached model, "" when none
// Attach/detach with std_msgs/Empty on the DetachableJoint topics, as in the Robotics Lab class
// reference, triggered by the contact.
#include <chrono>
#include <map>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "ros_gz_interfaces/msg/contacts.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

class GripperNode : public rclcpp::Node
{
public:
  GripperNode()
  : Node("gripper")
  {
    close_threshold_ = declare_parameter<double>("close_threshold", 0.0);
    open_threshold_ = declare_parameter<double>("open_threshold", 0.5);
    sample_prefix_ = declare_parameter<std::string>("sample_prefix", "sample_");
    joint_prefix_ = declare_parameter<std::string>("detachable_joint_prefix", "/armando/gripper/");

    attached_pub_ = create_publisher<std_msgs::msg::String>(
      "~/attached", rclcpp::QoS(1).transient_local());
    attached_pub_->publish(std_msgs::msg::String());
    command_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      declare_parameter<std::string>("command_topic", "/armando_gripper_controller/commands"), 10,
      [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr msg) {command(*msg);});
    contact_sub_ = create_subscription<ros_gz_interfaces::msg::Contacts>(
      declare_parameter<std::string>("contact_topic", "/armando/gripper/contact"), 10,
      [this](ros_gz_interfaces::msg::Contacts::ConstSharedPtr msg) {contact(*msg);});
  }

private:
  // Track whether the gripper is closing; detach the sample when it opens
  void command(const std_msgs::msg::Float64MultiArray & msg)
  {
    closing_ = msg.data[0] <= close_threshold_;
    if (msg.data[0] >= open_threshold_ && !attached_.empty()) {
      detachableJoint(attached_, "detach");
      RCLCPP_INFO(get_logger(), "Detached %s", attached_.c_str());
      attached_.clear();
      attached_pub_->publish(std_msgs::msg::String());
    }
  }

  // Attach the first sample touched while the gripper is closing
  void contact(const ros_gz_interfaces::msg::Contacts & msg)
  {
    if (!closing_ || !attached_.empty()) {
      return;
    }
    for (const auto & contact : msg.contacts) {
      for (const auto & entity : {contact.collision1, contact.collision2}) {
        const std::string model = entity.name.substr(0, entity.name.find("::"));
        if (model.rfind(sample_prefix_, 0) == 0) {
          detachableJoint(model, "attach");
          RCLCPP_INFO(get_logger(), "Contact with %s: attached", model.c_str());
          attached_ = model;
          attached_pub_->publish(std_msgs::msg::String().set__data(model));
          return;
        }
      }
    }
  }

  // Publish attach | detach to the DetachableJoint of a model (after the bridge matches)
  void detachableJoint(const std::string & model, const std::string & command)
  {
    const std::string topic = joint_prefix_ + model + "/" + command;
    auto & publisher = joint_pubs_[topic];
    if (!publisher) {
      publisher = create_publisher<std_msgs::msg::Empty>(topic, 10);
    }
    const auto deadline = std::chrono::steady_clock::now() + 1s;
    while (publisher->get_subscription_count() == 0 &&
      std::chrono::steady_clock::now() < deadline)
    {
      rclcpp::sleep_for(10ms);
    }
    publisher->publish(std_msgs::msg::Empty());
  }

  double close_threshold_, open_threshold_;
  std::string sample_prefix_, joint_prefix_;
  bool closing_{false};
  std::string attached_;
  std::map<std::string, rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr> joint_pubs_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr attached_pub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr command_sub_;
  rclcpp::Subscription<ros_gz_interfaces::msg::Contacts>::SharedPtr contact_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GripperNode>());
  rclcpp::shutdown();
  return 0;
}
