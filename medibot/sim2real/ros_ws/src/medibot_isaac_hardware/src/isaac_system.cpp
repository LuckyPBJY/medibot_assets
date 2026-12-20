#include <chrono>
#include <cmath>
#include <limits>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace medibot_isaac_hardware {
class IsaacSystem : public hardware_interface::SystemInterface {
 public:
  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override {
    if (SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS)
      return hardware_interface::CallbackReturn::ERROR;
    const size_t n = info_.joints.size();
    if (n != 16) return hardware_interface::CallbackReturn::ERROR;
    positions_.assign(n, 0.0); velocities_.assign(n, 0.0);
    efforts_.assign(n, std::numeric_limits<double>::quiet_NaN()); commands_.assign(n, 0.0);
    for (size_t i=0; i<n; ++i) {
      const auto & joint = info_.joints[i];
      if (joint.command_interfaces.size()!=1 || joint.command_interfaces[0].name!="position")
        return hardware_interface::CallbackReturn::ERROR;
      names_.push_back(joint.name); lookup_[joint.name]=i;
    }
    auto param = [&](const std::string & key, const std::string & fallback) {
      auto it=info_.hardware_parameters.find(key);
      return it==info_.hardware_parameters.end()?fallback:it->second;
    };
    timeout_=std::stod(param("state_timeout_s","0.25"));
    rclcpp::NodeOptions options;
    options.use_global_arguments(false);
    options.parameter_overrides({rclcpp::Parameter("use_sim_time",true)});
    node_=std::make_shared<rclcpp::Node>("medibot_isaac_hardware",options);
    publisher_=node_->create_publisher<sensor_msgs::msg::JointState>(param("command_topic","/medibot/sim/joint_commands"),10);
    subscription_=node_->create_subscription<sensor_msgs::msg::JointState>(
      param("state_topic","/medibot/sim/joint_states"),rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) { receive(*msg); });
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override {
    std::vector<hardware_interface::StateInterface> interfaces;
    for (size_t i=0;i<names_.size();++i) {
      interfaces.emplace_back(names_[i],hardware_interface::HW_IF_POSITION,&positions_[i]);
      interfaces.emplace_back(names_[i],hardware_interface::HW_IF_VELOCITY,&velocities_[i]);
      interfaces.emplace_back(names_[i],hardware_interface::HW_IF_EFFORT,&efforts_[i]);
    }
    return interfaces;
  }
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override {
    std::vector<hardware_interface::CommandInterface> interfaces;
    for (size_t i=0;i<names_.size();++i)
      interfaces.emplace_back(names_[i],hardware_interface::HW_IF_POSITION,&commands_[i]);
    return interfaces;
  }

  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override {
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(10);
    while (rclcpp::ok() && std::chrono::steady_clock::now()<deadline) {
      rclcpp::spin_some(node_);
      if (fresh()) { commands_=positions_; return hardware_interface::CallbackReturn::SUCCESS; }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    RCLCPP_ERROR(node_->get_logger(),"No complete finite physical joint state; activation refused");
    return hardware_interface::CallbackReturn::ERROR;
  }
  hardware_interface::return_type read(const rclcpp::Time &,const rclcpp::Duration &) override {
    rclcpp::spin_some(node_);
    if (!fresh()) {
      RCLCPP_ERROR_THROTTLE(node_->get_logger(),*node_->get_clock(),2000,"Physical state timeout; stopping hardware controllers");
      return hardware_interface::return_type::ERROR;
    }
    return hardware_interface::return_type::OK;
  }
  hardware_interface::return_type write(const rclcpp::Time &,const rclcpp::Duration &) override {
    if (!fresh()) return hardware_interface::return_type::ERROR;
    for (double v:commands_) if (!std::isfinite(v)) return hardware_interface::return_type::ERROR;
    sensor_msgs::msg::JointState message;
    message.header.stamp=node_->now();message.name=names_;message.position=commands_;
    publisher_->publish(message);
    return hardware_interface::return_type::OK;
  }
 private:
  bool fresh() const {
    return received_ && std::chrono::duration<double>(std::chrono::steady_clock::now()-last_received_).count()<timeout_;
  }
  void receive(const sensor_msgs::msg::JointState & msg) {
    if (msg.name.size()!=msg.position.size() || msg.name.size()!=msg.velocity.size()) return;
    auto positions=positions_,velocities=velocities_,efforts=efforts_;
    std::vector<bool> seen(names_.size(),false);
    for (size_t k=0;k<msg.name.size();++k) {
      auto it=lookup_.find(msg.name[k]);if (it==lookup_.end()) continue;
      size_t i=it->second;
      if (seen[i] || !std::isfinite(msg.position[k]) || !std::isfinite(msg.velocity[k])) return;
      seen[i]=true;positions[i]=msg.position[k];velocities[i]=msg.velocity[k];
      efforts[i]=msg.effort.size()==msg.name.size()?msg.effort[k]:std::numeric_limits<double>::quiet_NaN();
    }
    for (bool value:seen) if (!value) return;
    positions_=positions;velocities_=velocities;efforts_=efforts;
    last_received_=std::chrono::steady_clock::now();received_=true;
  }
  std::vector<std::string> names_;
  std::unordered_map<std::string,size_t> lookup_;
  std::vector<double> positions_,velocities_,efforts_,commands_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subscription_;
  std::chrono::steady_clock::time_point last_received_;
  bool received_=false;
  double timeout_=0.25;
};
}  // namespace medibot_isaac_hardware
PLUGINLIB_EXPORT_CLASS(medibot_isaac_hardware::IsaacSystem,hardware_interface::SystemInterface)
