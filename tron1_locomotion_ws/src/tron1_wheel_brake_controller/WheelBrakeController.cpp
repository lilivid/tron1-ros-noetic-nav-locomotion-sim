// Project experiment: real joint PD wheel braking, not a fixed-joint constraint.
#include <array>
#include <cmath>

#include <controller_interface/controller.h>
#include <pluginlib/class_list_macros.h>
#include <robot_common/hardware_interface/HybridJointInterface.h>
#include <ros/ros.h>

namespace tron1_wheel_brake_controller {

class WheelBrakeController final
    : public controller_interface::Controller<robot_common::HybridJointInterface> {
 public:
  bool init(robot_common::HybridJointInterface* hardware,
            ros::NodeHandle& controller_nh) override {
    if (hardware == nullptr) {
      ROS_ERROR("WheelBrakeController: HybridJointInterface is unavailable");
      return false;
    }
    // Load once at controller initialization, never in the control loop.
    controller_nh.param("kp", kp_, 30.0);
    controller_nh.param("kd", kd_, 3.0);
    if (!std::isfinite(kp_) || !std::isfinite(kd_) || kp_ < 0.0 || kd_ < 0.0) {
      ROS_ERROR("WheelBrakeController: kp and kd must be finite and nonnegative");
      return false;
    }
    try {
      // Verified against the official WF_TRON1A URDF. No leg joints are claimed.
      wheels_[0] = hardware->getHandle("wheel_L_Joint");
      wheels_[1] = hardware->getHandle("wheel_R_Joint");
    } catch (const hardware_interface::HardwareInterfaceException& error) {
      ROS_ERROR_STREAM("WheelBrakeController: " << error.what());
      return false;
    }
    ROS_INFO_STREAM("WheelBrakeController initialized with kp=" << kp_
                    << ", kd=" << kd_ << "; only the two wheel joints are claimed");
    return true;
  }

  void starting(const ros::Time& /*time*/) override {
    for (std::size_t i = 0; i < wheels_.size(); ++i) {
      initial_position_[i] = wheels_[i].getPosition();
      wheels_[i].setCommand(initial_position_[i], 0.0, kp_, kd_, 0.0, 2);
    }
  }

  void update(const ros::Time& /*time*/, const ros::Duration& /*period*/) override {
    for (std::size_t i = 0; i < wheels_.size(); ++i) {
      // DirectWfSim computes PD effort and retains its existing +/-40 Nm wheel
      // saturation. Wheel inertia, collision and rotational DOF remain intact.
      wheels_[i].setCommand(initial_position_[i], 0.0, kp_, kd_, 0.0, 2);
    }
  }

  void stopping(const ros::Time& /*time*/) override {
    // DirectWfSim retains command buffers; release the brake explicitly when
    // this controller stops so a stale position command cannot keep applying PD.
    for (auto& wheel : wheels_) {
      wheel.setCommand(wheel.getPosition(), 0.0, 0.0, 0.0, 0.0, 2);
    }
  }

 private:
  std::array<robot_common::HybridJointHandle, 2> wheels_;
  std::array<double, 2> initial_position_{{0.0, 0.0}};
  double kp_{30.0};
  double kd_{3.0};
};

}  // namespace tron1_wheel_brake_controller

PLUGINLIB_EXPORT_CLASS(tron1_wheel_brake_controller::WheelBrakeController,
                       controller_interface::ControllerBase)
