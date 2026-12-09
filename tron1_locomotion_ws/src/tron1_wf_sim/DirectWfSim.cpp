// Simulation-only ros_control adapter. Official policy/controller source and weights are unchanged.
// Connects real Gazebo joint states and IMU to the official robot_common interfaces.
#include <gazebo_ros_control/default_robot_hw_sim.h>
#include <hardware_interface/imu_sensor_interface.h>
#include <robot_common/hardware_interface/HybridJointInterface.h>
#include <robot_common/hardware_interface/ContactSensorInterface.h>
#include <pluginlib/class_list_macros.hpp>
#include <algorithm>
#include <array>

namespace tron1_wf_sim {
class DirectWfSim : public gazebo_ros_control::DefaultRobotHWSim {
  struct Command { double q=0,dq=0,kp=0,kd=0,ff=0; uint8_t mode=0; };
  std::vector<Command> commands_;
  std::vector<hardware_interface::JointHandle> handles_;
  robot_common::HybridJointInterface hybrid_;
  robot_common::ContactSensorInterface contacts_;
  hardware_interface::ImuSensorInterface imu_;
  gazebo::physics::LinkPtr body_;
  std::array<double,4> orientation_{{0,0,0,1}};
  std::array<double,3> gyro_{{0,0,0}},acc_{{0,0,9.81}};
  std::array<double,9> covariance_{};
public:
  bool initSim(const std::string& ns,ros::NodeHandle nh,gazebo::physics::ModelPtr model,
    const urdf::Model* urdf,std::vector<transmission_interface::TransmissionInfo> transmissions) override {
    if(!DefaultRobotHWSim::initSim(ns,nh,model,urdf,transmissions)) return false;
    auto names=ej_interface_.getNames(); commands_.resize(names.size());
    for(size_t i=0;i<names.size();++i){
      handles_.push_back(ej_interface_.getHandle(names[i])); auto& c=commands_[i];
      hybrid_.registerHandle(robot_common::HybridJointHandle(handles_.back(),&c.q,&c.dq,&c.kp,&c.kd,&c.ff,&c.mode));
    }
    body_=model->GetLink("base_Link");if(!body_)return false;
    imu_.registerHandle(hardware_interface::ImuSensorHandle("limx_imu","limx_imu",orientation_.data(),covariance_.data(),gyro_.data(),covariance_.data(),acc_.data(),covariance_.data()));
    registerInterface(&hybrid_);registerInterface(&imu_);registerInterface(&contacts_);
    ROS_INFO("Direct WF physics interface: %zu actuated joints; simulation time synchronized; no SDK transport",names.size());
    return true;
  }
  void readSim(ros::Time t,ros::Duration dt) override {
    DefaultRobotHWSim::readSim(t,dt);
    auto pose=body_->WorldPose();auto q=pose.Rot();
    orientation_={{q.X(),q.Y(),q.Z(),q.W()}};
    auto g=body_->RelativeAngularVel();auto a=body_->RelativeLinearAccel()-q.RotateVectorReverse(ignition::math::Vector3d(0,0,-9.81));
    for(int i=0;i<3;++i){gyro_[i]=g[i];acc_[i]=a[i];}
  }
  void writeSim(ros::Time t,ros::Duration dt) override {
    for(size_t i=0;i<commands_.size();++i){
      auto& c=commands_[i];auto& h=handles_[i];
      double tau=c.kp*(c.q-h.getPosition())+c.kd*(c.dq-h.getVelocity())+c.ff;
      double limit=h.getName().find("wheel")!=std::string::npos?40.:80.;
      h.setCommand(std::max(-limit,std::min(limit,tau)));
    }
    DefaultRobotHWSim::writeSim(t,dt);
  }
};
}
PLUGINLIB_EXPORT_CLASS(tron1_wf_sim::DirectWfSim,gazebo_ros_control::RobotHWSim)
