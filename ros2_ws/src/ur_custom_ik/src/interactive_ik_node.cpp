#include <rclcpp/rclcpp.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>
#include <Eigen/Dense>
#include <iostream>
#include <cmath>
#include <thread>
#include <chrono>

#include "Arm_class.h"
#include "Kinematics.h"

using namespace std::chrono_literals;
using Eigen::Matrix3d;
using Eigen::Matrix4d;
using Eigen::Vector3d;

class InteractiveIKNode : public rclcpp::Node {
public:
  InteractiveIKNode()
  : Node("interactive_ik_node")
  {
    // 파라미터 설정
    duration_s_   = this->declare_parameter<double>("duration_s", 2.0);
    use_degrees_  = this->declare_parameter<bool>("use_degrees", false);
    interactive_  = this->declare_parameter<bool>("interactive", true);
    tool_z_       = this->declare_parameter<double>("tool_z", 0.239);

    x_   = this->declare_parameter<double>("x", 0.0);
    y_   = this->declare_parameter<double>("y", 0.0);
    z_   = this->declare_parameter<double>("z", 0.0);
    r_   = this->declare_parameter<double>("r", 0.0);
    p_   = this->declare_parameter<double>("p", 0.0);
    yaw_ = this->declare_parameter<double>("yaw", 0.0);

    pub_ = this->create_publisher<trajectory_msgs::msg::JointTrajectory>(
      "/joint_trajectory_controller/joint_trajectory", 10);

    init_arm_state_();

    if (interactive_) {
      std::cout << ">> Enter Target Pose ( x y z r p yaw ): "; 
      std::cout.flush();
      if (!(std::cin >> x_ >> y_ >> z_ >> r_ >> p_ >> yaw_)) {
        RCLCPP_ERROR(this->get_logger(), "Input error!");
        return; 
      }
    }

    if (use_degrees_) {
      double D2R = M_PI/180.0;
      r_ *= D2R; p_ *= D2R; yaw_ *= D2R;
    }

    execution_thread_ = std::thread(&InteractiveIKNode::execute_move, this);
  }

  ~InteractiveIKNode() {
    if (execution_thread_.joinable()) execution_thread_.join();
  }

private:
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr pub_;
  std::thread execution_thread_;
  
  double duration_s_, tool_z_;
  bool use_degrees_, interactive_;
  double x_, y_, z_, r_, p_, yaw_;

  Kinematic_func kin_;
  CArm arm_;

  void init_arm_state_() {
    arm_.qc = Eigen::Vector<double, 6>::Zero();
    arm_.qd = Eigen::Vector<double, 6>::Zero();
    arm_.q  = Eigen::Vector<double, 6*8>::Zero();
    arm_.Td = Matrix4d::Identity();
  }

  void execute_move() {
    // 1. IK 계산
    Vector3d th; th << r_, p_, yaw_;
    Matrix3d R;
    kin_.EulerAngle2Rotation(R, th);

    Matrix4d Td_tcp = Matrix4d::Identity();
    Td_tcp.block<3,3>(0,0) = R;
    Td_tcp(0,3) = x_; Td_tcp(1,3) = y_; Td_tcp(2,3) = z_;

    Matrix4d EE2TCP = Matrix4d::Identity();
    EE2TCP(2,3) = tool_z_;

    arm_.Td = Td_tcp * EE2TCP.inverse();
    arm_.qc = arm_.qd; 

    int nsol = kin_.InverseK_min(&arm_);
    if (nsol <= 0) {
      RCLCPP_ERROR(this->get_logger(), "IK Failed: Unreachable Pose.");
      return;
    }

    RCLCPP_INFO(this->get_logger(), "IK Solved. Waiting for controller...");

    // 2. 연결 대기
    while (rclcpp::ok() && pub_->get_subscription_count() == 0) {
      std::this_thread::sleep_for(100ms);
    }

    // 3. 메시지 생성
    trajectory_msgs::msg::JointTrajectory msg;
    msg.joint_names = {
      "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
      "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"
    };

    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions.resize(6);
    for(int i=0; i<6; i++) point.positions[i] = arm_.qd(i);
    
    point.time_from_start.sec = (int)duration_s_;
    point.time_from_start.nanosec = (int)((duration_s_ - (int)duration_s_) * 1e9);

    msg.points.push_back(point);
    
    // [핵심 수정] 타임스탬프를 0으로 설정하여 "즉시 실행" 강제
    msg.header.stamp = rclcpp::Time(0); 

    // 4. 전송
    pub_->publish(msg);
    RCLCPP_INFO(this->get_logger(), "Command Sent! (Timestamp: 0)");
  }
};

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<InteractiveIKNode>());
  rclcpp::shutdown();
  return 0;
}
