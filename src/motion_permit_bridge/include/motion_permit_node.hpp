#ifndef QNX_HACKATHON_PROJECT_MOTION_PERMIT_NODE_HPP
#define QNX_HACKATHON_PROJECT_MOTION_PERMIT_NODE_HPP

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include <chrono>
#include <optional>
#include <control_msgs/action/follow_joint_trajectory.hpp>

class MotionPermitNode : public rclcpp::Node {

public:
    MotionPermitNode();
    ~MotionPermitNode();

private:

    bool Serve(int port);
    void receiveUdpSocket();

    int fd_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::optional<std::chrono::steady_clock::time_point> last_packet_time_;

    rclcpp_action::Client<control_msgs::action::FollowJointTrajectory>::SharedPtr client_;
    control_msgs::action::FollowJointTrajectory::Goal goal_;
    bool goal_sent_ = false;
    rclcpp_action::Client<control_msgs::action::FollowJointTrajectory>::GoalHandle::SharedPtr goal_handle_;

};

#endif //QNX_HACKATHON_PROJECT_MOTION_PERMIT_NODE_HPP
