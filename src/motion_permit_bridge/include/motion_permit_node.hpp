#ifndef QNX_HACKATHON_PROJECT_MOTION_PERMIT_NODE_HPP
#define QNX_HACKATHON_PROJECT_MOTION_PERMIT_NODE_HPP

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include <chrono>
#include <optional>
#include <string>
#include <string_view>
#include <vector>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

class MotionPermitNode : public rclcpp::Node {

public:
    MotionPermitNode();
    ~MotionPermitNode();

private:
    using Clock = std::chrono::steady_clock;

    struct Measurement {
        Clock::time_point time;
        std::string_view event;
        std::optional<double> elbow_velocity;
    };

    bool bindPermitSocket();
    void receivePermit();
    void recordJointState(const sensor_msgs::msg::JointState & message);
    void recordMeasurement(Clock::time_point time, std::string_view event,
        std::optional<double> elbow_velocity = std::nullopt);
    void saveMeasurements();

    int fd_ = -1;
    rclcpp::TimerBase::SharedPtr timer_;
    std::optional<Clock::time_point> last_packet_time_;

    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_subscription_;
    bool auto_cancel_;
    std::string measurement_csv_;
    std::optional<Clock::time_point> measurement_start_;
    std::optional<Clock::time_point> measurement_end_;
    std::optional<Clock::time_point> measurement_last_packet_;
    std::vector<Measurement> measurements_;

    rclcpp_action::Client<control_msgs::action::FollowJointTrajectory>::SharedPtr client_;
    control_msgs::action::FollowJointTrajectory::Goal goal_;
    bool goal_sent_ = false;
    rclcpp_action::Client<control_msgs::action::FollowJointTrajectory>::GoalHandle::SharedPtr goal_handle_;

};

#endif //QNX_HACKATHON_PROJECT_MOTION_PERMIT_NODE_HPP
