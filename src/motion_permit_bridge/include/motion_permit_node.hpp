#ifndef QNX_HACKATHON_PROJECT_MOTION_PERMIT_NODE_HPP
#define QNX_HACKATHON_PROJECT_MOTION_PERMIT_NODE_HPP

#include "rclcpp/rclcpp.hpp"
#include <chrono>
#include <optional>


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
};

#endif //QNX_HACKATHON_PROJECT_MOTION_PERMIT_NODE_HPP
