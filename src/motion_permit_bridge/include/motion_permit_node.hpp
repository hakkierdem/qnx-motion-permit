#ifndef QNX_HACKATHON_PROJECT_MOTION_PERMIT_NODE_HPP
#define QNX_HACKATHON_PROJECT_MOTION_PERMIT_NODE_HPP

#include "rclcpp/rclcpp.hpp"


class MotionPermitNode : public rclcpp::Node {

public:
    MotionPermitNode();
    ~MotionPermitNode();

private:

    bool Serve(int port);
    void receiveUdpSocket();

    int fd_;
    rclcpp::TimerBase::SharedPtr timer_;
};

#endif //QNX_HACKATHON_PROJECT_MOTION_PERMIT_NODE_HPP
