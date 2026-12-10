#ifndef QNX_HACKATHON_PROJECT_MOTION_PERMIT_NODE_HPP
#define QNX_HACKATHON_PROJECT_MOTION_PERMIT_NODE_HPP

#include "rclcpp/rclcpp.hpp"
#include <sys/socket.h>

class MotionPermitNode : public rclcpp::Node {

public:
    MotionPermitNode();
};

#endif //QNX_HACKATHON_PROJECT_MOTION_PERMIT_NODE_HPP
