#include "motion_permit_node.hpp"

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MotionPermitNode>());
    rclcpp::shutdown();
    return 0;
}