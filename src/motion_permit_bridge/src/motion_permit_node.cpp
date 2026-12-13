#include "motion_permit_node.hpp"
#include <sys/socket.h>
#include <netinet/in.h>
#include <chrono>
#include <unistd.h>

#define PORT 5000
#define BUFFERSIZE 2048

MotionPermitNode :: MotionPermitNode() : Node("motion_permit_node") {
    RCLCPP_INFO(this->get_logger(), "Node created");

    client_ = rclcpp_action::create_client<control_msgs::action::FollowJointTrajectory>(this, "/scaled_joint_trajectory_controller/follow_joint_trajectory");

    goal_.trajectory.joint_names = {
        "elbow_joint",
        "shoulder_lift_joint",
        "shoulder_pan_joint",
        "wrist_1_joint",
        "wrist_2_joint",
        "wrist_3_joint",
    };

    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions = {
        1.0,
        -1.5699999999999965,
        6.07197511646317e-22,
        -1.56999999999999,
        -5.06858176087528e-15,
        1.505607527014762e-21,
    };
    point.time_from_start.sec = 10;

    goal_.trajectory.points = {point};

    if (Serve(PORT)) {
        timer_ = this->create_wall_timer(std::chrono::milliseconds(100), [this]()
        {
            receiveUdpSocket();
            if (last_packet_time_ && std::chrono::steady_clock::now() - *last_packet_time_ >= std::chrono::milliseconds(600))
            {
                if (goal_handle_) {
                    client_->async_cancel_goal(goal_handle_);
                }

                printf("permit expired\n");
                last_packet_time_.reset();
            }
            if (!goal_sent_ &&
                client_->action_server_is_ready() &&
                last_packet_time_ &&
                std::chrono::steady_clock::now() - *last_packet_time_ < std::chrono::milliseconds(600)
                )
            {
                goal_sent_ = true;

                using JointClient = rclcpp_action::Client<control_msgs::action::FollowJointTrajectory>;

                JointClient::SendGoalOptions options;
                options.goal_response_callback =
                    [this](JointClient::GoalHandle::SharedPtr goal_handle)
                    {

                        if (goal_handle) {
                            goal_handle_ = goal_handle;
                            RCLCPP_INFO(this->get_logger(), "Goal accepted");
                        }
                        else {
                            RCLCPP_WARN(this->get_logger(), "Goal rejected");
                        }
                    };

                options.result_callback =
                    [this](const JointClient::WrappedResult & result) {
                        goal_handle_.reset();
                        switch (result.code) {

                            case rclcpp_action::ResultCode::SUCCEEDED:
                                RCLCPP_INFO(this->get_logger(), "Navigation succeeded");
                                break;

                            case rclcpp_action::ResultCode::ABORTED:
                                RCLCPP_WARN(this->get_logger(), "Navigation aborted");
                                break;

                            case rclcpp_action::ResultCode::CANCELED:
                                RCLCPP_INFO(this->get_logger(), "Navigation cancelled");
                                break;

                            default:
                                RCLCPP_WARN(this->get_logger(), "Unknown navigation result");
                                break;
                        }
                    };

                client_->async_send_goal(goal_, options);
            }
        });
    }
}

MotionPermitNode :: ~MotionPermitNode() {

    if (fd_ >= 0) {
        close(fd_);
    }

}

bool MotionPermitNode :: Serve(int port) {

    struct sockaddr_in listenOnAddress;// our address

    // create a UDP socket

    if ((fd_ = socket(AF_INET, SOCK_DGRAM, 0)) < 0) {
        perror("cannot create socket\n");
        return 0;
    }
    RCLCPP_INFO(this->get_logger(), "Socket created");

    // Populate the listenOnAddress struct.
    memset((char *)&listenOnAddress, 0, sizeof(listenOnAddress));

    listenOnAddress.sin_family = AF_INET;
    listenOnAddress.sin_addr.s_addr = htonl(INADDR_ANY);
    listenOnAddress.sin_port = htons(port);

    // bind the socket to any valid IP address and a specific port
    if (bind(fd_, (struct sockaddr *)&listenOnAddress, sizeof(listenOnAddress)) < 0) {
        perror("bind failed");
        close(fd_);
        fd_ = -1;
        return 0;
    }
    RCLCPP_INFO(this->get_logger(), "Socket binded");

    return 1;
}

void MotionPermitNode :: receiveUdpSocket() {

    struct sockaddr_in remoteAddress;  // remote address

    // Length of addresses is the length of the struct of type 'sockaddr'
    socklen_t socketLength = sizeof(remoteAddress);
    unsigned char buf[BUFFERSIZE];// receive buffer

    int nbBytesReceived = recvfrom(fd_, buf, sizeof(buf)-1, MSG_DONTWAIT, (struct sockaddr *)&remoteAddress, &socketLength);

    if (nbBytesReceived > 0) {
        last_packet_time_ = std::chrono::steady_clock::now();
        buf[nbBytesReceived] = '\0';
        printf("received message: \"%s\"\n", buf);
    }
}