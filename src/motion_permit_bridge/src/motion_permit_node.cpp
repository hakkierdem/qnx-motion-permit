#include "motion_permit_node.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sys/socket.h>
#include <netinet/in.h>
#include <unistd.h>

#define PORT 5000
#define BUFFERSIZE 2048

namespace {
constexpr auto PERMIT_DURATION = std::chrono::milliseconds(600);
constexpr auto OBSERVATION_AFTER_EXPIRY = std::chrono::seconds(10);
constexpr auto OBSERVATION_WITHOUT_EXPIRY = std::chrono::seconds(30);
}  // namespace

MotionPermitNode :: MotionPermitNode()
    : Node("motion_permit_node"),
      auto_cancel_(declare_parameter<bool>("auto_cancel", true)),
      measurement_csv_(declare_parameter<std::string>("measurement_csv", "motion_permit_measurement.csv")) {
    RCLCPP_INFO(this->get_logger(), "Node created");

    joint_state_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::JointState & message) { recordJointState(message); });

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
            const auto now = Clock::now();
            if (last_packet_time_ && now - *last_packet_time_ >= PERMIT_DURATION)
            {
                if (measurement_end_ && now <= *measurement_end_ && !measurement_last_packet_) {
                    measurement_last_packet_ = *last_packet_time_;
                    measurement_end_ = now + OBSERVATION_AFTER_EXPIRY;
                }
                recordMeasurement(now, "permit_expired");

                if (auto_cancel_ && goal_handle_) {
                    recordMeasurement(Clock::now(), "cancel_requested");
                    client_->async_cancel_goal(goal_handle_);
                }

                printf("permit expired\n");
                last_packet_time_.reset();
            }
            if (!goal_sent_ &&
                client_->action_server_is_ready() &&
                last_packet_time_ &&
                now - *last_packet_time_ < PERMIT_DURATION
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
                            recordMeasurement(Clock::now(), "goal_accepted");
                            RCLCPP_INFO(this->get_logger(), "Goal accepted");
                        }
                        else {
                            recordMeasurement(Clock::now(), "goal_rejected");
                            RCLCPP_WARN(this->get_logger(), "Goal rejected");
                        }
                    };

                options.result_callback =
                    [this](const JointClient::WrappedResult & result) {
                        const auto result_time = Clock::now();
                        goal_handle_.reset();
                        switch (result.code) {

                            case rclcpp_action::ResultCode::SUCCEEDED:
                                recordMeasurement(result_time, "goal_succeeded");
                                RCLCPP_INFO(this->get_logger(), "Navigation succeeded");
                                break;

                            case rclcpp_action::ResultCode::ABORTED:
                                recordMeasurement(result_time, "goal_aborted");
                                RCLCPP_WARN(this->get_logger(), "Navigation aborted");
                                break;

                            case rclcpp_action::ResultCode::CANCELED:
                                recordMeasurement(result_time, "goal_canceled");
                                RCLCPP_INFO(this->get_logger(), "Navigation cancelled");
                                break;

                            default:
                                recordMeasurement(result_time, "goal_result_unknown");
                                RCLCPP_WARN(this->get_logger(), "Unknown navigation result");
                                break;
                        }
                    };

                client_->async_send_goal(goal_, options);
            }
            if (measurement_end_ && now >= *measurement_end_) {
                saveMeasurements();
            }
        });
    }
}

MotionPermitNode :: ~MotionPermitNode() {

    if (measurement_end_) {
        saveMeasurements();
    }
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
        const auto now = Clock::now();
        last_packet_time_ = now;
        if (!measurement_start_) {
            measurement_start_ = now;
            measurement_end_ = now + OBSERVATION_WITHOUT_EXPIRY;
        }
        recordMeasurement(now, "qnx_packet");
        buf[nbBytesReceived] = '\0';
        printf("received message: \"%s\"\n", buf);
    }
}

void MotionPermitNode::recordJointState(const sensor_msgs::msg::JointState & message) {
    const auto now = Clock::now();
    if (!measurement_end_ || now > *measurement_end_) {
        return;
    }

    const auto elbow = std::find(message.name.begin(), message.name.end(), "elbow_joint");
    if (elbow == message.name.end()) {
        return;
    }

    const auto index = static_cast<std::size_t>(elbow - message.name.begin());
    if (index < message.velocity.size() && std::isfinite(message.velocity[index])) {
        recordMeasurement(now, "elbow_velocity", message.velocity[index]);
    }
}

void MotionPermitNode::recordMeasurement(Clock::time_point time, std::string_view event,
    std::optional<double> elbow_velocity) {
    if (measurement_end_ && time <= *measurement_end_) {
        measurements_.push_back({time, event, elbow_velocity});
    }
}

void MotionPermitNode::saveMeasurements() {
    measurement_end_.reset();
    std::ofstream csv(measurement_csv_);
    if (!csv) {
        RCLCPP_ERROR(get_logger(), "Could not open measurement CSV: %s", measurement_csv_.c_str());
        return;
    }

    using Milliseconds = std::chrono::duration<double, std::milli>;
    csv << "since_first_packet_ms,since_last_packet_ms,auto_cancel,event,elbow_velocity_rad_s\n";
    csv << std::fixed << std::setprecision(6);
    for (const auto & measurement : measurements_) {
        csv << Milliseconds(measurement.time - *measurement_start_).count() << ',';
        if (measurement_last_packet_) {
            csv << Milliseconds(measurement.time - *measurement_last_packet_).count();
        }
        csv << ',' << (auto_cancel_ ? "true" : "false") << ',';
        if (measurement.event == "qnx_packet" && measurement.time == measurement_last_packet_) {
            csv << "last_qnx_packet";
        } else {
            csv << measurement.event;
        }
        csv << ',';
        if (measurement.elbow_velocity) {
            csv << *measurement.elbow_velocity;
        }
        csv << '\n';
    }

    csv.close();
    if (!csv) {
        RCLCPP_ERROR(get_logger(), "Could not finish writing measurement CSV: %s", measurement_csv_.c_str());
    } else {
        RCLCPP_INFO(get_logger(), "Saved %zu measurements to %s", measurements_.size(), measurement_csv_.c_str());
        measurements_.clear();
    }
}
