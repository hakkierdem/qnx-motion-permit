#include "motion_permit_node.hpp"
#include <sys/socket.h>
#include <netinet/in.h>
#include <chrono>
#include <unistd.h>

#define PORT 5000
#define BUFFERSIZE 2048

MotionPermitNode :: MotionPermitNode() : Node("motion_permit_node") {
    RCLCPP_INFO(this->get_logger(), "Node created");

    if (Serve(PORT)) {
        timer_ = this->create_wall_timer(std::chrono::milliseconds(100), [this]() {
            receiveUdpSocket();
            if (last_packet_time_ && std::chrono::steady_clock::now() - *last_packet_time_ >= std::chrono::milliseconds(600)) {
                printf("permit expired\n");
                last_packet_time_.reset();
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