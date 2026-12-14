#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <thread>

namespace {
constexpr auto permit_interval = std::chrono::milliseconds(200);
constexpr char permit[] = "motion_permit";
}

int main() {
    sockaddr_in bridge{};
    bridge.sin_family = AF_INET;
    bridge.sin_port = htons(5000);
    if (inet_pton(AF_INET, "10.0.2.2", &bridge.sin_addr) != 1) {
        std::fputs("Invalid bridge address\n", stderr);
        return EXIT_FAILURE;
    }

    const int socket_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (socket_fd < 0) {
        std::perror("Opening permit socket");
        return EXIT_FAILURE;
    }

    const auto * destination = reinterpret_cast<const sockaddr *>(&bridge);
    while (sendto(socket_fd, permit, sizeof(permit) - 1, 0, destination, sizeof(bridge)) >= 0) {
        std::puts("Motion permit sent");
        std::this_thread::sleep_for(permit_interval);
    }

    std::perror("Sending motion permit");
    close(socket_fd);
    return EXIT_FAILURE;
}
