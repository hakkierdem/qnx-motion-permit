#include <unistd.h>
#include <string.h>
#include <cstdlib>
#include <cstdio>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <netinet/in.h>

#include <thread>
#include <chrono>

#define PORT 5000
#define BUFFERSIZE  2048

int main() {
    int sockfd;
    char buffer[BUFFERSIZE];
    const char *hello = "Hello from client";
    struct sockaddr_in servaddr;

    // Create UDP socket
    sockfd = socket(AF_INET, SOCK_DGRAM, 0);
    if (sockfd < 0) {
        perror("socket creation failed");
        exit(EXIT_FAILURE);
    }

    memset(&servaddr, 0, sizeof(servaddr));

    // Fill server address info
    servaddr.sin_family = AF_INET;
    servaddr.sin_port   = htons(PORT);
    servaddr.sin_addr.s_addr = inet_addr("10.0.2.2");

    socklen_t len = sizeof(servaddr);

    // Send message to server
    while (1) {
        ssize_t send_flag;
        send_flag = sendto(sockfd, hello, strlen(hello), 0,
           (const struct sockaddr *)&servaddr, sizeof(servaddr));

        if (send_flag < 0) {
            perror("sendto failed");
            exit(EXIT_FAILURE);
        }
        printf("Hello message sent.\n");
        std::this_thread::sleep_until(std::chrono::steady_clock::now() + std::chrono::milliseconds(200));
    }

    // Close socket
    close(sockfd);

    return 0;
}