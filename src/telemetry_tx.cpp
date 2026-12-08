#include "telemetry_tx.h"
#include "config.h"
#include <arpa/inet.h>
#include <unistd.h>
#include <cstring>

UdpTelemetrySender::UdpTelemetrySender() {
    sockfd = socket(AF_INET, SOCK_DGRAM, 0);
    std::memset(&dest_addr, 0, sizeof(dest_addr));
    dest_addr.sin_family = AF_INET;
    dest_addr.sin_port = htons(TELEMETRY_PORT);
    inet_pton(AF_INET, TELEMETRY_IP, &dest_addr.sin_addr);
}

UdpTelemetrySender::~UdpTelemetrySender() {
    if (sockfd >= 0) close(sockfd);
}

void UdpTelemetrySender::sendPacket(const TelemetryPacket& pkt) {
    if (sockfd >= 0) {
        sendto(sockfd, &pkt, sizeof(TelemetryPacket), MSG_DONTWAIT,
               reinterpret_cast<struct sockaddr*>(&dest_addr), sizeof(dest_addr));
    }
}
