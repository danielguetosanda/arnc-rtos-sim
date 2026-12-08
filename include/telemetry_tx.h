#pragma once
#include <cstdint>
#include <netinet/in.h>

#pragma pack(push, 1)
struct TelemetryPacket {
    uint32_t block_id;
    uint8_t anc_active;
    float rms_ref_avg;
    float rms_err_avg;
    float rms_far_below;
    float rms_far_plane;
    uint32_t cpu_time_us;
    // 160 mostras continuas (5 bloques seguidos) -> FFT sen aliasing!
    float continuous_below[160];
    float continuous_plane[160];
};
#pragma pack(pop)

class UdpTelemetrySender {
public:
    UdpTelemetrySender();
    ~UdpTelemetrySender();
    void sendPacket(const TelemetryPacket& pkt);

private:
    int sockfd;
    struct sockaddr_in dest_addr;
};
