/**
 * @file serial_link.hpp
 * @brief Serial communication link and FSM parser for 24-byte telemetry packets.
 */

#ifndef PI_SERIAL_BRIDGE__SERIAL_LINK_HPP_
#define PI_SERIAL_BRIDGE__SERIAL_LINK_HPP_

#include <string>
#include <cstdint>
#include <cstddef>
#include <termios.h>

#pragma pack(push, 1)
struct TelemetryPacket {
    uint8_t start_marker;      
    uint32_t timestamp_us;    
    int16_t acc_raw[3];        
    int16_t gyr_raw[3];        
    int16_t mag_raw[3];           
    uint8_t end_marker;        
};
#pragma pack(pop)

class SerialLink {
public:
    SerialLink();
    ~SerialLink();

    bool initialize(const std::string& port, speed_t baudrate);
    bool read_packet(TelemetryPacket& output_packet);

private:
    int fd_;
    bool in_packet_;
    size_t buffer_index_;
    static const size_t PACKET_SIZE = sizeof(TelemetryPacket);
    uint8_t buffer_[PACKET_SIZE];
};

#endif // PI_SERIAL_BRIDGE__SERIAL_LINK_HPP_
