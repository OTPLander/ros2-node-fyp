#include "pi_serial_bridge/serial_link.hpp"
#include <fcntl.h>
#include <unistd.h>
#include <cstring>
SerialLink::SerialLink() : fd_(-1), in_packet_(false), buffer_index_(0) { std::memset(buffer_, 0, PACKET_SIZE); }
SerialLink::~SerialLink() { if (fd_ != -1) close(fd_); }
bool SerialLink::initialize(const std::string& port, speed_t baudrate) {
  fd_ = open(port.c_str(), O_RDONLY | O_NOCTTY | O_NDELAY);
  if (fd_ == -1) return false;
  struct termios tty;
  if (tcgetattr(fd_, &tty) != 0) return false;
  cfsetospeed(&tty, baudrate); cfsetispeed(&tty, baudrate);
  tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8 | CLOCAL | CREAD;
  tty.c_cflag &= ~(PARENB | PARODD | CSTOPB | CRTSCTS);
  tty.c_lflag &= ~(ECHO | ECHOE | ECHONL | ICANON | ISIG | IEXTEN);
  tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON | IXOFF | IXANY);
  tty.c_oflag &= ~OPOST;
  tcflush(fd_, TCIFLUSH);
  return (tcsetattr(fd_, TCSANOW, &tty) == 0);
}
bool SerialLink::read_packet(TelemetryPacket& output_packet) {
  uint8_t incoming_byte;
  while (read(fd_, &incoming_byte, 1) > 0) {
    if (!in_packet_) {
      if (incoming_byte == 0x02) { in_packet_ = true; buffer_[0] = incoming_byte; buffer_index_ = 1; }
    } else {
      buffer_[buffer_index_] = incoming_byte;
      buffer_index_++;
      if (buffer_index_ == PACKET_SIZE) {
        in_packet_ = false; buffer_index_ = 0;
        if (buffer_[PACKET_SIZE - 1] == 0x03) { std::memcpy(&output_packet, buffer_, PACKET_SIZE); return true; }
      }
    }
  }
  return false;
}
