#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace rc_serial_driver
{

class SerialPort
{
public:
  SerialPort();
  ~SerialPort();

  bool open(const std::string &device, int baud_rate, int timeout_ms);
  void close();
  bool is_open() const;

  size_t write(const uint8_t *data, size_t size);
  size_t available() const;
  std::string read(size_t size);

private:
  bool configure_port(int baud_rate, int timeout_ms);
  static unsigned int baud_to_constant(int baud_rate);

  int fd_;
};

}  // namespace rc_serial_driver
