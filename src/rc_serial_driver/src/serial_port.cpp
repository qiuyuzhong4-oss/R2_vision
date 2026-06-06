#include "rc_serial_driver/serial_port.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

namespace rc_serial_driver
{

SerialPort::SerialPort() : fd_(-1) {}

SerialPort::~SerialPort()
{
  close();
}

bool SerialPort::open(const std::string &device, int baud_rate, int timeout_ms)
{
  close();
  fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0)
  {
    return false;
  }

  if (!configure_port(baud_rate, timeout_ms))
  {
    close();
    return false;
  }

  return true;
}

void SerialPort::close()
{
  if (fd_ >= 0)
  {
    ::close(fd_);
    fd_ = -1;
  }
}

bool SerialPort::is_open() const
{
  return fd_ >= 0;
}

size_t SerialPort::write(const uint8_t *data, size_t size)
{
  if (!is_open() || data == nullptr || size == 0)
  {
    return 0;
  }

  size_t total_written = 0;
  while (total_written < size)
  {
    const ssize_t written = ::write(fd_, data + total_written, size - total_written);
    if (written > 0)
    {
      total_written += static_cast<size_t>(written);
      continue;
    }
    if (written < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
    {
      usleep(1000);
      continue;
    }
    break;
  }

  return total_written;
}

size_t SerialPort::available() const
{
  if (!is_open())
  {
    return 0;
  }

  int bytes_available = 0;
  if (::ioctl(fd_, FIONREAD, &bytes_available) != 0 || bytes_available < 0)
  {
    return 0;
  }
  return static_cast<size_t>(bytes_available);
}

std::string SerialPort::read(size_t size)
{
  if (!is_open() || size == 0)
  {
    return {};
  }

  std::string buffer(size, '\0');
  const ssize_t count = ::read(fd_, buffer.data(), size);
  if (count <= 0)
  {
    return {};
  }
  buffer.resize(static_cast<size_t>(count));
  return buffer;
}

bool SerialPort::configure_port(int baud_rate, int timeout_ms)
{
  struct termios tty;
  if (::tcgetattr(fd_, &tty) != 0)
  {
    return false;
  }

  ::cfmakeraw(&tty);
  const auto baud = static_cast<speed_t>(baud_to_constant(baud_rate));
  ::cfsetispeed(&tty, baud);
  ::cfsetospeed(&tty, baud);

  tty.c_cflag |= (CLOCAL | CREAD);
  tty.c_cflag &= ~CSTOPB;
  tty.c_cflag &= ~CRTSCTS;
  tty.c_cflag &= ~PARENB;
  tty.c_cflag &= ~CSIZE;
  tty.c_cflag |= CS8;

  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = static_cast<cc_t>(timeout_ms / 100);

  if (::tcsetattr(fd_, TCSANOW, &tty) != 0)
  {
    return false;
  }

  ::tcflush(fd_, TCIOFLUSH);
  return true;
}

unsigned int SerialPort::baud_to_constant(int baud_rate)
{
  switch (baud_rate)
  {
    case 9600:
      return B9600;
    case 19200:
      return B19200;
    case 38400:
      return B38400;
    case 57600:
      return B57600;
    case 115200:
      return B115200;
    case 230400:
      return B230400;
    default:
      return B115200;
  }
}

}  // namespace rc_serial_driver
