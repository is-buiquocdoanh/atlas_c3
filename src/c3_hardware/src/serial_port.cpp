#include "c3_hardware/serial_port.hpp"

#include <errno.h>
#include <fcntl.h>
#include <string.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <chrono>
#include <thread>


namespace c3_hardware {

static speed_t toSpeed(int baud) {
  switch (baud) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 500000: return B500000;
    case 576000: return B576000;
    case 921600: return B921600;
    case 1000000: return B1000000;
    case 1500000: return B1500000;
    case 2000000: return B2000000;
    default: return 0;
  }
}

bool SerialPort::open(const std::string& path, int baud, std::string& err) {
  close();
  fd_ = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {
    err = "open(" + path + "): " + strerror(errno);
    return false;
  }
  termios tio{};
  if (tcgetattr(fd_, &tio) != 0) {
    // pty / socat van chay duoc; chi bao loi voi cong that
    err = std::string("tcgetattr: ") + strerror(errno);
    close();
    return false;
  }
  cfmakeraw(&tio);
  tio.c_cflag |= (CLOCAL | CREAD);
  tio.c_cflag &= ~CRTSCTS;
  tio.c_cflag &= ~HUPCL;  // khong ha DTR khi dong cong -> tranh reset ESP32 moi lan dong/mo
  tio.c_cc[VMIN] = 0;
  tio.c_cc[VTIME] = 0;
  speed_t sp = toSpeed(baud);
  if (sp == 0) {
    err = "baud khong ho tro: " + std::to_string(baud);
    close();
    return false;
  }
  cfsetispeed(&tio, sp);
  cfsetospeed(&tio, sp);
  if (tcsetattr(fd_, TCSANOW, &tio) != 0) {
    err = std::string("tcsetattr: ") + strerror(errno);
    close();
    return false;
  }
  return true;
}

void SerialPort::close() {
  if (fd_ >= 0) ::close(fd_);
  fd_ = -1;
}

long SerialPort::read(uint8_t* buf, size_t n) {
  if (fd_ < 0) return -1;
  ssize_t r = ::read(fd_, buf, n);
  if (r < 0) return (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) ? 0 : -1;
  return static_cast<long>(r);
}

bool SerialPort::write(const uint8_t* buf, size_t n) {
  if (fd_ < 0) return false;
  size_t done = 0;
  int spins = 0;
  while (done < n) {
    ssize_t r = ::write(fd_, buf + done, n - done);
    if (r > 0) {
      done += static_cast<size_t>(r);
    } else if (r < 0 && (errno == EAGAIN || errno == EINTR)) {
      if (++spins > 100) return false;  // bo dem kernel day > ~10 ms
      std::this_thread::sleep_for(std::chrono::microseconds(100));
    } else {
      return false;
    }
  }
  return true;
}

void SerialPort::flushInput() {
  if (fd_ >= 0) tcflush(fd_, TCIFLUSH);
}

}  // namespace c3_hardware
