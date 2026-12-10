// serial_port.hpp - Cong serial Linux toi gian (termios), khong can thu vien ngoai.
#pragma once
#include <cstddef>
#include <cstdint>
#include <string>

namespace c3_hardware {

class SerialPort {
 public:
  ~SerialPort() { close(); }
  // Mo cong o che do raw 8N1, khong chan (non-blocking). Tra ve false + err neu loi.
  bool open(const std::string& path, int baud, std::string& err);
  void close();
  bool isOpen() const { return fd_ >= 0; }
  // Doc toi da n byte, khong chan. Tra ve so byte (0 neu chua co), -1 neu loi (vd rut cap).
  long read(uint8_t* buf, size_t n);
  // Ghi toan bo; tra ve false neu loi.
  bool write(const uint8_t* buf, size_t n);
  void flushInput();

 private:
  int fd_ = -1;
};

}  // namespace c3_hardware
