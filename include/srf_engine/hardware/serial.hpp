#pragma once

#include <cstddef>
#include <string>

// POSIX serial port helpers shared by hardware drivers (raw 8N1, non-blocking).
namespace srf_engine::hardware {

// Opens `port` raw 8N1 at `baud` (9600, 57600, 115200, 230400). Returns the fd, or -1.
int open_serial(const std::string& port, int baud);
void close_serial(int fd);
// Writes all bytes (retries on EINTR). False on error.
bool write_bytes(int fd, const void* data, std::size_t size);
// Writes `line` followed by '\n'.
bool write_line(int fd, const std::string& line);
// Drops DTR (Linux only; no-op elsewhere). Some USB bridges only stream data with DTR low.
void set_dtr_low(int fd);
// True if `path` exists and is readable and writable.
bool port_exists(const std::string& path);

}  // namespace srf_engine::hardware
