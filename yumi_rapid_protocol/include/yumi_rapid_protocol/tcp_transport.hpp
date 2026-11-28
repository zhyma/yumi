#ifndef YUMI_RAPID_PROTOCOL__TCP_TRANSPORT_HPP_
#define YUMI_RAPID_PROTOCOL__TCP_TRANSPORT_HPP_

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include "yumi_rapid_protocol/codec.hpp"

namespace yumi_rapid_protocol
{

class TransportError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

class TimeoutError : public TransportError
{
public:
  using TransportError::TransportError;
};

class TcpTransport
{
public:
  explicit TcpTransport(std::size_t maximum_frame_size = kDefaultMaximumFrameSize);
  ~TcpTransport();

  TcpTransport(const TcpTransport &) = delete;
  TcpTransport & operator=(const TcpTransport &) = delete;
  TcpTransport(TcpTransport &&) = delete;
  TcpTransport & operator=(TcpTransport &&) = delete;

  void connect(
    const std::string & host, std::uint16_t port,
    std::chrono::milliseconds timeout);
  void adopt_for_test(int socket_fd);
  void close() noexcept;
  bool is_open() const noexcept;

  void send_frame(const Frame & frame, std::chrono::milliseconds timeout);
  Frame receive_frame(std::chrono::milliseconds timeout);

private:
  int socket_snapshot() const;
  void wait_ready(int fd, short events, std::chrono::steady_clock::time_point deadline) const;
  void send_all(
    int fd, const std::uint8_t * data, std::size_t size,
    std::chrono::steady_clock::time_point deadline);
  void receive_exact(
    int fd, std::uint8_t * data, std::size_t size,
    std::chrono::steady_clock::time_point deadline);

  mutable std::mutex state_mutex_;
  std::mutex read_mutex_;
  std::mutex write_mutex_;
  int socket_fd_{-1};
  std::size_t maximum_frame_size_;
};

}  // namespace yumi_rapid_protocol

#endif  // YUMI_RAPID_PROTOCOL__TCP_TRANSPORT_HPP_
