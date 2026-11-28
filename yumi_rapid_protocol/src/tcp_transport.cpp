#include "yumi_rapid_protocol/tcp_transport.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <limits>
#include <memory>

namespace yumi_rapid_protocol
{
namespace
{

std::string system_error(const std::string & operation)
{
  return operation + ": " + std::strerror(errno);
}

std::uint32_t decode_length(const std::uint8_t * bytes)
{
  return static_cast<std::uint32_t>(bytes[0]) |
         (static_cast<std::uint32_t>(bytes[1]) << 8U) |
         (static_cast<std::uint32_t>(bytes[2]) << 16U) |
         (static_cast<std::uint32_t>(bytes[3]) << 24U);
}

std::chrono::steady_clock::time_point deadline_for(std::chrono::milliseconds timeout)
{
  return timeout.count() == 0 ? std::chrono::steady_clock::time_point::max() :
         std::chrono::steady_clock::now() + timeout;
}

}  // namespace

TcpTransport::TcpTransport(std::size_t maximum_frame_size)
: maximum_frame_size_(maximum_frame_size)
{
  if (maximum_frame_size_ < kHeaderSize) {
    throw std::invalid_argument("maximum frame size is smaller than the header");
  }
}

TcpTransport::~TcpTransport()
{
  close();
}

void TcpTransport::connect(
  const std::string & host, std::uint16_t port, std::chrono::milliseconds timeout)
{
  close();
  addrinfo hints{};
  hints.ai_family = AF_UNSPEC;
  hints.ai_socktype = SOCK_STREAM;
  addrinfo * raw_results = nullptr;
  const std::string service = std::to_string(port);
  const int lookup_result = getaddrinfo(host.c_str(), service.c_str(), &hints, &raw_results);
  if (lookup_result != 0) {
    throw TransportError("address lookup failed: " + std::string(gai_strerror(lookup_result)));
  }
  std::unique_ptr<addrinfo, decltype(&freeaddrinfo)> results(raw_results, freeaddrinfo);
  const auto deadline = deadline_for(timeout);

  for (addrinfo * candidate = results.get(); candidate != nullptr; candidate = candidate->ai_next) {
    const int fd = ::socket(candidate->ai_family, candidate->ai_socktype, candidate->ai_protocol);
    if (fd < 0) {
      continue;
    }
    const int original_flags = fcntl(fd, F_GETFL, 0);
    if (original_flags < 0 || fcntl(fd, F_SETFL, original_flags | O_NONBLOCK) < 0) {
      ::close(fd);
      continue;
    }
    const int result = ::connect(fd, candidate->ai_addr, candidate->ai_addrlen);
    if (result < 0 && errno != EINPROGRESS) {
      ::close(fd);
      continue;
    }
    try {
      if (result < 0) {
        wait_ready(fd, POLLOUT, deadline);
        int socket_error = 0;
        socklen_t error_size = sizeof(socket_error);
        if (getsockopt(fd, SOL_SOCKET, SO_ERROR, &socket_error, &error_size) < 0) {
          throw TransportError(system_error("getsockopt"));
        }
        if (socket_error != 0) {
          errno = socket_error;
          throw TransportError(system_error("connect"));
        }
      }
      std::lock_guard<std::mutex> lock(state_mutex_);
      socket_fd_ = fd;
      return;
    } catch (const TransportError &) {
      ::close(fd);
    }
  }
  if (deadline != std::chrono::steady_clock::time_point::max() &&
    std::chrono::steady_clock::now() >= deadline)
  {
    throw TimeoutError("connect timed out");
  }
  throw TransportError("could not connect to " + host + ":" + service);
}

void TcpTransport::adopt_for_test(int socket_fd)
{
  if (socket_fd < 0) {
    throw std::invalid_argument("invalid socket descriptor");
  }
  close();
  const int flags = fcntl(socket_fd, F_GETFL, 0);
  if (flags < 0 || fcntl(socket_fd, F_SETFL, flags | O_NONBLOCK) < 0) {
    throw TransportError(system_error("fcntl"));
  }
  std::lock_guard<std::mutex> lock(state_mutex_);
  socket_fd_ = socket_fd;
}

void TcpTransport::close() noexcept
{
  int fd = -1;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    fd = socket_fd_;
    socket_fd_ = -1;
  }
  if (fd >= 0) {
    ::shutdown(fd, SHUT_RDWR);
    ::close(fd);
  }
}

bool TcpTransport::is_open() const noexcept
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  return socket_fd_ >= 0;
}

int TcpTransport::socket_snapshot() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (socket_fd_ < 0) {
    throw TransportError("transport is closed");
  }
  return socket_fd_;
}

void TcpTransport::wait_ready(
  int fd, short events, std::chrono::steady_clock::time_point deadline) const
{
  while (true) {
    int wait_ms = -1;
    if (deadline != std::chrono::steady_clock::time_point::max()) {
      const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
        deadline - std::chrono::steady_clock::now());
      if (remaining.count() <= 0) {
        throw TimeoutError("TCP operation timed out");
      }
      wait_ms = static_cast<int>(
        std::min<std::int64_t>(remaining.count(), std::numeric_limits<int>::max()));
    }
    pollfd descriptor{fd, events, 0};
    const int result = ::poll(&descriptor, 1, wait_ms);
    if (result == 0) {
      throw TimeoutError("TCP operation timed out");
    }
    if (result < 0) {
      if (errno == EINTR) {
        continue;
      }
      throw TransportError(system_error("poll"));
    }
    if ((descriptor.revents & POLLNVAL) != 0) {
      throw TransportError("invalid socket");
    }
    if ((descriptor.revents & (events | POLLHUP | POLLERR)) != 0) {
      return;
    }
  }
}

void TcpTransport::send_all(
  int fd, const std::uint8_t * data, std::size_t size,
  std::chrono::steady_clock::time_point deadline)
{
  std::size_t sent = 0;
  while (sent < size) {
    wait_ready(fd, POLLOUT, deadline);
    const ssize_t result = ::send(fd, data + sent, size - sent, MSG_NOSIGNAL);
    if (result > 0) {
      sent += static_cast<std::size_t>(result);
      continue;
    }
    if (result < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
      continue;
    }
    if (result == 0) {
      throw TransportError("peer closed while sending");
    }
    throw TransportError(system_error("send"));
  }
}

void TcpTransport::receive_exact(
  int fd, std::uint8_t * data, std::size_t size,
  std::chrono::steady_clock::time_point deadline)
{
  std::size_t received = 0;
  while (received < size) {
    wait_ready(fd, POLLIN, deadline);
    const ssize_t result = ::recv(fd, data + received, size - received, 0);
    if (result > 0) {
      received += static_cast<std::size_t>(result);
      continue;
    }
    if (result < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
      continue;
    }
    if (result == 0) {
      throw TransportError("peer closed while receiving");
    }
    throw TransportError(system_error("receive"));
  }
}

void TcpTransport::send_frame(const Frame & frame, std::chrono::milliseconds timeout)
{
  const auto wire = encode_frame(frame);
  std::lock_guard<std::mutex> lock(write_mutex_);
  const int fd = socket_snapshot();
  send_all(fd, wire.data(), wire.size(), deadline_for(timeout));
}

Frame TcpTransport::receive_frame(std::chrono::milliseconds timeout)
{
  std::lock_guard<std::mutex> lock(read_mutex_);
  const int fd = socket_snapshot();
  const auto deadline = deadline_for(timeout);
  std::array<std::uint8_t, kLengthPrefixSize> length_bytes{};
  receive_exact(fd, length_bytes.data(), length_bytes.size(), deadline);
  const std::uint32_t frame_length = decode_length(length_bytes.data());
  if (frame_length < kHeaderSize || frame_length > maximum_frame_size_) {
    throw ProtocolError("invalid TCP frame length " + std::to_string(frame_length));
  }
  std::vector<std::uint8_t> wire(kLengthPrefixSize + frame_length);
  std::copy(length_bytes.begin(), length_bytes.end(), wire.begin());
  receive_exact(fd, wire.data() + kLengthPrefixSize, frame_length, deadline);
  return decode_frame(wire, maximum_frame_size_);
}

}  // namespace yumi_rapid_protocol
