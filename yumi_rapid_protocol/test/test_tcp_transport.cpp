#include <gtest/gtest.h>

#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <thread>
#include <vector>
#include <cstring>

#include "yumi_rapid_protocol/codec.hpp"
#include "yumi_rapid_protocol/tcp_transport.hpp"

namespace yrp = yumi_rapid_protocol;
using namespace std::chrono_literals;

namespace
{

std::array<int, 2> socket_pair()
{
  std::array<int, 2> sockets{-1, -1};
  if (::socketpair(AF_UNIX, SOCK_STREAM, 0, sockets.data()) != 0) {
    throw std::runtime_error("socketpair failed");
  }
  return sockets;
}

void send_bytes(int socket, const std::uint8_t * bytes, std::size_t size)
{
  std::size_t sent = 0;
  while (sent < size) {
    const ssize_t result = ::send(socket, bytes + sent, size - sent, MSG_NOSIGNAL);
    if (result < 0 && errno == EINTR) {
      continue;
    }
    if (result <= 0) {
      throw std::runtime_error(std::string("send failed: ") + std::strerror(errno));
    }
    sent += static_cast<std::size_t>(result);
  }
}

}  // namespace

TEST(TcpTransport, ReassemblesFragmentedFrame)
{
  auto sockets = socket_pair();
  yrp::TcpTransport transport;
  transport.adopt_for_test(sockets[0]);
  const auto wire = yrp::encode_frame(yrp::encode_gripper_state({7U, 1.0F, 2.0F}));

  std::thread sender([&]() {
    for (const std::uint8_t byte : wire) {
      send_bytes(sockets[1], &byte, 1U);
    }
  });
  const auto state = yrp::decode_gripper_state(transport.receive_frame(1s));
  EXPECT_EQ(state.sequence, 7U);
  EXPECT_FLOAT_EQ(state.left, 1.0F);
  EXPECT_FLOAT_EQ(state.right, 2.0F);
  sender.join();
  ::close(sockets[1]);
}

TEST(TcpTransport, LeavesStickyFrameForNextReceive)
{
  auto sockets = socket_pair();
  yrp::TcpTransport transport;
  transport.adopt_for_test(sockets[0]);
  const auto first = yrp::encode_frame(yrp::encode_gripper_state({1U, 1.0F, 2.0F}));
  const auto second = yrp::encode_frame(yrp::encode_gripper_state({2U, 3.0F, 4.0F}));
  std::vector<std::uint8_t> both(first);
  both.insert(both.end(), second.begin(), second.end());
  send_bytes(sockets[1], both.data(), both.size());

  EXPECT_EQ(yrp::decode_gripper_state(transport.receive_frame(1s)).sequence, 1U);
  EXPECT_EQ(yrp::decode_gripper_state(transport.receive_frame(1s)).sequence, 2U);
  ::close(sockets[1]);
}

TEST(TcpTransport, ReportsTimeoutAndPeerClose)
{
  auto sockets = socket_pair();
  yrp::TcpTransport transport;
  transport.adopt_for_test(sockets[0]);
  EXPECT_THROW(transport.receive_frame(20ms), yrp::TimeoutError);
  ::close(sockets[1]);
  EXPECT_THROW(transport.receive_frame(100ms), yrp::TransportError);
}

TEST(TcpTransport, CloseInterruptsBlockedReceive)
{
  auto sockets = socket_pair();
  yrp::TcpTransport transport;
  transport.adopt_for_test(sockets[0]);
  std::atomic<bool> interrupted{false};
  std::thread receiver([&]() {
    try {
      (void)transport.receive_frame(5s);
    } catch (const yrp::TransportError &) {
      interrupted = true;
    }
  });
  std::this_thread::sleep_for(20ms);
  transport.close();
  receiver.join();
  EXPECT_TRUE(interrupted);
  ::close(sockets[1]);
}

TEST(TcpTransport, SendsCompleteFrame)
{
  auto sockets = socket_pair();
  yrp::TcpTransport transport;
  transport.adopt_for_test(sockets[0]);
  const auto frame = yrp::encode_gripper_command({5.0F, -5.0F});
  const auto expected = yrp::encode_frame(frame);
  transport.send_frame(frame, 1s);
  std::vector<std::uint8_t> actual(expected.size());
  std::size_t received = 0;
  while (received < actual.size()) {
    const ssize_t result = ::recv(sockets[1], actual.data() + received, actual.size() - received, 0);
    ASSERT_GT(result, 0);
    received += static_cast<std::size_t>(result);
  }
  EXPECT_EQ(actual, expected);
  ::close(sockets[1]);
}
