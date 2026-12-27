#pragma once

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <thread>
#include <vector>

// 멈추라면 -1. 맥에서는 듣는 소켓의 shutdown 이 accept 를 안 깨운다: 멈추라는지 스스로 본다
inline int accept_until(int listener, const std::atomic<bool>& stop) {
  while (!stop) {
    pollfd waiting{listener, POLLIN, 0};
    if (::poll(&waiting, 1, 50) > 0) return ::accept(listener, nullptr, nullptr);
  }
  return -1;
}

// 느린 연결: 로봇 앞에 서서 초당 rate 바이트만 넘긴다 (방향마다)
class SlowLink {
 public:
  SlowLink(std::uint16_t to, std::size_t rate) : to_(to), rate_(rate) {
    listen_ = ::socket(AF_INET, SOCK_STREAM, 0);
    const int small = 64 * 1024;
    ::setsockopt(listen_, SOL_SOCKET, SO_RCVBUF, &small, sizeof(small));
    auto address = local(0);
    (void)::bind(listen_, reinterpret_cast<sockaddr*>(&address), sizeof(address));
    (void)::listen(listen_, 4);
    socklen_t size = sizeof(address);
    ::getsockname(listen_, reinterpret_cast<sockaddr*>(&address), &size);
    port = ntohs(address.sin_port);
    accept_ = std::thread([this] {
      for (int in; (in = accept_until(listen_, stop_)) >= 0;) {
        if (refuse) { ::close(in); continue; }
        const int out = ::socket(AF_INET, SOCK_STREAM, 0);
        ::setsockopt(out, SOL_SOCKET, SO_RCVBUF, &small_, sizeof(small_));
        auto robot = local(to_);
        if (::connect(out, reinterpret_cast<sockaddr*>(&robot), sizeof(robot)) != 0) { ::close(in), ::close(out); continue; }
        std::lock_guard<std::mutex> lock(mutex_);
        fds_.push_back(in), fds_.push_back(out);
        pumps_.emplace_back([this, in, out] { pump(in, out); });
        pumps_.emplace_back([this, in, out] { pump(out, in); });
      }
    });
  }
  ~SlowLink() {
    stop_ = true;
    accept_.join();
    hold = false;
    cut();
    for (auto& pump : pumps_) pump.join();
    for (const int fd : fds_) ::close(fd);
    ::close(listen_);
  }
  void cut() {  // 지금 연결을 끊는다. 다시 붙는 것은 받는다 (refuse 면 안 받는다)
    std::lock_guard<std::mutex> lock(mutex_);
    for (const int fd : fds_) ::shutdown(fd, SHUT_RDWR);
  }
  std::uint16_t port = 0;
  std::atomic<bool> hold{false};  // 붙은 채로 아무것도 넘기지 않는다 (전원이 나간 App: 끊긴 것을 TCP 도 아직 모른다)
  std::atomic<bool> refuse{false};
  std::atomic<int> delay_ms{0};  // 한 덩이마다 이만큼 늦게 넘긴다 (느린 길)
  std::atomic<std::size_t> passed{0};

 private:
  static sockaddr_in local(std::uint16_t port) {
    sockaddr_in out{};
    out.sin_family = AF_INET, out.sin_port = htons(port), out.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    return out;
  }
  void pump(int from, int to) {
    std::vector<char> buffer(16 * 1024);
    auto due = std::chrono::steady_clock::now();
    bool open = true;
    for (ssize_t got; open && (got = ::recv(from, buffer.data(), buffer.size(), 0)) > 0;) {
      // 늦게 깨어난 만큼은 다음 덩이들이 따라잡는다 (바쁜 컴퓨터의 5 ms 잠은 100 ms 도 된다): 안 그러면 적은 속도보다 훨씬 느린 길이 된다
      due = std::max(due, std::chrono::steady_clock::now() - std::chrono::milliseconds(200)) + std::chrono::nanoseconds(static_cast<std::int64_t>(1e9 * static_cast<double>(got) / static_cast<double>(rate_)));
      std::this_thread::sleep_until(due);
      std::this_thread::sleep_for(std::chrono::milliseconds(delay_ms));
      while (hold) std::this_thread::sleep_for(std::chrono::milliseconds(5));
      for (ssize_t at = 0, sent; at < got; at += sent)
        if ((sent = ::send(to, buffer.data() + at, static_cast<std::size_t>(got - at), MSG_NOSIGNAL)) <= 0) { open = false; break; }
      passed += static_cast<std::size_t>(got);
    }
    while (hold) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    ::shutdown(to, SHUT_RDWR), ::shutdown(from, SHUT_RDWR);
    while (::recv(from, buffer.data(), buffer.size(), 0) > 0) {}  // 죽은 App 처럼: 받은 것이 남아 창이 닫힌 채면 보내던 쪽이 끊긴 것을 모른다
  }
  const int small_ = 64 * 1024;
  std::uint16_t to_;
  std::size_t rate_;
  int listen_ = -1;
  std::atomic<bool> stop_{false};
  std::thread accept_;
  std::mutex mutex_;
  std::vector<int> fds_;
  std::vector<std::thread> pumps_;
};
