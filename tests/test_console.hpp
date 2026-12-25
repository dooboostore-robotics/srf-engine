#pragma once

#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <string>
#include <thread>

#include "test_framework.hpp"

// 이 동안 콘솔에 나온 글 (stdout · stderr)
struct Console {
  std::FILE* file = std::tmpfile();
  int out = ::dup(1), err = ::dup(2);
  Console() { std::fflush(nullptr), ::dup2(::fileno(file), 1), ::dup2(::fileno(file), 2); }
  std::string text() {
    std::this_thread::sleep_for(std::chrono::milliseconds(300));  // 로그는 다른 스레드가 모아서 쓴다
    std::fflush(nullptr);
    std::string all(static_cast<std::size_t>(std::max(0L, static_cast<long>(::lseek(::fileno(file), 0, SEEK_END)))), '\0');
    CHECK(::pread(::fileno(file), all.data(), all.size(), 0) == static_cast<ssize_t>(all.size()));
    return all;
  }
  ~Console() { std::fflush(nullptr), ::dup2(out, 1), ::dup2(err, 2), ::close(out), ::close(err), std::fclose(file); }
};
