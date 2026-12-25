#pragma once

#include <map>
#include <mutex>
#include <string>

#include "srf_engine/net/keys.hpp"

// 시험용 열쇠: 이름마다 하나, 이 프로세스 안에서 늘 같다
inline std::string secret_key(const std::string& who) {
  static std::mutex mutex;
  static std::map<std::string, std::string> made;
  std::lock_guard<std::mutex> lock(mutex);
  auto& key = made[who];
  if (key.empty()) key = srf_engine::net::new_secret_key();
  return key;
}
inline std::string public_key(const std::string& who) { return srf_engine::net::public_key_of(secret_key(who)); }
