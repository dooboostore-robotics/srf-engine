#pragma once

#include <any>
#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <typeindex>
#include <unordered_map>

#include "srf_engine/net/app_filter.hpp"
#include "srf_engine/service/service_base.hpp"
#include "srf_engine/service/service_events.hpp"

namespace srf_engine::detail {

using RemoteServiceCall = std::function<std::any(
    const std::string& name, std::type_index request_type, const void* request,
    std::type_index response_type, const net::AppFilter& to)>;

// 이 서비스의 주인 App 들 중 to 에 맞는 것 (이 App 도)
using RemoteOwners = std::function<std::set<std::uint64_t>(const std::string& name, const net::AppFilter& to)>;

struct ServiceState {
  mutable std::mutex mutex;
  std::shared_ptr<const ServiceEvents> events;
  std::atomic<int> recorders{0};  // 모두 담는 녹화기의 수
  std::unordered_map<std::string, std::shared_ptr<ServiceBase>> services;
  RemoteServiceCall remote_call;
  RemoteOwners remote_owners;
  std::function<void()> change_hook;
  std::uint64_t self_id = 0;  // 이 App (Context::id) — call(…, to) 가 이 App 을 고르면 로컬 서비스로
  bool stopping = false;
};

}  // namespace srf_engine::detail
