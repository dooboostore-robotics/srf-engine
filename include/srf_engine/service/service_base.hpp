#pragma once

#include <any>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <typeindex>
#include <typeinfo>
#include <vector>

#include "srf_engine/net/app_filter.hpp"
#include "srf_engine/net/node_name.hpp"
#include "srf_engine/service/service_introspection.hpp"

namespace srf_engine::detail {

using ServiceResponseEncoder =
    std::function<std::vector<std::uint8_t>(std::type_index, const void*)>;

struct ServiceBase {
  std::string name;
  std::type_index request_type{typeid(void)};
  std::type_index response_type{typeid(void)};
  std::string type_name;
  ServiceIntrospection introspection = ServiceIntrospection::Contents;
  bool reentrant = false;
  const net::detail::NodeName* node = nullptr;  // 만든 노드 (nullptr = 노드 없이)
  // 도는 처리기의 수. ServiceServer::destroy 가 기다린다
  std::mutex calls_mutex;
  std::condition_variable calls_cv;
  int calls = 0;
  bool closed = false;
  virtual ~ServiceBase() = default;
  virtual std::any invoke(const std::any& request) = 0;
  // RPC 응답을 std::any를 거치지 않고 바로 인코딩한다.
  virtual std::vector<std::uint8_t> invoke_encoded(const std::any& request,
                                                   const ServiceResponseEncoder& encoder) = 0;
};

// to 에 노드가 적혀 있는데 이 서비스를 낸 노드가 아니면 std::runtime_error. self: 이 App 의 id
void check_node(const ServiceBase& service, const net::AppFilter& to, std::uint64_t self);

}  // namespace srf_engine::detail
