#pragma once

#include <functional>
#include <string>
#include <typeindex>

#include "srf_engine/msgs.hpp"
#include "srf_engine/service/service_introspection.hpp"

namespace srf_engine::detail {

// 불린 것을 내는 길 (Context 가 단다)
struct ServiceEvents {
  std::function<bool(const std::string& service)> wanted;  // 이 이벤트를 듣는 곳이 있나
  // event 의 내용을 채워 낸다. value: 요청이나 답 (nullptr = 없다)
  std::function<void(const std::string& service, msgs::ServiceEvent event, std::type_index type, const void* value, ServiceIntrospection introspection)> publish;
};

}  // namespace srf_engine::detail
