#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <typeindex>
#include <vector>

#include "srf_engine/net/net_protocol.hpp"
#include "srf_engine/net/rpc_reader.hpp"
#include "srf_engine/net/rpc_writer.hpp"
#include "srf_engine/topic/topic_registry.hpp"
#include "srf_engine/qos.hpp"

namespace srf_engine::net {

// 토픽 메시지 타입 지원 (ROS의 type support에 해당).
// 메시지 타입 하나가 표의 한 줄이고, 전송 계층(PeerNetwork, 웹 게이트웨이, bag)은 타입을 모른 채
// 이 표만 보고 인코딩·디코딩·로컬 발행·구독·JSON 변환을 한다.
// Kind는 전송용 타입 ID다 (피어·브라우저·bag 파일이 같은 숫자를 쓴다).
struct TopicType {
  Kind kind;
  std::type_index type;
  std::string_view name;  // msgs::message_type_name<T>() — 예: "sensor_msgs/LaserScan"
  void (*encode)(RpcWriter& out, const void* message) = nullptr;  // out 뒤에 이어 쓴다
  std::shared_ptr<const void> (*decode)(const std::uint8_t* data, std::size_t size) = nullptr;
  void (*publish)(TopicRegistry& topics, const std::string& topic, std::shared_ptr<const void> message,
                  QoS qos) = nullptr;
  std::shared_ptr<srf_engine::detail::SubscriptionBase> (*subscribe)(TopicRegistry& topics, const std::string& topic,
                                                              std::function<void(const void*)> callback,
                                                              QoS qos, std::string_view node) = nullptr;  // node: 구독하는 노드 (receive_from), 없으면 빈 글
  void (*to_json)(std::string& out, const void* message) = nullptr;  // bag export용. 없으면 내보내지 않는다
};

// 등록되지 않은 타입이면 nullptr.
[[nodiscard]] const TopicType* find_topic_type(Kind kind);
[[nodiscard]] const TopicType* find_topic_type(std::type_index type);
[[nodiscard]] const TopicType* find_topic_type(std::string_view name);
[[nodiscard]] std::vector<const TopicType*> topic_types();  // 등록된 전부

// 표에 한 줄을 더한다. kind나 타입이 이미 다른 것으로 등록돼 있으면 std::invalid_argument.
// 같은 타입을 같은 kind로 다시 등록하면 아무 일도 하지 않는다.
void register_topic_type(const TopicType& type);

namespace detail {

template <class T>
struct UserCodec {
  static inline void (*encode)(RpcWriter&, const T&) = nullptr;
  static inline bool (*decode)(RpcReader&, T&) = nullptr;
  static inline void (*to_json)(std::string&, const T&) = nullptr;
};

// 타입을 아는 발행·구독 함수를 채운다 (내장 타입과 사용자 타입이 같이 쓴다).
template <class T>
void fill_routing(TopicType& type) {
  type.publish = [](TopicRegistry& topics, const std::string& topic, std::shared_ptr<const void> message, QoS qos) {
    topics.publish<T>(topic, std::static_pointer_cast<const T>(std::move(message)), qos);
  };
  type.subscribe = [](TopicRegistry& topics, const std::string& topic, std::function<void(const void*)> callback,
                      QoS qos, std::string_view node) {
    return topics.subscribe<T>(topic, [callback = std::move(callback)](const T& message) { callback(&message); }, qos, net::AppFilter{}, {}, nullptr, node)
        .base();
  };
}

}  // namespace detail

// 사용자 메시지 타입 등록 — 등록하면 네트워크(PeerNetwork)로 보내고 bag에 녹화·재생할 수 있다.
//
//   struct BatteryState { double voltage = 0; double percent = 0; };
//   SRF_MESSAGE_NAME(BatteryState, "my_robot/BatteryState")          // 전역 범위에서 한 번
//   srf_engine::net::register_topic_type<BatteryState>(
//       64,                                                            // 64~255 중 하나 (피어끼리 같아야 한다)
//       [](srf_engine::net::RpcWriter& w, const BatteryState& m) { w.f64(m.voltage); w.f64(m.percent); },
//       [](srf_engine::net::RpcReader& r, BatteryState& m) { m.voltage = r.f64(); m.percent = r.f64(); return true; });
//
// to_json(선택)을 주면 화면 (토픽 창 · srf topic echo) 에 내용이 보이고 srf bag export로도 내보낼 수 있다.
//   필드 이름은 메시지 정의 그대로. 바이트 배열은 내용 대신 크기만: out += "\"data\":" + json_bytes(m.data.size()) → "data":"<921600 bytes>"
[[nodiscard]] std::string json_bytes(std::size_t size);  // "<N bytes>" (따옴표까지)

template <class T>
void register_topic_type(std::uint8_t kind, void (*encode)(RpcWriter&, const T&), bool (*decode)(RpcReader&, T&),
                         void (*to_json)(std::string&, const T&) = nullptr) {
  detail::UserCodec<T>::encode = encode;
  detail::UserCodec<T>::decode = decode;
  detail::UserCodec<T>::to_json = to_json;
  TopicType type{static_cast<Kind>(kind), std::type_index(typeid(T)), msgs::message_type_name<T>()};
  type.encode = [](RpcWriter& out, const void* message) { detail::UserCodec<T>::encode(out, *static_cast<const T*>(message)); };
  type.decode = [](const std::uint8_t* data, std::size_t size) -> std::shared_ptr<const void> {
    RpcReader reader(data, size);
    auto value = std::make_shared<T>();
    if (!detail::UserCodec<T>::decode(reader, *value) || !reader.ok()) {
      return {};
    }
    return std::shared_ptr<const T>(std::move(value));
  };
  if (to_json != nullptr) {
    type.to_json = [](std::string& out, const void* message) {
      detail::UserCodec<T>::to_json(out, *static_cast<const T*>(message));
    };
  }
  detail::fill_routing<T>(type);
  register_topic_type(type);
}

}  // namespace srf_engine::net
