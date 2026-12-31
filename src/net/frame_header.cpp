#include "frame_header.hpp"

#include <cmath>
#include <string_view>

#include "pack.hpp"
#include "srf_engine/net/rpc_reader.hpp"
#include "srf_engine/service/service_introspection.hpp"

namespace srf_engine::net {

void write_qos(RpcWriter& writer, QoS qos, std::uint64_t origin, std::uint32_t seq, double sent, std::uint32_t node) {
  const std::size_t depth = qos.depth.value_or(0);
  writer.u16(static_cast<std::uint16_t>(depth > 0xFFFFu ? 0xFFFFu : depth));
  writer.u8(qos.latched() ? 1U : 0U);
  writer.u32(static_cast<std::uint32_t>(origin & 0xFFFFFFFFu));
  writer.u32(static_cast<std::uint32_t>(origin >> 32));
  writer.u32(seq);
  writer.f64(sent);
  writer.f64(qos.lifespan);
  writer.f64(qos.deadline);
  writer.u32(node);
}

// little endian, write_qos 와 같은 순서
std::pair<std::uint64_t, std::uint32_t> read_origin(const Frame& frame) {
  const auto u32 = [&](std::size_t at) {
    std::uint32_t value = 0;
    for (int i = 0; i < 4; ++i) value |= static_cast<std::uint32_t>(frame.payload[at + static_cast<std::size_t>(i)]) << (8 * i);
    return value;
  };
  return {static_cast<std::uint64_t>(u32(3)) | (static_cast<std::uint64_t>(u32(7)) << 32), u32(11)};
}

QoS read_qos(const Frame& frame) {
  RpcReader reader(frame.payload);
  const std::uint16_t depth = reader.u16();
  const bool latched = reader.u8() != 0;
  QoS qos{depth == 0 ? std::nullopt : std::optional<std::size_t>(depth), latched ? Durability::TransientLocal : Durability::Volatile};
  (void)reader.u32(), (void)reader.u32(), (void)reader.u32();  // origin · seq (read_origin)
  (void)reader.f64();                                          // sent (read_sent)
  const auto seconds = [](double value) { return std::isfinite(value) && value > 0.0 ? value : 0.0; };
  qos.lifespan = seconds(reader.f64());
  qos.deadline = seconds(reader.f64());
  return qos;
}

double read_sent(const Frame& frame) {
  RpcReader reader(frame.payload.data() + 15, sizeof(double));
  return reader.f64();
}

std::uint32_t read_node(const Frame& frame) {
  RpcReader reader(frame.payload.data() + kQosHeaderSize - sizeof(std::uint32_t), sizeof(std::uint32_t));
  return reader.u32();
}

bool is_topic(const Frame& frame) { return (frame.type == kFramePeerTopic || frame.type == kFramePeerTopicPacked) && frame.payload.size() >= kQosHeaderSize; }

std::size_t queue_keep(const Frame& frame) {
  if (!is_topic(frame)) return 0;
  return static_cast<std::size_t>(frame.payload[0]) | (static_cast<std::size_t>(frame.payload[1]) << 8);
}

bool is_rpc(const Frame& frame) { return frame.type == kFrameRpcRequest || frame.type == kFrameRpcResponse; }
bool tells_calls(const Frame& frame) { return frame.type == kFrameActionEvent || bare_topic(frame.topic).ends_with(SERVICE_EVENT_SUFFIX); }

std::string addressed_topic(const std::string& topic, const Address& to) {
  RpcWriter writer;
  for (const auto& [app, seal] : to) writer.u64(app);
  for (const auto& [app, seal] : to) write_seal(writer, seal);
  return topic + '\0' + std::string(writer.data.begin(), writer.data.end());
}
std::optional<std::pair<std::string, Address>> read_address(const std::string& text) {
  const auto nul = text.find('\0');
  if (nul == std::string::npos) return std::nullopt;
  RpcReader reader(reinterpret_cast<const std::uint8_t*>(text.data()) + nul + 1, text.size() - nul - 1);
  Address to(reader.remaining() / (8 + kSealSize));
  for (auto& [app, seal] : to) app = reader.u64();
  for (auto& [app, seal] : to) seal = read_seal(reader);
  return std::pair{text.substr(0, nul), std::move(to)};
}
std::string bare_topic(const std::string& topic) { return topic.substr(0, topic.find_first_of(std::string_view("\0\1", 2))); }
std::string queue_topic(const std::string& topic) {
  const auto nul = topic.find('\0');
  return nul == std::string::npos ? topic : topic.substr(0, nul + 1 + (topic.size() - nul - 1) / (8 + kSealSize) * 8);
}

}  // namespace srf_engine::net
