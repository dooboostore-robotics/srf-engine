#include "srf_engine/net/rpc_codec.hpp"

#include "srf_engine/msgs.hpp"
#include "srf_engine/msgs/nvblox_msgs.hpp"
#include "srf_engine/net/topic_codec.hpp"

namespace srf_engine::msgs::codec {

namespace {
// 토픽으로도 가는 메시지: 토픽 코덱을 그대로 쓴다 (형식 하나)
template <class T>
void like_the_topic(const char* name) {
  net::register_rpc_codec<T>(
      name, [name](net::RpcWriter& w, const T& value) { net::find_topic_type(name)->encode(w, &value); },
      [name](net::RpcReader& r, T& value) {
        const auto decoded = net::find_topic_type(name)->decode(r.rest(), r.remaining());
        if (!decoded) return false;
        value = *static_cast<const T*>(decoded.get());
        r.skip(r.remaining());
        return true;
      });
}
}  // namespace

void register_basic_rpc_codecs() {
  net::register_rpc_codec<msgs::Empty>(
      "std_msgs/Empty", [](net::RpcWriter&, const msgs::Empty&) {},
      [](net::RpcReader&, msgs::Empty&) { return true; });
  net::register_rpc_codec<msgs::String>(
      "std_msgs/String",
      [](net::RpcWriter& w, const msgs::String& value) { w.str(value.data); },
      [](net::RpcReader& r, msgs::String& value) {
        value.data = r.str();
        return true;
      });
  net::register_rpc_codec<msgs::Bool>(
      "std_msgs/Bool",
      [](net::RpcWriter& w, const msgs::Bool& value) { w.u8(value.data ? 1U : 0U); },
      [](net::RpcReader& r, msgs::Bool& value) {
        value.data = r.u8() != 0;
        return true;
      });

  like_the_topic<msgs::MapMarkers>("srf_msgs/MapMarkers");      // 지도 마커·구역 (map_marker/upsert·set 요청)
  like_the_topic<msgs::nvblox_msgs::Mesh>("nvblox_msgs/Mesh");  // 지금 쌓는 면 전체 (<노드>/get_mesh 의 답)

  net::register_rpc_codec<msgs::SetBoolRequest>(
      "std_srvs/SetBool_Request",
      [](net::RpcWriter& w, const msgs::SetBoolRequest& value) {
        w.u8(value.data ? 1U : 0U);
      },
      [](net::RpcReader& r, msgs::SetBoolRequest& value) {
        value.data = r.u8() != 0;
        return true;
      });
  net::register_rpc_codec<msgs::SetBoolResponse>(
      "std_srvs/SetBool_Response",
      [](net::RpcWriter& w, const msgs::SetBoolResponse& value) {
        w.u8(value.success ? 1U : 0U);
        w.str(value.message);
      },
      [](net::RpcReader& r, msgs::SetBoolResponse& value) {
        value.success = r.u8() != 0;
        value.message = r.str();
        return true;
      });
  net::register_rpc_codec<msgs::TriggerRequest>(
      "std_srvs/Trigger_Request", [](net::RpcWriter&, const msgs::TriggerRequest&) {},
      [](net::RpcReader&, msgs::TriggerRequest&) { return true; });
  net::register_rpc_codec<msgs::TriggerResponse>(
      "std_srvs/Trigger_Response",
      [](net::RpcWriter& w, const msgs::TriggerResponse& value) {
        w.u8(value.success ? 1U : 0U);
        w.str(value.message);
      },
      [](net::RpcReader& r, msgs::TriggerResponse& value) {
        value.success = r.u8() != 0;
        value.message = r.str();
        return true;
      });
  net::register_rpc_codec<msgs::ServerRequest>(
      "srf_msgs/Server_Request",
      [](net::RpcWriter& w, const msgs::ServerRequest& value) {
        w.str(value.host);
        w.u16(value.port);
        w.str(value.public_key);
      },
      [](net::RpcReader& r, msgs::ServerRequest& value) {
        value.host = r.str();
        value.port = r.u16();
        value.public_key = r.str();
        return true;
      });
}

}  // namespace srf_engine::msgs::codec
