#include "srf_engine/msgs/lifecycle_msgs.hpp"

#include "codec_util.hpp"
#include "srf_engine/net/rpc_codec.hpp"

namespace srf_engine::msgs::codec {

using namespace lifecycle_msgs;

namespace {

// State · Transition 은 꼴이 같다: 번호 + 이름
template <class T>
void encode_id(RpcWriter& w, const T& value) {
  w.u8(value.id);
  w.str(value.label);
}
template <class T>
T decode_id(RpcReader& r) {
  T value;
  value.id = r.u8();
  value.label = r.str();
  return value;
}

template <class T>
void register_empty() {
  net::register_rpc_codec<T>(std::string(message_type_name<T>()), [](RpcWriter&, const T&) {}, [](RpcReader&, T&) { return true; });
}

}  // namespace

void register_lifecycle_rpc_codecs() {
  register_empty<GetStateRequest>();
  register_empty<GetAvailableStatesRequest>();
  register_empty<GetAvailableTransitionsRequest>();
  net::register_rpc_codec<ChangeStateRequest>(
      std::string(message_type_name<ChangeStateRequest>()),
      [](RpcWriter& w, const ChangeStateRequest& value) { encode_id(w, value.transition); },
      [](RpcReader& r, ChangeStateRequest& value) {
        value.transition = decode_id<Transition>(r);
        return true;
      });
  net::register_rpc_codec<ChangeStateResponse>(
      std::string(message_type_name<ChangeStateResponse>()),
      [](RpcWriter& w, const ChangeStateResponse& value) { w.u8(value.success ? 1 : 0); },
      [](RpcReader& r, ChangeStateResponse& value) {
        value.success = r.u8() != 0;
        return true;
      });
  net::register_rpc_codec<GetStateResponse>(
      std::string(message_type_name<GetStateResponse>()),
      [](RpcWriter& w, const GetStateResponse& value) { encode_id(w, value.current_state); },
      [](RpcReader& r, GetStateResponse& value) {
        value.current_state = decode_id<State>(r);
        return true;
      });
  net::register_rpc_codec<GetAvailableStatesResponse>(
      std::string(message_type_name<GetAvailableStatesResponse>()),
      [](RpcWriter& w, const GetAvailableStatesResponse& value) {
        w.u8(static_cast<std::uint8_t>(value.available_states.size()));
        for (const auto& state : value.available_states) encode_id(w, state);
      },
      [](RpcReader& r, GetAvailableStatesResponse& value) {
        for (std::uint8_t left = r.u8(); left > 0 && r.ok(); --left) value.available_states.push_back(decode_id<State>(r));
        return r.ok();
      });
  net::register_rpc_codec<GetAvailableTransitionsResponse>(
      std::string(message_type_name<GetAvailableTransitionsResponse>()),
      [](RpcWriter& w, const GetAvailableTransitionsResponse& value) {
        w.u8(static_cast<std::uint8_t>(value.available_transitions.size()));
        for (const auto& item : value.available_transitions) encode_id(w, item.transition), encode_id(w, item.start_state), encode_id(w, item.goal_state);
      },
      [](RpcReader& r, GetAvailableTransitionsResponse& value) {
        for (std::uint8_t left = r.u8(); left > 0 && r.ok(); --left) {
          TransitionDescription item;
          item.transition = decode_id<Transition>(r);
          item.start_state = decode_id<State>(r);
          item.goal_state = decode_id<State>(r);
          value.available_transitions.push_back(std::move(item));
        }
        return r.ok();
      });
}

}  // namespace srf_engine::msgs::codec
