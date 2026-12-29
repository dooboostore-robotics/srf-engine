#include "srf_engine/net/rpc.hpp"

namespace srf_engine::msgs::codec {
void register_basic_rpc_codecs();
void register_parameter_rpc_codecs();
void register_controller_rpc_codecs();
void register_action_rpc_codecs();
void register_lifecycle_rpc_codecs();
}  // namespace srf_engine::msgs::codec

namespace srf_engine::net {

void register_builtin_rpc_codecs() {
  msgs::codec::register_basic_rpc_codecs();
  msgs::codec::register_parameter_rpc_codecs();
  msgs::codec::register_controller_rpc_codecs();
  msgs::codec::register_lifecycle_rpc_codecs();
  msgs::codec::register_action_rpc_codecs();
}

void register_builtin_action_codecs() {
  msgs::codec::register_action_rpc_codecs();
}

}  // namespace srf_engine::net
