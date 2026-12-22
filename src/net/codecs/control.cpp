#include "srf_engine/net/rpc_codec.hpp"

#include "srf_engine/control/controller_manager_node.hpp"

#include "codec_util.hpp"

namespace srf_engine::msgs::codec {

void register_controller_rpc_codecs() {
  net::register_rpc_codec<srf_engine::control::ListControllersRequest>(
      "controller_manager_msgs/srv/ListControllers_Request",
      [](net::RpcWriter&, const srf_engine::control::ListControllersRequest&) {},
      [](net::RpcReader&, srf_engine::control::ListControllersRequest&) { return true; });
  net::register_rpc_codec<srf_engine::control::ListControllersResponse>(
      "controller_manager_msgs/srv/ListControllers_Response",
      [](net::RpcWriter& w, const srf_engine::control::ListControllersResponse& value) {
        encode_strings(w, value.name);
        encode_strings(w, value.type);
        encode_strings(w, value.state);
      },
      [](net::RpcReader& r, srf_engine::control::ListControllersResponse& value) {
        value.name = decode_strings(r);
        value.type = decode_strings(r);
        value.state = decode_strings(r);
        return true;
      });
  net::register_rpc_codec<srf_engine::control::ListControllerTypesRequest>(
      "controller_manager_msgs/srv/ListControllerTypes_Request",
      [](net::RpcWriter&, const srf_engine::control::ListControllerTypesRequest&) {},
      [](net::RpcReader&, srf_engine::control::ListControllerTypesRequest&) { return true; });
  net::register_rpc_codec<srf_engine::control::ListControllerTypesResponse>(
      "controller_manager_msgs/srv/ListControllerTypes_Response",
      [](net::RpcWriter& w, const srf_engine::control::ListControllerTypesResponse& value) {
        encode_strings(w, value.types);
        encode_strings(w, value.base_classes);
      },
      [](net::RpcReader& r, srf_engine::control::ListControllerTypesResponse& value) {
        value.types = decode_strings(r);
        value.base_classes = decode_strings(r);
        return true;
      });
  net::register_rpc_codec<srf_engine::control::LoadControllerRequest>(
      "controller_manager_msgs/srv/LoadController_Request",
      [](net::RpcWriter& w, const srf_engine::control::LoadControllerRequest& value) {
        w.str(value.name);
      },
      [](net::RpcReader& r, srf_engine::control::LoadControllerRequest& value) {
        value.name = r.str();
        return true;
      });
  net::register_rpc_codec<srf_engine::control::LoadControllerResponse>(
      "controller_manager_msgs/srv/LoadController_Response",
      [](net::RpcWriter& w, const srf_engine::control::LoadControllerResponse& value) {
        w.u8(value.ok ? 1U : 0U);
        w.str(value.message);
      },
      [](net::RpcReader& r, srf_engine::control::LoadControllerResponse& value) {
        value.ok = r.u8() != 0;
        value.message = r.str();
        return true;
      });
  net::register_rpc_codec<srf_engine::control::ConfigureControllerRequest>(
      "controller_manager_msgs/srv/ConfigureController_Request",
      [](net::RpcWriter& w, const srf_engine::control::ConfigureControllerRequest& value) {
        w.str(value.name);
      },
      [](net::RpcReader& r, srf_engine::control::ConfigureControllerRequest& value) {
        value.name = r.str();
        return true;
      });
  net::register_rpc_codec<srf_engine::control::ConfigureControllerResponse>(
      "controller_manager_msgs/srv/ConfigureController_Response",
      [](net::RpcWriter& w, const srf_engine::control::ConfigureControllerResponse& value) {
        w.u8(value.ok ? 1U : 0U);
        w.str(value.message);
      },
      [](net::RpcReader& r, srf_engine::control::ConfigureControllerResponse& value) {
        value.ok = r.u8() != 0;
        value.message = r.str();
        return true;
      });
  net::register_rpc_codec<srf_engine::control::SwitchControllerRequest>(
      "controller_manager_msgs/srv/SwitchController_Request",
      [](net::RpcWriter& w, const srf_engine::control::SwitchControllerRequest& value) {
        encode_strings(w, value.start_controllers);
        encode_strings(w, value.stop_controllers);
        w.i64(value.strictness);
        w.u8(value.start_asap ? 1U : 0U);
        w.f64(value.timeout);
      },
      [](net::RpcReader& r, srf_engine::control::SwitchControllerRequest& value) {
        value.start_controllers = decode_strings(r);
        value.stop_controllers = decode_strings(r);
        value.strictness = r.i64();
        value.start_asap = r.u8() != 0;
        value.timeout = r.f64();
        return true;
      });
  net::register_rpc_codec<srf_engine::control::SwitchControllerResponse>(
      "controller_manager_msgs/srv/SwitchController_Response",
      [](net::RpcWriter& w, const srf_engine::control::SwitchControllerResponse& value) {
        w.u8(value.ok ? 1U : 0U);
        w.str(value.message);
      },
      [](net::RpcReader& r, srf_engine::control::SwitchControllerResponse& value) {
        value.ok = r.u8() != 0;
        value.message = r.str();
        return true;
      });
}

}  // namespace srf_engine::msgs::codec
