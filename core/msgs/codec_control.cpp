#include "srf/net/rpc_codec.hpp"

#include "srf/control/controller_manager.hpp"

#include "codec_util.hpp"

namespace srf::msgs::codec {

void register_controller_rpc_codecs() {
  net::register_rpc_codec<srf::control::ListControllersRequest>(
      "controller_manager_msgs/srv/ListControllers_Request",
      [](net::RpcWriter&, const srf::control::ListControllersRequest&) {},
      [](net::RpcReader&, srf::control::ListControllersRequest&) { return true; });
  net::register_rpc_codec<srf::control::ListControllersResponse>(
      "controller_manager_msgs/srv/ListControllers_Response",
      [](net::RpcWriter& w, const srf::control::ListControllersResponse& value) {
        encode_strings(w, value.name);
        encode_strings(w, value.type);
        encode_strings(w, value.state);
      },
      [](net::RpcReader& r, srf::control::ListControllersResponse& value) {
        value.name = decode_strings(r);
        value.type = decode_strings(r);
        value.state = decode_strings(r);
        return true;
      });
  net::register_rpc_codec<srf::control::LoadControllerRequest>(
      "controller_manager_msgs/srv/LoadController_Request",
      [](net::RpcWriter& w, const srf::control::LoadControllerRequest& value) {
        w.str(value.name);
      },
      [](net::RpcReader& r, srf::control::LoadControllerRequest& value) {
        value.name = r.str();
        return true;
      });
  net::register_rpc_codec<srf::control::LoadControllerResponse>(
      "controller_manager_msgs/srv/LoadController_Response",
      [](net::RpcWriter& w, const srf::control::LoadControllerResponse& value) {
        w.u8(value.ok ? 1U : 0U);
        w.str(value.message);
      },
      [](net::RpcReader& r, srf::control::LoadControllerResponse& value) {
        value.ok = r.u8() != 0;
        value.message = r.str();
        return true;
      });
  net::register_rpc_codec<srf::control::ConfigureControllerRequest>(
      "controller_manager_msgs/srv/ConfigureController_Request",
      [](net::RpcWriter& w, const srf::control::ConfigureControllerRequest& value) {
        w.str(value.name);
      },
      [](net::RpcReader& r, srf::control::ConfigureControllerRequest& value) {
        value.name = r.str();
        return true;
      });
  net::register_rpc_codec<srf::control::ConfigureControllerResponse>(
      "controller_manager_msgs/srv/ConfigureController_Response",
      [](net::RpcWriter& w, const srf::control::ConfigureControllerResponse& value) {
        w.u8(value.ok ? 1U : 0U);
        w.str(value.message);
      },
      [](net::RpcReader& r, srf::control::ConfigureControllerResponse& value) {
        value.ok = r.u8() != 0;
        value.message = r.str();
        return true;
      });
  net::register_rpc_codec<srf::control::SwitchControllerRequest>(
      "controller_manager_msgs/srv/SwitchController_Request",
      [](net::RpcWriter& w, const srf::control::SwitchControllerRequest& value) {
        encode_strings(w, value.start_controllers);
        encode_strings(w, value.stop_controllers);
        w.i64(value.strictness);
        w.u8(value.start_asap ? 1U : 0U);
        w.f64(value.timeout);
      },
      [](net::RpcReader& r, srf::control::SwitchControllerRequest& value) {
        value.start_controllers = decode_strings(r);
        value.stop_controllers = decode_strings(r);
        value.strictness = r.i64();
        value.start_asap = r.u8() != 0;
        value.timeout = r.f64();
        return true;
      });
  net::register_rpc_codec<srf::control::SwitchControllerResponse>(
      "controller_manager_msgs/srv/SwitchController_Response",
      [](net::RpcWriter& w, const srf::control::SwitchControllerResponse& value) {
        w.u8(value.ok ? 1U : 0U);
        w.str(value.message);
      },
      [](net::RpcReader& r, srf::control::SwitchControllerResponse& value) {
        value.ok = r.u8() != 0;
        value.message = r.str();
        return true;
      });
}

}  // namespace srf::msgs::codec
