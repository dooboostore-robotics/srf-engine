#include "srf_engine/net/rpc_codec.hpp"

#include "srf_engine/msgs/controller_manager_msgs.hpp"

#include "codec_util.hpp"

namespace srf_engine::msgs::codec {

void register_controller_rpc_codecs() {
  net::register_rpc_codec<controller_manager_msgs::ListControllersRequest>(
      "controller_manager_msgs/srv/ListControllers_Request",
      [](net::RpcWriter&, const controller_manager_msgs::ListControllersRequest&) {},
      [](net::RpcReader&, controller_manager_msgs::ListControllersRequest&) { return true; });
  net::register_rpc_codec<controller_manager_msgs::ListControllersResponse>(
      "controller_manager_msgs/srv/ListControllers_Response",
      [](net::RpcWriter& w, const controller_manager_msgs::ListControllersResponse& value) {
        encode_strings(w, value.name);
        encode_strings(w, value.type);
        encode_strings(w, value.state);
      },
      [](net::RpcReader& r, controller_manager_msgs::ListControllersResponse& value) {
        value.name = decode_strings(r);
        value.type = decode_strings(r);
        value.state = decode_strings(r);
        return true;
      });
  net::register_rpc_codec<controller_manager_msgs::ListControllerTypesRequest>(
      "controller_manager_msgs/srv/ListControllerTypes_Request",
      [](net::RpcWriter&, const controller_manager_msgs::ListControllerTypesRequest&) {},
      [](net::RpcReader&, controller_manager_msgs::ListControllerTypesRequest&) { return true; });
  net::register_rpc_codec<controller_manager_msgs::ListControllerTypesResponse>(
      "controller_manager_msgs/srv/ListControllerTypes_Response",
      [](net::RpcWriter& w, const controller_manager_msgs::ListControllerTypesResponse& value) {
        encode_strings(w, value.types);
        encode_strings(w, value.base_classes);
      },
      [](net::RpcReader& r, controller_manager_msgs::ListControllerTypesResponse& value) {
        value.types = decode_strings(r);
        value.base_classes = decode_strings(r);
        return true;
      });
  net::register_rpc_codec<controller_manager_msgs::LoadControllerRequest>(
      "controller_manager_msgs/srv/LoadController_Request",
      [](net::RpcWriter& w, const controller_manager_msgs::LoadControllerRequest& value) {
        w.str(value.name);
      },
      [](net::RpcReader& r, controller_manager_msgs::LoadControllerRequest& value) {
        value.name = r.str();
        return true;
      });
  net::register_rpc_codec<controller_manager_msgs::LoadControllerResponse>(
      "controller_manager_msgs/srv/LoadController_Response",
      [](net::RpcWriter& w, const controller_manager_msgs::LoadControllerResponse& value) {
        w.u8(value.ok ? 1U : 0U);
        w.str(value.message);
      },
      [](net::RpcReader& r, controller_manager_msgs::LoadControllerResponse& value) {
        value.ok = r.u8() != 0;
        value.message = r.str();
        return true;
      });
  net::register_rpc_codec<controller_manager_msgs::ConfigureControllerRequest>(
      "controller_manager_msgs/srv/ConfigureController_Request",
      [](net::RpcWriter& w, const controller_manager_msgs::ConfigureControllerRequest& value) {
        w.str(value.name);
      },
      [](net::RpcReader& r, controller_manager_msgs::ConfigureControllerRequest& value) {
        value.name = r.str();
        return true;
      });
  net::register_rpc_codec<controller_manager_msgs::ConfigureControllerResponse>(
      "controller_manager_msgs/srv/ConfigureController_Response",
      [](net::RpcWriter& w, const controller_manager_msgs::ConfigureControllerResponse& value) {
        w.u8(value.ok ? 1U : 0U);
        w.str(value.message);
      },
      [](net::RpcReader& r, controller_manager_msgs::ConfigureControllerResponse& value) {
        value.ok = r.u8() != 0;
        value.message = r.str();
        return true;
      });
  net::register_rpc_codec<controller_manager_msgs::SwitchControllerRequest>(
      "controller_manager_msgs/srv/SwitchController_Request",
      [](net::RpcWriter& w, const controller_manager_msgs::SwitchControllerRequest& value) {
        encode_strings(w, value.start_controllers);
        encode_strings(w, value.stop_controllers);
        w.i64(value.strictness);
        w.u8(value.start_asap ? 1U : 0U);
        w.f64(value.timeout);
      },
      [](net::RpcReader& r, controller_manager_msgs::SwitchControllerRequest& value) {
        value.start_controllers = decode_strings(r);
        value.stop_controllers = decode_strings(r);
        value.strictness = r.i64();
        value.start_asap = r.u8() != 0;
        value.timeout = r.f64();
        return true;
      });
  net::register_rpc_codec<controller_manager_msgs::SwitchControllerResponse>(
      "controller_manager_msgs/srv/SwitchController_Response",
      [](net::RpcWriter& w, const controller_manager_msgs::SwitchControllerResponse& value) {
        w.u8(value.ok ? 1U : 0U);
        w.str(value.message);
      },
      [](net::RpcReader& r, controller_manager_msgs::SwitchControllerResponse& value) {
        value.ok = r.u8() != 0;
        value.message = r.str();
        return true;
      });
}

}  // namespace srf_engine::msgs::codec
