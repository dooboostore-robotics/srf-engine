#pragma once

#include "srf_engine/net/app_filter.hpp"
#include "srf_engine/net/origin_state.hpp"

namespace srf_engine::net::detail {

class PublishTargetScope {
 public:
  explicit PublishTargetScope(const AppFilter& to) : previous_(publish_target()) { publish_target() = to; }
  ~PublishTargetScope() { publish_target() = previous_; }
  PublishTargetScope(const PublishTargetScope&) = delete;
  PublishTargetScope& operator=(const PublishTargetScope&) = delete;

 private:
  AppFilter previous_;
};

}  // namespace srf_engine::net::detail
