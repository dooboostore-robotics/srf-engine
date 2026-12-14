#include "srf_engine/util/env.hpp"

#include <cstdlib>

#include "srf_engine/util/strings.hpp"

namespace srf_engine::env {

std::string get(const char* name, const std::string& fallback) {
  const char* value = std::getenv(name);
  return value != nullptr && *value != '\0' ? std::string(value) : fallback;
}

int get(const char* name, int fallback) {
  const auto value = srf_engine::strings::to_int(get(name, std::string()));
  return value ? static_cast<int>(*value) : fallback;
}

double get(const char* name, double fallback) {
  return srf_engine::strings::to_double(get(name, std::string())).value_or(fallback);
}

bool flag(const char* name, bool fallback) {
  const std::string value = srf_engine::strings::lower(get(name, std::string()));
  if (value.empty()) return fallback;
  return value != "0" && value != "false" && value != "off" && value != "no";
}

}  // namespace srf_engine::env
