#include "srf/util/env.hpp"

#include <cstdlib>

#include "srf/util/strings.hpp"

namespace srf::env {

std::string get(const char* name, const std::string& fallback) {
  const char* value = std::getenv(name);
  return value != nullptr && *value != '\0' ? std::string(value) : fallback;
}

int get(const char* name, int fallback) {
  const auto value = srf::strings::to_int(get(name, std::string()));
  return value ? static_cast<int>(*value) : fallback;
}

double get(const char* name, double fallback) {
  return srf::strings::to_double(get(name, std::string())).value_or(fallback);
}

bool flag(const char* name, bool fallback) {
  const std::string value = srf::strings::lower(get(name, std::string()));
  if (value.empty()) return fallback;
  return value != "0" && value != "false" && value != "off" && value != "no";
}

}  // namespace srf::env
