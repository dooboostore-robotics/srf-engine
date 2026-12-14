#pragma once

#include <string>

namespace srf_engine::env {

// 환경 변수 읽기. 없거나 비었거나 형식이 틀리면 fallback.
std::string get(const char* name, const std::string& fallback);
inline std::string get(const char* name, const char* fallback) { return get(name, std::string(fallback)); }
int get(const char* name, int fallback);
double get(const char* name, double fallback);
// "0" / "false" / "off" / "no" 면 false, 그 밖의 값이면 true
bool flag(const char* name, bool fallback);

}  // namespace srf_engine::env
