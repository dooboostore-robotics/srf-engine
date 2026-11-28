#pragma once

#include <string>

namespace srf::http {

struct Response {
  bool ok = false;
  int status = 0;
  std::string body;
  std::string error;
};

// 의존성 없는 HTTP/1.1 클라이언트 (POSIX 소켓, http:// 만). sidecar(VLM·VLA)·Ollama 호출, health 확인.
Response post_json(const std::string& url, const std::string& body, double timeout_s);
Response get(const std::string& url, double timeout_s);

}  // namespace srf::http
