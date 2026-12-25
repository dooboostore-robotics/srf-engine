#pragma once

#include <string>

namespace srf_engine::http {

struct Response {
  bool ok = false;
  int status = 0;
  std::string body;
  std::string error;
};

// 의존성 없는 HTTP/1.1 클라이언트 (POSIX 소켓, http:// 만). sidecar(VLM·VLA)·Ollama 호출, health 확인.
Response post_json(const std::string& url, const std::string& body, double timeout_s);
// 본문을 그대로 (바이트) 보낸다 — multipart/form-data 등. content_type 은 헤더 값 그대로 (boundary 포함)
Response post(const std::string& url, const std::string& content_type, const std::string& body, double timeout_s);
Response get(const std::string& url, double timeout_s);
// 로그 · 상태 · 화면에 보일 주소: 열쇠가 들 수 있는 "사용자:비밀번호@" 와 ? 뒤를 뺀다. 위의 error 는 이미 이것을 쓴다
[[nodiscard]] std::string shown_url(const std::string& url);

}  // namespace srf_engine::http
