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
// 서버가 돌려준 글을 보이기 전에: 요청 주소의 ? 뒤를 그대로 되풀이한 곳을 "…" 로 (모르는 이름이라고 주소를 통째로 답하는 서버가 많다).
// 한계: 글자 그대로 되풀이한 것만 본다 (HTML · JSON 으로 바뀐 꼴이나 값만 되풀이한 것은 그대로 남는다). 답을 읽는 데는 쓰지 않는다: 짧은 ? 뒤면 멀쩡한 낱말이 깨진다
[[nodiscard]] std::string without_query(std::string text, const std::string& url);

}  // namespace srf_engine::http
