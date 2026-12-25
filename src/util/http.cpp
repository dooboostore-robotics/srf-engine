#include "srf_engine/util/http.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <poll.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <string_view>

namespace srf_engine::http {

namespace {

struct Endpoint {
  bool ok = false;
  std::string host;
  std::uint16_t port = 80;
  std::string path;
  std::string error;
};

Endpoint parse_endpoint(const std::string& url) {
  constexpr std::string_view kScheme = "http://";
  Endpoint endpoint;
  if (url.rfind(kScheme, 0) != 0) {
    endpoint.error = "only http:// URLs work: " + shown_url(url);
    return endpoint;
  }
  std::string rest = url.substr(kScheme.size());
  const std::size_t end_of_host = std::min(rest.find_first_of("/?#"), rest.size());
  std::string authority = rest.substr(0, end_of_host);
  authority.erase(0, authority.rfind('@') + 1);  // "사용자:비밀번호@" 는 보내지 않는다. 남겨 두면 아래 오류 글에 실린다
  endpoint.path = rest.substr(end_of_host);
  if (endpoint.path.empty() || endpoint.path[0] != '/') endpoint.path.insert(0, "/");
  const std::size_t colon = authority.rfind(':');
  if (colon != std::string::npos) {
    endpoint.host = authority.substr(0, colon);
    const std::string port = authority.substr(colon + 1);
    char* end = nullptr;
    const unsigned long value = std::strtoul(port.c_str(), &end, 10);
    if (end == port.c_str() || value == 0 || value > 65535) {
      endpoint.error = "wrong port: " + port;
      return endpoint;
    }
    endpoint.port = static_cast<std::uint16_t>(value);
  } else {
    endpoint.host = authority;
  }
  if (endpoint.host.empty()) {
    endpoint.error = "the host is empty";
    return endpoint;
  }
  endpoint.ok = true;
  return endpoint;
}

int timeout_ms(double seconds) {
  return static_cast<int>(seconds * 1000.0);
}

void set_timeouts(int fd, double timeout_s) {
  struct timeval timeout {};
  timeout.tv_sec = static_cast<long>(timeout_s);
  timeout.tv_usec = static_cast<long>((timeout_s - static_cast<double>(timeout.tv_sec)) * 1e6);
  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
  setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
}

int connect_socket(const Endpoint& endpoint, double timeout_s, std::string& error) {
  struct addrinfo hints {};
  hints.ai_family = AF_UNSPEC;
  hints.ai_socktype = SOCK_STREAM;
  struct addrinfo* result = nullptr;
  const std::string port = std::to_string(endpoint.port);
  const int lookup = getaddrinfo(endpoint.host.c_str(), port.c_str(), &hints, &result);
  if (lookup != 0) {
    error = std::string("DNS failed: ") + gai_strerror(lookup);
    return -1;
  }
  int fd = -1;
  for (struct addrinfo* address = result; address != nullptr; address = address->ai_next) {
    fd = socket(address->ai_family, address->ai_socktype, address->ai_protocol);
    if (fd < 0) {
      continue;
    }
#ifdef SO_NOSIGPIPE
    const int enabled = 1;
    setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &enabled, sizeof(enabled));
#endif
    const int flags = fcntl(fd, F_GETFL, 0);
    fcntl(fd, F_SETFL, flags | O_NONBLOCK);

    int result_code = connect(fd, address->ai_addr, address->ai_addrlen);
    if (result_code < 0 && (errno == EINPROGRESS || errno == EWOULDBLOCK)) {
      struct pollfd descriptor {fd, POLLOUT, 0};
      if (poll(&descriptor, 1, timeout_ms(timeout_s)) == 1) {
        int socket_error = 0;
        socklen_t length = sizeof(socket_error);
        if (getsockopt(fd, SOL_SOCKET, SO_ERROR, &socket_error, &length) == 0 &&
            socket_error == 0) {
          result_code = 0;
        }
      }
    }
    if (result_code == 0) {
      fcntl(fd, F_SETFL, flags);
      set_timeouts(fd, timeout_s);
      break;
    }
    close(fd);
    fd = -1;
  }
  freeaddrinfo(result);
  if (fd < 0) {
    error = "cannot connect: " + endpoint.host + ":" + port;
  }
  return fd;
}

bool send_all(int fd, std::string_view data, std::string& error) {
  std::size_t sent = 0;
  while (sent < data.size()) {
#ifdef MSG_NOSIGNAL
    const ssize_t count = send(fd, data.data() + sent, data.size() - sent, MSG_NOSIGNAL);  // keep-alive 연결이 서버 쪽에서 닫혔어도 SIGPIPE 로 죽지 않게
#else
    const ssize_t count = send(fd, data.data() + sent, data.size() - sent, 0);
#endif
    if (count > 0) {
      sent += static_cast<std::size_t>(count);
      continue;
    }
    if (count < 0 && errno == EINTR) {
      continue;
    }
    error = "send failed: ";
    error += std::strerror(errno);
    return false;
  }
  return true;
}

bool receive_all(int fd, std::string& out, std::string& error) {
  char buffer[8192];
  while (true) {
    const ssize_t count = recv(fd, buffer, sizeof(buffer), 0);
    if (count > 0) {
      out.append(buffer, static_cast<std::size_t>(count));
      if (out.size() > 16U * 1024U * 1024U) {
        error = "the response is too large";
        return false;
      }
      continue;
    }
    if (count == 0) {
      return true;
    }
    if (errno == EINTR) {
      continue;
    }
    if (errno == EAGAIN || errno == EWOULDBLOCK) {
      error = "the response timed out";
    } else {
      error = std::string("recv failed: ") + std::strerror(errno);
    }
    return false;
  }
}

std::string decode_chunked(std::string_view body) {
  std::string out;
  std::size_t position = 0;
  while (position < body.size()) {
    const std::size_t line_end = body.find("\r\n", position);
    if (line_end == std::string_view::npos) {
      break;
    }
    std::string size_text(body.substr(position, line_end - position));
    const std::size_t extension = size_text.find(';');
    if (extension != std::string::npos) {
      size_text.resize(extension);
    }
    char* end = nullptr;
    const unsigned long size = std::strtoul(size_text.c_str(), &end, 16);
    if (end == size_text.c_str() || size == 0) {
      break;
    }
    position = line_end + 2;
    if (position + size > body.size()) {
      break;
    }
    out.append(body.substr(position, static_cast<std::size_t>(size)));
    position += static_cast<std::size_t>(size) + 2;
  }
  return out;
}

int parse_status(std::string_view status_line) {
  const std::size_t space = status_line.find(' ');
  if (space == std::string_view::npos) {
    return 0;
  }
  const std::string_view code = status_line.substr(space + 1, 3);
  return std::atoi(std::string(code).c_str());
}

bool has_header_value(std::string_view headers, std::string_view name,
                      std::string_view value) {
  std::size_t position = 0;
  while (position < headers.size()) {
    const std::size_t line_end = headers.find("\r\n", position);
    std::string_view line =
        line_end == std::string_view::npos ? headers.substr(position)
                                           : headers.substr(position, line_end - position);
    if (line.size() >= name.size() &&
        std::equal(name.begin(), name.end(), line.begin(),
                   [](char left, char right) {
                     return std::tolower(static_cast<unsigned char>(left)) ==
                            std::tolower(static_cast<unsigned char>(right));
                   })) {
      const std::string_view rest = line.substr(name.size());
      if (rest.find(value) != std::string_view::npos) {
        return true;
      }
    }
    if (line_end == std::string_view::npos) {
      break;
    }
    position = line_end + 2;
  }
  return false;
}

// 헤더 + Content-Length 만큼만 읽는다 (keep-alive 연결은 서버가 닫지 않는다). Content-Length 가 없으면 닫힐 때까지 → reusable=false
bool receive_response(int fd, std::string& out, bool& reusable, std::string& error) {
  char buffer[8192];
  std::size_t want = std::string::npos;
  reusable = false;
  while (true) {
    if (want == std::string::npos) {
      if (const std::size_t header_end = out.find("\r\n\r\n"); header_end != std::string::npos) {
        const std::string_view headers(out.data(), header_end);
        std::size_t position = 0;
        while (position < headers.size()) {
          const std::size_t line_end = std::min(headers.find("\r\n", position), headers.size());
          const std::string_view line = headers.substr(position, line_end - position);
          std::string lower(line.substr(0, std::min<std::size_t>(line.size(), 16)));
          std::transform(lower.begin(), lower.end(), lower.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
          if (lower.rfind("content-length:", 0) == 0) want = header_end + 4 + std::strtoul(std::string(line.substr(15)).c_str(), nullptr, 10);
          position = line_end + 2;
        }
        if (want == std::string::npos) want = std::string::npos - 1;  // 길이 모름 — 닫힐 때까지
        else reusable = !has_header_value(headers, "Connection", "close") && out.compare(0, 8, "HTTP/1.0") != 0;
      }
    }
    if (want < std::string::npos - 1 && out.size() >= want) {
      out.resize(want);
      return true;
    }
    const ssize_t count = recv(fd, buffer, sizeof(buffer), 0);
    if (count > 0) {
      out.append(buffer, static_cast<std::size_t>(count));
      if (out.size() > 16U * 1024U * 1024U) {
        error = "the response is too large";
        return false;
      }
      continue;
    }
    if (count == 0) {
      reusable = false;
      if (want == std::string::npos - 1) return true;
      error = out.empty() ? "the connection was closed" : "the response was cut off";
      return false;
    }
    if (errno == EINTR) continue;
    error = errno == EAGAIN || errno == EWOULDBLOCK ? "the response timed out" : std::string("recv failed: ") + std::strerror(errno);
    return false;
  }
}

}  // namespace

std::string shown_url(const std::string& url) {
  const std::size_t scheme = url.find("://"), host = scheme == std::string::npos ? 0 : scheme + 3;
  std::string rest = url.substr(host, std::min(url.find_first_of("?#", host), url.size()) - host);
  return url.substr(0, host) + rest.substr(rest.rfind('@') + 1);
}

std::string without_query(std::string text, const std::string& url) {
  const std::size_t mark = url.find('?');
  const std::string query = mark == std::string::npos ? "" : url.substr(mark + 1, url.find('#', mark) - mark - 1);
  const std::string hidden = "…";
  if (query.empty()) return text;
  for (std::size_t at = text.find(query); at != std::string::npos; at = text.find(query, at + hidden.size())) text.replace(at, query.size(), hidden);
  return text;
}

Response post_json(const std::string& url, const std::string& body, double timeout_s) {
  return post(url, "application/json", body, timeout_s);
}

Response post(const std::string& url, const std::string& content_type, const std::string& body, double timeout_s) {
  Response response;
  const Endpoint endpoint = parse_endpoint(url);
  if (!endpoint.ok) {
    response.error = endpoint.error;
    return response;
  }
  // keep-alive: 스레드마다 서버별 연결 하나를 이어 쓴다 — 요청마다 새 연결이면 WiFi 왕복 (~120 ms) 에 TCP 연결·느린 시작이 붙어
  //   검출기 한 장이 ~0.5 s 였다 (2026-12-08 pak → pa200). 이어 쓰던 연결이 끊겼으면 (서버가 닫았다) 새 연결로 한 번 더
  thread_local std::map<std::string, int> pool;
  const std::string key = endpoint.host + ":" + std::to_string(endpoint.port);
  const std::string request =
      "POST " + endpoint.path + " HTTP/1.1\r\nHost: " + endpoint.host +
      "\r\nContent-Type: " + content_type + "\r\nContent-Length: " +
      std::to_string(body.size()) + "\r\nConnection: keep-alive\r\n\r\n" + body;
  std::string error;
  std::string raw;
  bool done = false;
  for (int attempt = 0; attempt < 2 && !done; ++attempt) {
    int fd = -1;
    bool reused = false;
    if (const auto it = pool.find(key); it != pool.end()) {
      fd = it->second, reused = true;
      pool.erase(it);
      set_timeouts(fd, timeout_s);
    } else {
      fd = connect_socket(endpoint, timeout_s, error);
      if (fd < 0) {
        response.error = std::move(error);
        return response;
      }
      const int on = 1;
      setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &on, sizeof(on));
    }
    raw.clear();
    error.clear();
    bool reusable = false;
    const bool sent = send_all(fd, request, error);
    const bool received = sent && receive_response(fd, raw, reusable, error);
    if (sent && received) {
      done = true;
      if (reusable) pool[key] = fd;
      else close(fd);
      break;
    }
    close(fd);
    if (!reused || !raw.empty()) break;  // 새 연결에서 실패 · 답이 오다 끊긴 것은 다시 보내지 않는다
  }
  if (!done) {
    response.error = std::move(error);
    return response;
  }
  const std::size_t header_end = raw.find("\r\n\r\n");
  if (header_end == std::string::npos) {
    response.error = "no HTTP header in the response";
    return response;
  }
  const std::size_t status_end = raw.find("\r\n");
  response.status = parse_status(raw.substr(0, status_end));
  const std::string headers = raw.substr(0, header_end);
  std::string payload = raw.substr(header_end + 4);
  if (has_header_value(headers, "Transfer-Encoding", "chunked")) {
    payload = decode_chunked(payload);
  }
  response.body = std::move(payload);
  if (response.status < 200 || response.status >= 300) {
    response.error = "HTTP " + std::to_string(response.status) + ": " +
                     without_query(response.body, url).substr(0, 200);
    return response;
  }
  response.ok = true;
  return response;
}

Response get(const std::string& url, double timeout_s) {
  Response response;
  const Endpoint endpoint = parse_endpoint(url);
  if (!endpoint.ok) {
    response.error = endpoint.error;
    return response;
  }
  const std::string request =
      "GET " + endpoint.path + " HTTP/1.1\r\nHost: " + endpoint.host +
      "\r\nConnection: close\r\n\r\n";
  std::string error;
  const int fd = connect_socket(endpoint, timeout_s, error);
  if (fd < 0) {
    response.error = std::move(error);
    return response;
  }
  std::string raw;
  const bool sent = send_all(fd, request, error);
  const bool received = sent && receive_all(fd, raw, error);
  close(fd);
  if (!sent || !received) {
    response.error = std::move(error);
    return response;
  }
  const std::size_t header_end = raw.find("\r\n\r\n");
  if (header_end == std::string::npos) {
    response.error = "no HTTP header in the response";
    return response;
  }
  const std::size_t status_end = raw.find("\r\n");
  response.status = parse_status(raw.substr(0, status_end));
  const std::string headers = raw.substr(0, header_end);
  std::string payload = raw.substr(header_end + 4);
  if (has_header_value(headers, "Transfer-Encoding", "chunked")) {
    payload = decode_chunked(payload);
  }
  response.body = std::move(payload);
  if (response.status < 200 || response.status >= 300) {
    response.error = "HTTP " + std::to_string(response.status) + ": " +
                     without_query(response.body, url).substr(0, 200);
    return response;
  }
  response.ok = true;
  return response;
}

}  // namespace srf_engine::http
