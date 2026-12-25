#include "srf_engine/net/keys.hpp"

#include <fcntl.h>
#include <sodium.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <fstream>
#include <sstream>
#include <stdexcept>

#include "noise.hpp"
#include "srf_engine/util/args.hpp"

namespace srf_engine::net {

namespace {

constexpr std::string_view kPublic = "srf-key:", kSecret = "srf-secret-key:";

std::string text_of(std::string_view head, const Key& key) {
  std::string body(sodium_base64_ENCODED_LEN(std::tuple_size_v<Key>, sodium_base64_VARIANT_ORIGINAL), '\0');
  sodium_bin2base64(body.data(), body.size(), key.data(), key.size(), sodium_base64_VARIANT_ORIGINAL);
  body.pop_back();  // 끝의 0
  return std::string(head) + body;
}

bool parse(std::string_view head, std::string_view text, Key& out) {
  if (text.substr(0, head.size()) != head) return false;
  text.remove_prefix(head.size());
  std::size_t size = 0;
  const char* end = nullptr;
  return sodium_base642bin(out.data(), out.size(), text.data(), text.size(), nullptr, &size, &end, sodium_base64_VARIANT_ORIGINAL) == 0 && size == out.size() && end == text.data() + text.size();
}

}  // namespace

Key parse_public_key(std::string_view text, const std::string& where) {
  Key out{};
  if (text.substr(0, kSecret.size()) == kSecret) throw std::invalid_argument(where + " 에 비밀키를 적었다 — 공개키 (srf-key: 로 시작) 를 적는다. 적힌 비밀키는 샌 것으로 보고 새로 만든다 (srf key new)");
  if (!parse(kPublic, text, out)) throw std::invalid_argument(where + " 의 공개키가 잘못됐다 — \"srf-key:…\" (그 App 의 기계에서 srf key show FILE)");
  return out;
}

Key parse_secret_key(std::string_view text, const std::string& where) {
  Key out{};
  if (!parse(kSecret, text, out)) throw std::invalid_argument(where + " 이 비밀키가 아니다 — srf key new FILE 로 만든다");
  return out;
}

std::string public_key_text(const Key& key) { return text_of(kPublic, key); }
std::string new_secret_key() { return text_of(kSecret, random_key()); }
std::string public_key_of(const std::string& secret_key) { return public_key_text(key_pair(parse_secret_key(secret_key, "비밀키")).open); }

std::string create_key_file(const std::string& path) {
  const std::string secret = new_secret_key(), line = secret + "\n";
  const int fd = ::open(path.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, S_IRUSR | S_IWUSR);
  if (fd < 0) throw std::runtime_error("비밀키 파일을 만들지 못했다" + std::string(errno == EEXIST ? " (이미 있다 — 덮지 않는다)" : std::string(" (") + std::strerror(errno) + ")") + ": " + path);
  const bool written = ::write(fd, line.data(), line.size()) == static_cast<ssize_t>(line.size());
  if (::close(fd) != 0 || !written) {
    ::unlink(path.c_str());
    throw std::runtime_error("비밀키 파일을 다 쓰지 못했다: " + path);
  }
  return public_key_of(secret);
}

std::string read_key_file(const std::string& path) {
  struct stat info {};
  std::ifstream file(path);
  std::stringstream content;
  if (!file || ::stat(path.c_str(), &info) != 0 || !(content << file.rdbuf())) throw std::runtime_error("비밀키 파일을 읽지 못했다 (없거나 비었거나 권한이 없다): " + path);
  if ((info.st_mode & (S_IRWXG | S_IRWXO)) != 0) throw std::runtime_error("비밀키 파일을 다른 사용자도 볼 수 있다 — chmod 600 으로 막는다: " + path);
  std::string text = content.str();
  while (!text.empty() && std::isspace(static_cast<unsigned char>(text.back()))) text.pop_back();
  Key key{};
  if (!parse(kSecret, text, key)) throw std::runtime_error("비밀키 파일이 아니다 — srf key new FILE 로 만든다: " + path);
  return text;
}

std::string key_argument(const Args& args) {
  for (const char* gone : {"--token", "--token-file", "--peer-token-file", "--app-token-file"})
    if (args.flag(gone) || args.value(gone)) throw std::invalid_argument(std::string(gone) + " 은 없앴다 — App 마다 열쇠 한 쌍을 쓴다: srf key new FILE 로 만들고 --key-file FILE, 공개키는 상대의 network.clients 에");
  const auto path = args.value("--key-file");
  return path ? read_key_file(*path) : std::string();
}

std::optional<bool> security_argument(const Args& args) {
  const auto text = args.value("--security");
  if (!text && !args.flag("--security")) return std::nullopt;
  if (text == "on") return true;
  if (text == "off") return false;
  throw std::invalid_argument("--security 는 on 이나 off 다");
}

}  // namespace srf_engine::net
