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
#include "srf_engine/util/i18n/error.hpp"
#include "srf_engine/util/strings.hpp"

namespace srf_engine::net {

namespace {

constexpr std::string_view kSecret = "secret_key:";
constexpr std::size_t kPublicSize = 44;  // 32 바이트의 base64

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
  if (text.find(kSecret) != std::string_view::npos) throw i18n::ErrorOf<std::invalid_argument>("srf-engine.keys.this_is_a_secret_key", where.c_str());
  if (text.size() != kPublicSize) throw i18n::ErrorOf<std::invalid_argument>("srf-engine.keys.not_a_public_key_length", where.c_str(), text.size());
  if (!parse("", text, out)) throw i18n::ErrorOf<std::invalid_argument>("srf-engine.keys.not_a_public_key_character", where.c_str());
  return out;
}

Key parse_secret_key(std::string_view text, const std::string& where) {
  Key out{};
  if (!parse(kSecret, text, out)) throw i18n::ErrorOf<std::invalid_argument>("srf-engine.keys.not_a_secret_key_make", where.c_str());
  return out;
}

std::string public_key_text(const Key& key) { return text_of("", key); }
std::string new_secret_key() { return text_of(kSecret, random_key()); }
std::string public_key_of(const std::string& secret_key) { return public_key_text(key_pair(parse_secret_key(secret_key, "secret key")).open); }

std::string create_secret_key_file(const std::string& path) {
  const std::string secret = new_secret_key(), line = secret + "\n";
  const int fd = ::open(path.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, S_IRUSR | S_IWUSR);
  if (fd < 0 && errno == EEXIST) throw i18n::Error("srf-engine.keys.the_secret_key_file_already", path.c_str());
  if (fd < 0) throw i18n::Error("srf-engine.keys.cannot_make_the_secret_key", path.c_str(), std::strerror(errno));
  const bool written = ::write(fd, line.data(), line.size()) == static_cast<ssize_t>(line.size());
  if (::close(fd) != 0 || !written) {
    ::unlink(path.c_str());
    throw i18n::Error("srf-engine.keys.cannot_write_the_whole_secret", path.c_str());
  }
  return public_key_of(secret);
}

std::string read_secret_key_file(const std::string& path) {
  if (path.find(kSecret) != std::string::npos) throw i18n::Error("srf-engine.keys.takes_the_path");
  struct stat info {};
  std::ifstream file(path);
  std::stringstream content;
  if (!file || ::stat(path.c_str(), &info) != 0 || !(content << file.rdbuf())) throw i18n::Error("srf-engine.keys.cannot_read_the_secret_key", strings::hide_keys_in_path(path).c_str());
  if ((info.st_mode & (S_IRWXG | S_IRWXO)) != 0) throw i18n::Error("srf-engine.keys.other_users_can_read_the", strings::hide_keys_in_path(path).c_str());
  std::string text = content.str();
  while (!text.empty() && std::isspace(static_cast<unsigned char>(text.back()))) text.pop_back();
  Key key{};
  if (!parse(kSecret, text, key)) throw i18n::Error("srf-engine.keys.not_a_secret_key_file", strings::hide_keys_in_path(path).c_str());
  return text;
}

std::string secret_key_argument(const Args& args) {
  for (const char* gone : {"--token", "--token-file", "--peer-token-file", "--app-token-file"})
    if (args.flag(gone) || args.value(gone)) throw i18n::ErrorOf<std::invalid_argument>("srf-engine.keys.is_gone_every_app_has", gone);
  const auto path = args.value("--secret-key-file");
  return path ? read_secret_key_file(*path) : std::string();
}

std::optional<bool> security_argument(const Args& args) {
  const auto text = args.value("--security");
  if (!text && !args.flag("--security")) return std::nullopt;
  if (text == "on") return true;
  if (text == "off") return false;
  throw i18n::ErrorOf<std::invalid_argument>("srf-engine.keys.security_takes_on_or_off");
}

}  // namespace srf_engine::net
