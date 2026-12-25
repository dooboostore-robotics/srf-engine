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
#include "srf_engine/util/i18n.hpp"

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
  if (text.substr(0, kSecret.size()) == kSecret) throw i18n::ErrorOf<std::invalid_argument>("%s: this is a secret key. Put the public key here (it starts with srf-key:), and make a new secret key (srf key new): this one counts as leaked", where.c_str());
  if (!parse(kPublic, text, out)) throw i18n::ErrorOf<std::invalid_argument>("%s: not a public key. It looks like \"srf-key:…\" (srf key show FILE on the machine of that App)", where.c_str());
  return out;
}

Key parse_secret_key(std::string_view text, const std::string& where) {
  Key out{};
  if (!parse(kSecret, text, out)) throw i18n::ErrorOf<std::invalid_argument>("%s: not a secret key. Make one with srf key new FILE", where.c_str());
  return out;
}

std::string public_key_text(const Key& key) { return text_of(kPublic, key); }
std::string new_secret_key() { return text_of(kSecret, random_key()); }
std::string public_key_of(const std::string& secret_key) { return public_key_text(key_pair(parse_secret_key(secret_key, "secret key")).open); }

std::string create_key_file(const std::string& path) {
  const std::string secret = new_secret_key(), line = secret + "\n";
  const int fd = ::open(path.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, S_IRUSR | S_IWUSR);
  if (fd < 0 && errno == EEXIST) throw i18n::Error("the secret key file already exists and is not overwritten: %s", path.c_str());
  if (fd < 0) throw i18n::Error("cannot make the secret key file: %s (%s)", path.c_str(), std::strerror(errno));
  const bool written = ::write(fd, line.data(), line.size()) == static_cast<ssize_t>(line.size());
  if (::close(fd) != 0 || !written) {
    ::unlink(path.c_str());
    throw i18n::Error("cannot write the whole secret key file: %s", path.c_str());
  }
  return public_key_of(secret);
}

std::string read_key_file(const std::string& path) {
  struct stat info {};
  std::ifstream file(path);
  std::stringstream content;
  if (!file || ::stat(path.c_str(), &info) != 0 || !(content << file.rdbuf())) throw i18n::Error("cannot read the secret key file (missing, empty or no permission): %s", path.c_str());
  if ((info.st_mode & (S_IRWXG | S_IRWXO)) != 0) throw i18n::Error("other users can read the secret key file, close it with chmod 600: %s", path.c_str());
  std::string text = content.str();
  while (!text.empty() && std::isspace(static_cast<unsigned char>(text.back()))) text.pop_back();
  Key key{};
  if (!parse(kSecret, text, key)) throw i18n::Error("not a secret key file, make one with srf key new FILE: %s", path.c_str());
  return text;
}

std::string key_argument(const Args& args) {
  for (const char* gone : {"--token", "--token-file", "--peer-token-file", "--app-token-file"})
    if (args.flag(gone) || args.value(gone)) throw i18n::ErrorOf<std::invalid_argument>("%s is gone: every App has its own pair of keys. Make one with srf key new FILE, give it with --key-file FILE, and put the public key in network.clients of the other App", gone);
  const auto path = args.value("--key-file");
  return path ? read_key_file(*path) : std::string();
}

std::optional<bool> security_argument(const Args& args) {
  const auto text = args.value("--security");
  if (!text && !args.flag("--security")) return std::nullopt;
  if (text == "on") return true;
  if (text == "off") return false;
  throw i18n::ErrorOf<std::invalid_argument>("--security takes on or off");
}

}  // namespace srf_engine::net
