#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

namespace srf_engine {
class Args;
}

namespace srf_engine::net {

// App 의 열쇠 한 쌍 (X25519). 비밀키는 그 기계의 파일 하나 (0600) 에만 있고, 상대에는 공개키를 등록한다 (srf key new · srf key show).
//   글로 적은 꼴: 공개키 "<base64>" 44 글자 (비밀이 아니다 — yaml 에 그대로), 비밀키 파일의 한 줄 "secret_key:<base64>"
using Key = std::array<std::uint8_t, 32>;

// 글 → 키. where: 어디에 적힌 것인가 (오류에). 틀리면 std::invalid_argument — 비밀키를 공개키 자리에 적은 것도 (값은 오류에 싣지 않는다)
[[nodiscard]] Key parse_public_key(std::string_view text, const std::string& where);
[[nodiscard]] Key parse_secret_key(std::string_view text, const std::string& where);
[[nodiscard]] std::string public_key_text(const Key& key);

[[nodiscard]] std::string new_secret_key();                                 // 새 비밀키의 글
[[nodiscard]] std::string public_key_of(const std::string& secret_key);  // 비밀키의 글 → 공개키의 글

// 새 비밀키 파일 (0600) 을 만들고 공개키의 글을 돌려준다. 있는 파일은 덮지 않는다 (std::runtime_error)
std::string create_secret_key_file(const std::string& path);
// 비밀키 파일 → 비밀키의 글. 못 읽거나, 비밀키 한 줄이 아니거나, 다른 사용자가 읽을 수 있으면 (chmod 600) std::runtime_error. 오류에는 경로만 나온다 (경로 자리에 비밀키의 글을 적었으면 그것도 안 나온다)
[[nodiscard]] std::string read_secret_key_file(const std::string& path);
// 명령줄의 --secret-key-file FILE → 비밀키의 글. 안 줬으면 "". 없앤 토큰 옵션 (--token · --token-file · --peer-token-file) 은 std::invalid_argument: 모르는 옵션으로 넘겨 확인 없이 붙거나 문이 열리지 않게
[[nodiscard]] std::string secret_key_argument(const Args& args);
// 명령줄의 --security on|off → PeerNetworkOptions::security. 안 줬으면 nullopt, 다른 글은 std::invalid_argument
[[nodiscard]] std::optional<bool> security_argument(const Args& args);

}  // namespace srf_engine::net
