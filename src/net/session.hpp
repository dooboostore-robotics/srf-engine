#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <functional>
#include <initializer_list>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "srf_engine/net/rpc_codec.hpp"
#include "srf_engine/util/hash.hpp"

namespace srf_engine::net {

// 토큰 있는 App 과 끝에서 끝까지 확인하는 세션 (몇 번 중계를 거쳐도). 소켓은 모른다: 나르는 것은 net_peer.cpp, 여기는 열기 · 도장 · 맞춰 보기만.
//   토큰은 받는 App 의 문이다. 여는 쪽 (I) 이 받는 쪽 (R) 의 토큰을 안다. 토큰 · 키는 보내지 않는다.
//     Open   I → R  nonce_i, MAC              R 은 이것이 맞기 전에는 아무 상태도 두지 않는다
//     Accept R → I  nonce_r, MAC              I 도 R 이 그 토큰을 안다는 것을 확인한다
//     첫 도장 I → R                           이것이 맞아야 R 이 새 세션을 쓴다 (엿들은 Open 을 다시 보내 산 세션을 밀어내지 못한다)
//   사전 공유 키로 서로 확인하고 키를 뽑는 TLS 1.3 (psk_ke) 의 꼴이다. psk = HMAC(토큰, "srf app") — 연결 인증 (net_peer.cpp 의 "srf link") 과 섞이지 않는다.
//   도장 = HMAC-SHA256(방향마다 다른 세션 키, 길 · 번호 · 본문 해시) 의 앞 16 바이트. 받는 App 마다 키가 달라 다른 App 의 도장을 옮겨 붙일 수 없다 (DDS Security 의 받는 쪽마다 다른 MAC).
//   길 (channel) = 토픽 · 서비스마다 하나. 번호는 길마다 1 씩 늘고 되돌아가지 않는다. 건너뛴 번호는 kLate 초 안에만 받는다 (스레드가 엇갈린 것)
struct Seal {
  std::uint32_t session = 0;
  std::uint64_t number = 0;  // 0 = 도장 없음
  std::array<std::uint8_t, 16> tag{};
  [[nodiscard]] bool present() const { return number != 0; }
};
inline constexpr std::size_t kSealSize = 28;
void write_seal(RpcWriter& writer, const Seal& seal);
[[nodiscard]] Seal read_seal(RpcReader& reader);

// 도장이 덮는 것들의 해시. 조각마다 따로 해시해 이어 붙이므로 경계를 옮겨 같은 값을 만들 수 없다
[[nodiscard]] hash::Sha256 digest_of(std::initializer_list<std::string_view> parts);

enum class Trust {
  None,    // 도장이 없거나 틀렸거나 이미 온 것
  Theirs,  // 상대의 토큰으로 연 세션: 상대가 준 답 · 내가 달라고 한 데이터
  Mine,    // 내 토큰으로 연 세션: 상대가 내 토큰을 안다
};
enum class Refusal : std::uint8_t { WrongToken = 1, NoToken = 2, Scheme = 3, Unknown = 4 };

class Sessions {
 public:
  using Bytes = std::vector<std::uint8_t>;
  // self: 내 App id, token: 내 토큰 (없으면 ""), clock: 단조 시각 (초)
  Sessions(std::uint64_t self, std::string token, std::function<double()> clock);

  // app 의 토큰으로 세션을 여는 요청. 답 (Accept) 이 오면 receive 가 opened 를 알린다. 산 세션은 새것이 설 때까지 그대로 쓴다
  [[nodiscard]] Bytes open(std::uint64_t app, const std::string& token);

  struct Received {
    std::optional<Bytes> reply{};         // 보낸 App 에게 돌려줄 것
    bool opened = false;                  // 세션이 열렸다 — 구독 목록을 보낸다 (그것이 첫 도장이다)
    std::optional<std::string> list{};    // 도장이 맞는 구독 목록
    Trust trust = Trust::None;            // 그 목록의
    std::optional<Refusal> refused{};     // 상대가 거절했다
  };
  [[nodiscard]] Received receive(std::uint64_t from, const Bytes& body);
  // 이 App 과의 세션마다 하나씩, 도장 찍은 구독 목록
  [[nodiscard]] std::vector<Bytes> lists(std::uint64_t app, const std::string& text);

  // app 에게 보낼 도장. 상대 토큰으로 연 세션이 먼저다 (그래야 상대가 "내 토큰을 아는 App" 으로 본다). 세션이 없으면 nullopt
  [[nodiscard]] std::optional<Seal> seal(std::uint64_t app, const std::string& channel, const hash::Sha256& digest);
  [[nodiscard]] Trust check(std::uint64_t app, const std::string& channel, const hash::Sha256& digest, const Seal& seal);
  // 요청에 대한 답: 요청의 도장에 묶는다 (다른 요청 · 다른 서비스의 답으로 바꿔치기하지 못하게)
  [[nodiscard]] std::optional<Seal> answer(std::uint64_t app, const Seal& request, const hash::Sha256& digest);
  [[nodiscard]] bool check_answer(std::uint64_t app, const Seal& request, const hash::Sha256& digest, const Seal& seal);

  [[nodiscard]] bool has(std::uint64_t app);     // 어느 쪽이 열었든
  [[nodiscard]] bool opened(std::uint64_t app);  // 내가 상대의 토큰으로 연 것
  [[nodiscard]] bool vouched(std::uint64_t app);  // 상대가 내 토큰으로 연 것이 있다
  [[nodiscard]] std::vector<std::uint64_t> apps();
  // 조용해진 세션 · 열다 만 것을 지운다
  void expire();

  static constexpr double kLate = 1.0;              // 건너뛴 번호를 기다리는 시간 (초)
  static constexpr double kOpening = 5.0;           // 열다 만 세션을 두는 시간
  static constexpr double kIdle = 10.0;             // 구독 목록이 2 초마다 오간다: 이만큼 조용하면 없어진 App 이다
  static constexpr std::size_t kMaxOpening = 64;    // 열다 만 세션 (모두), App 하나에 kMaxPerApp
  static constexpr std::size_t kMaxPerApp = 4;
  static constexpr std::size_t kMaxChannels = 4096;  // 세션 하나가 쓰는 길

 private:
  struct Lane {
    std::uint64_t last = 0;
    std::map<std::uint64_t, double> missing{};  // 건너뛴 번호 → 건너뛴 때
  };
  struct Session {
    std::uint32_t id = 0;
    bool mine = false;       // 상대가 내 토큰으로 열었다
    bool confirmed = false;  // 상대의 도장을 하나라도 확인했다 (여는 쪽은 Accept 로)
    double heard = 0.0;
    std::string out{}, in{};  // 보내는 · 받는 방향의 키
    std::map<std::string, std::uint64_t> sent{};
    std::map<std::string, Lane> received{};
  };
  struct Opening {
    std::string nonce, psk;
    double at = 0.0;
  };
  Session* find(std::uint64_t app, std::uint32_t id);
  Session* outgoing(std::uint64_t app);
  Seal stamp(Session& session, const std::string& channel, const hash::Sha256& digest);
  Trust verify(std::uint64_t app, const std::string& channel, const hash::Sha256& digest, const Seal& seal);
  Session derive(const std::string& psk, bool mine, const std::string& transcript) const;
  std::string transcript(std::uint64_t opener, std::uint64_t accepter, const std::string& nonces) const;

  const std::uint64_t self_;
  const std::string psk_;  // 내 토큰에서 갈라 낸 것 (토큰이 없으면 "")
  const std::function<double()> clock_;
  std::mutex mutex_;
  std::map<std::uint64_t, std::deque<Session>> sessions_;  // App → 새것부터
  std::map<std::uint64_t, Opening> opening_;               // 내가 연 것 중 답을 기다리는 것
};

}  // namespace srf_engine::net
