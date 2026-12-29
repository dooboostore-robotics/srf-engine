#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <functional>
#include <initializer_list>
#include <map>
#include <mutex>
#include <optional>
#include <regex>
#include <string>
#include <string_view>
#include <vector>

#include "noise.hpp"
#include "srf_engine/net/net_peer.hpp"
#include "srf_engine/net/rpc_reader.hpp"
#include "srf_engine/net/rpc_writer.hpp"
#include "srf_engine/util/hash.hpp"

namespace srf_engine::net {

// App 이름을 맞추는 글 "/regex/". '/' 로 시작하지 않으면 nullopt, 닫지 않았거나 비었거나 틀렸거나 역참조가 있으면 where 를 적은 std::invalid_argument
[[nodiscard]] std::optional<std::regex> parse_name_regex(const std::string& text, const std::string& where);
inline constexpr std::size_t kMaxMatchedName = 256;  // 이보다 긴 App 이름은 맞지 않는 것으로 본다 (이름은 상대가 보내는 글이다)
// 이름 전체에 맞나
[[nodiscard]] bool fits(const std::string& name, const std::regex& regex);
// 확인되지 않은 이름을 로그에 적을 때: 제어 글자를 지우고 줄인다
[[nodiscard]] std::string shown(const std::string& name);

// 이 App 에 붙을 수 있는 App 들 (PeerNetworkOptions::clients): 이름 → 공개키. 연결 (net_peer.cpp) 과 세션이 같은 것을 본다
class Door {
 public:
  explicit Door(const std::vector<PeerClient>& clients);  // 잘못 적은 목록은 std::invalid_argument
  // 위에서부터 이름이 처음 맞는 줄에 이 키가 있나 → 그 줄의 번호. 아니면 거절이다 — 다음 줄을 대 보지 않는다 (무리의 키로 위에 적힌 App 인 척하지 못하게)
  [[nodiscard]] std::optional<std::size_t> admits(const std::string& name, const Key& key) const;
  // 거절한 까닭 (이 App 의 로그에만: 상대에게는 모르는 이름과 다른 키가 같아 보인다)
  [[nodiscard]] std::string refusal(const std::string& name, const Key& key) const;

 private:
  struct Name {
    std::string text;
    std::optional<std::regex> regex{};
  };
  struct Line {
    std::vector<Name> names;
    std::vector<Key> keys;
  };
  [[nodiscard]] std::size_t line_of(const std::string& name) const;  // 없으면 lines_.size()
  std::vector<Line> lines_;
};

// 보안을 켠 App 의 id 아래 32 비트 (위는 켤 때마다 무작위): 공개키에서 나온다. 붙을 때 견주므로 남의 id 로 붙어 그 App 의 것을 받지 못한다
[[nodiscard]] std::uint32_t key_mark(const Key& open);

// 목록 (clients) 이 있는 App 과 끝에서 끝까지 확인하는 세션 (몇 번 중계를 거쳐도). 소켓은 모른다: 나르는 것은 net_peer.cpp, 여기는 열기 · 도장 · 맞춰 보기만.
//   여는 쪽 (I) 은 받는 쪽 (R) 의 공개키를 알고, R 의 Door 에 I 의 이름과 공개키가 있다. 서로 확인하고 키를 뽑는 것은 Noise_IK (noise.hpp), prologue = 쓰임 · 방식 · 두 App 의 id
//     Open   I → R  Noise 1, 안에 I 의 이름    Door 에 맞기 전에는 아무 상태도 두지 않는다
//     Accept R → I  Noise 2, 안에 R 의 이름    I 는 R 이 그 공개키의 주인임을 안다
//     첫 도장 I → R                           이것이 맞아야 R 이 새 세션을 쓴다 (엿들은 Open 을 다시 보내 산 세션을 밀어내지 못한다)
//   세션이 확인되는 순간 상대의 id 에 그 이름을 못박는다 (detail::remember_app): 메시지는 id 만 싣고 오고, 이름을 소문 (__apps) 으로만 알면 phone 이 자기를 pc 라고 소문낼 수 있다.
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
  Theirs,  // 내가 상대에게 연 세션: 상대가 준 답 · 내가 달라고 한 데이터
  Mine,    // 상대가 내 Door 로 연 세션: 목록에 있는 App 이다
};
enum class Refusal : std::uint8_t {
  Denied = 1,   // 목록에 없는 이름 · 다른 키 · 풀리지 않는 글 (이쪽이 아는 공개키가 그 App 의 것이 아니다): 어느 것인지 알려 주지 않는다
  Scheme = 2,
  Unknown = 3,  // 그 세션을 모른다
};

class Sessions {
 public:
  using Bytes = std::vector<std::uint8_t>;
  // self · name · keys: 내 App id · 이름 · 열쇠, door: 내게 붙을 수 있는 App 들 (이 객체보다 오래 산다), clock: 단조 시각 (초)
  Sessions(std::uint64_t self, std::string name, const KeyPair& keys, const Door& door, std::function<double()> clock);

  // 공개키가 remote 인 app 에게 세션을 여는 요청. 답 (Accept) 이 오면 receive 가 opened 를 알린다. 산 세션은 새것이 설 때까지 그대로 쓴다
  //   expected: 그 공개키를 고르게 한 상대의 이름 — 답한 App 이 다른 이름을 대면 세션을 세우지 않는다 ("" = 보지 않는다)
  [[nodiscard]] Bytes open(std::uint64_t app, const Key& remote, const std::string& expected = {});

  struct Received {
    std::optional<Bytes> reply{};         // 보낸 App 에게 돌려줄 것
    bool opened = false;                  // 세션이 열렸다 — 구독 목록을 보낸다 (그것이 첫 도장이다)
    std::optional<std::string> list{};    // 도장이 맞는 구독 목록
    Trust trust = Trust::None;            // 그 목록의
    std::optional<Refusal> refused{};     // 상대가 거절했다
    std::string denied{};                 // 이쪽이 거절한 까닭 (로그에만)
  };
  [[nodiscard]] Received receive(std::uint64_t from, const Bytes& body);
  // 이 App 과의 세션마다 하나씩, 도장 찍은 구독 목록
  [[nodiscard]] std::vector<Bytes> lists(std::uint64_t app, const std::string& text);

  // app 에게 보낼 도장. 내가 연 세션이 먼저다 (그래야 상대가 "내 목록의 App" 으로 본다). 세션이 없으면 nullopt
  [[nodiscard]] std::optional<Seal> seal(std::uint64_t app, const std::string& channel, const hash::Sha256& digest);
  [[nodiscard]] Trust check(std::uint64_t app, const std::string& channel, const hash::Sha256& digest, const Seal& seal);
  // 요청에 대한 답: 요청의 도장에 묶는다 (다른 요청 · 다른 서비스의 답으로 바꿔치기하지 못하게)
  [[nodiscard]] std::optional<Seal> answer(std::uint64_t app, const Seal& request, const hash::Sha256& digest);
  [[nodiscard]] bool check_answer(std::uint64_t app, const Seal& request, const hash::Sha256& digest, const Seal& seal);

  [[nodiscard]] bool has(std::uint64_t app);     // 어느 쪽이 열었든
  [[nodiscard]] bool opened(std::uint64_t app);  // 내가 연 것
  [[nodiscard]] bool vouched(std::uint64_t app);  // 상대가 내 Door 로 연 것이 있다
  [[nodiscard]] std::vector<std::uint64_t> apps();
  // 조용해진 세션 · 열다 만 것을 지운다
  void expire();

  static constexpr double kLate = 1.0;              // 건너뛴 번호를 기다리는 시간 (초)
  static constexpr double kOpening = 5.0;           // 열다 만 세션을 두는 시간
  static constexpr double kIdle = 10.0;             // 구독 목록이 2 초마다 오간다: 이만큼 조용하면 없어진 App 이다
  static constexpr std::size_t kMaxOpening = 64;    // 열다 만 세션: Door 의 줄마다 (한 App 이 다 채워 다른 App 을 막지 못하게), 그중 id 하나에 kMaxPerApp
  static constexpr std::size_t kMaxPerApp = 4;
  static constexpr std::size_t kMaxChannels = 4096;  // 세션 하나가 쓰는 길

 private:
  struct Lane {
    std::uint64_t last = 0;
    std::map<std::uint64_t, double> missing{};  // 건너뛴 번호 → 건너뛴 때
  };
  struct Session {
    std::uint32_t id = 0;
    std::string peer{};      // 상대의 이름 (키로 확인된 것)
    std::size_t line = 0;    // 상대가 연 것: Door 의 몇째 줄
    bool mine = false;       // 상대가 내 Door 로 열었다
    bool confirmed = false;  // 상대의 도장을 하나라도 확인했다 (여는 쪽은 Accept 로)
    double heard = 0.0;
    std::string out{}, in{};  // 보내는 · 받는 방향의 키
    std::map<std::string, std::uint64_t> sent{};
    std::map<std::string, Lane> received{};
  };
  struct Opening {
    Key remote{};
    std::optional<Handshake> noise{};
    Bytes request{};  // Open 의 본문
    std::string expected{};
    double at = 0.0;
  };
  Session* find(std::uint64_t app, std::uint32_t id);
  Session* outgoing(std::uint64_t app);
  Seal stamp(Session& session, const std::string& channel, const hash::Sha256& digest);
  Trust verify(std::uint64_t app, const std::string& channel, const hash::Sha256& digest, const Seal& seal);
  Session derive(const Handshake& noise, bool mine, std::string peer) const;
  // 산 세션 하나와 이름이 다른가: id 하나는 이름 하나다
  [[nodiscard]] static bool clashes(const std::deque<Session>& list, const std::string& peer);

  const std::uint64_t self_;
  const std::string name_;
  const KeyPair keys_;
  const Door& door_;
  const std::function<double()> clock_;
  std::mutex mutex_;
  std::map<std::uint64_t, std::deque<Session>> sessions_;  // App → 새것부터
  std::map<std::uint64_t, Opening> opening_;               // 내가 연 것 중 답을 기다리는 것
};

}  // namespace srf_engine::net
