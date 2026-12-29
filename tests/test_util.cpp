#include <cmath>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <functional>
#include <thread>
#include <sstream>
#include <filesystem>
#include <fstream>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "srf_engine/app_config.hpp"
#include "srf_engine/config_file.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_engine/util/base64.hpp"
#include "srf_engine/util/hash.hpp"
#include "srf_engine/util/http.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_engine/util/strings.hpp"
#include "srf_engine/util/yaml.hpp"
#include "srf_engine/math.hpp"
#include "test_framework.hpp"
#include "test_keys.hpp"
#include "srf_engine/net/keys.hpp"
#include <functional>

SRF_TEST(util_base64_round_trip) {
  CHECK_EQ(std::string("TWFu"), srf_engine::base64::encode(std::vector<std::uint8_t>{'M', 'a', 'n'}));
  CHECK_EQ(std::string("TWE="), srf_engine::base64::encode(std::vector<std::uint8_t>{'M', 'a'}));
  for (std::size_t n = 0; n < 40; ++n) {
    std::vector<std::uint8_t> data(n);
    for (std::size_t i = 0; i < n; ++i) data[i] = static_cast<std::uint8_t>(i * 37 + 11);
    const auto back = srf_engine::base64::decode(srf_engine::base64::encode(data));
    CHECK((back.has_value() && *back == data));
  }
  CHECK((!srf_engine::base64::decode("ab$c").has_value()));
}

SRF_TEST(util_hash_known_vectors) {
  // FIPS 180-4 "abc", RFC 4231 시험 2
  CHECK_EQ(std::string("cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0"), srf_engine::hash::hex(srf_engine::hash::sha256(std::string(1000000, 'a'))));  // FIPS 180-4 의 긴 예
  CHECK_EQ(std::string("a9993e364706816aba3e25717850c26c9cd0d89d"), srf_engine::hash::hex(srf_engine::hash::sha1("abc")));
  CHECK_EQ(std::string("ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"),
           srf_engine::hash::hex(srf_engine::hash::sha256("abc")));
  CHECK_EQ(std::string("e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"),
           srf_engine::hash::hex(srf_engine::hash::sha256("")));
  CHECK_EQ(std::string("5bdcc146bf60754e6a042426089575c75a003f089d2739839dec58b964ec3843"),
           srf_engine::hash::hex(srf_engine::hash::hmac_sha256("Jefe", "what do ya want for nothing?")));
  // 블록보다 긴 키 (RFC 4231 시험 6)
  CHECK_EQ(std::string("60e431591ee0b67f0d8a26aacbf5b77f8e0bc6213728c5140546040f0ee37f54"),
           srf_engine::hash::hex(srf_engine::hash::hmac_sha256(std::string(131, '\xaa'),
                                                 "Test Using Larger Than Block-Size Key - Hash Key First")));
  CHECK(srf_engine::hash::equal("abc", "abc"));
  CHECK(!srf_engine::hash::equal("abc", "abd"));
  CHECK(!srf_engine::hash::equal("abc", "ab"));
  const std::string a = srf_engine::hash::random_hex(16), b = srf_engine::hash::random_hex(16);
  CHECK_EQ(std::size_t{32}, a.size());
  CHECK(a != b);
}

SRF_TEST(util_strings) {
  CHECK_EQ(std::string("a b"), srf_engine::strings::trim("  a b \n"));
  CHECK_EQ(std::string("stop 정지"), srf_engine::strings::lower("STOP 정지"));
  CHECK_EQ(std::size_t{3}, srf_engine::strings::split("a,,b", ',').size());
  CHECK_EQ(std::string("x"), srf_engine::strings::unquote("'x'"));
  CHECK_EQ(std::string("1.250"), srf_engine::strings::fixed(1.25));
  CHECK_EQ(std::string("-0.5"), srf_engine::strings::fixed(-0.5, 1));
  CHECK((srf_engine::strings::to_int(" 42 ") == 42LL && !srf_engine::strings::to_int("4x").has_value()));
}

SRF_TEST(util_args) {
  const char* argv[] = {"prog", "--port", "9100", "--scale=0.5", "--headless", "--name", "robot", "--extra"};
  srf_engine::Args args(8, argv);
  CHECK_EQ(9100, args.get("--port", 9000));
  CHECK_NEAR(0.5, args.get("--scale", 1.0), 1e-12);
  CHECK(args.flag("--headless"));
  CHECK(!args.flag("--slam"));
  CHECK_EQ(std::string("robot"), args.get("--name", "x"));
  CHECK_EQ(std::string("fallback"), args.get("--missing", "fallback"));
  CHECK((args.unknown() == std::vector<std::string>{"--extra"}));
  const srf_engine::Args many(std::vector<std::string>{"--app", "pak", "word", "--app=/a{1,3}/", "--app"});
  CHECK((many.values("--app") == std::vector<std::string>{"pak", "/a{1,3}/"} && many.values("--none").empty() && many.unknown() == std::vector<std::string>{"--app"}));
  const srf_engine::Args sub(std::vector<std::string>{"/scan", "-o", "out", "--loop", "/odom"}, {"--loop"});
  CHECK((sub.positional() == std::vector<std::string>{"/scan", "/odom"}));
  CHECK(sub.flag("--loop"));
  CHECK_EQ(std::string("out"), sub.get("-o", ""));
  const char* sim[] = {"prog", "--headless", "--duration", "5", "--offset", "-1.5", "file"};
  const srf_engine::Args mixed(7, sim);
  CHECK((mixed.positional() == std::vector<std::string>{"file"}));
  CHECK_NEAR(-1.5, mixed.get("--offset", 0.0), 1e-12);
  const srf_engine::Args list(std::vector<std::string>{"--size", "640,480", "--camera", "424x240"});
  CHECK((list.numbers("--size") == std::vector<double>{640, 480}));
  CHECK((list.numbers("--camera", 'x') == std::vector<double>{424, 240}));
  CHECK((!list.numbers("--robot").has_value()));
  const char* bad[] = {"prog", "--port", "abc"};
  srf_engine::Args wrong(3, bad);
  bool threw = false;
  try {
    (void)wrong.get("--port", 1);
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  CHECK(threw);
}

SRF_TEST(util_yaml_map_and_markers_format) {
  // map.yaml (평평한 맵 + 흐름 목록)
  const auto map = srf_engine::yaml::parse("image: map.pgm  # 그림\nresolution: 0.05\norigin: [-10.5, -3, 0]\nnegate: 0\nmode: trinary\n");
  CHECK_EQ(std::string("map.pgm"), map["image"].as_string());
  CHECK_NEAR(0.05, map["resolution"].as_double(), 1e-12);
  CHECK_NEAR(-10.5, map["origin"].as_array()[0].as_double(), 1e-12);
  CHECK_EQ(std::string("trinary"), map["mode"].as_string());
  // markers.yaml 형식 (목록 안 맵, 흐름 맵, 중첩 흐름 목록)
  const auto markers = srf_engine::yaml::parse(R"(# 주석
markers:
  - name: bin_can
    kind: drop
    position: [7.6, 2.9, 0.1]
    properties: {category: can, capacity: 5, note: "a, b # c"}
  - name: robot_home
    kind: home
zones:
- name: aisle
  polygon: [[0, 0], [1, 0], [1, 1]]
  empty:
  flag: true
)");
  const auto& list = markers["markers"].as_array();
  CHECK_EQ(std::size_t{2}, list.size());
  CHECK_EQ(std::string("bin_can"), list[0]["name"].as_string());
  CHECK_NEAR(2.9, list[0]["position"].as_array()[1].as_double(), 1e-12);
  CHECK_EQ(std::string("can"), list[0]["properties"]["category"].as_string());
  CHECK_NEAR(5.0, list[0]["properties"]["capacity"].as_double(), 1e-12);
  CHECK_EQ(std::string("a, b # c"), list[0]["properties"]["note"].as_string());
  CHECK_EQ(std::string("home"), list[1]["kind"].as_string());
  const auto& zone = markers["zones"].as_array()[0];
  CHECK_EQ(std::size_t{3}, zone["polygon"].as_array().size());
  CHECK_NEAR(1.0, zone["polygon"].as_array()[2].as_array()[1].as_double(), 1e-12);
  CHECK(zone["empty"].is_null());
  CHECK(zone["flag"].as_bool());
}

SRF_TEST(util_json_non_finite_is_null) {
  srf_engine::Json j = srf_engine::Json::object();
  j["a"] = std::numeric_limits<double>::quiet_NaN();
  CHECK_EQ(std::string(R"({"a":null})"), j.dump());
}

SRF_TEST(util_json_keeps_key_order) {
  // LLM 구조화 출력은 스키마 키 순서대로 생성한다 → 넣은 순서·읽은 순서를 지켜야 한다
  srf_engine::Json j = srf_engine::Json::object();
  j["intent"] = "drive";
  j["direction"] = "forward";
  j["intent"] = "turn";  // 이미 있는 키는 자리 그대로
  j["meters"] = 1;
  CHECK_EQ(std::string(R"({"intent":"turn","direction":"forward","meters":1})"), j.dump());
  CHECK_EQ(std::string(R"({"z":1,"a":2})"), srf_engine::Json::parse(R"({"z":1,"a":2})").value().dump());
  CHECK(j.contains("direction") && !j.contains("x"));
}

SRF_TEST(util_yaml_dump_round_trip) {
  // 스케줄 파일처럼: 객체 목록, crontab 별표, 한글, 따옴표·콜론·줄바꿈, 숫자·불, 빈 것, 값 목록
  const auto source = srf_engine::Json::parse(R"({"jobs":[{"name":"daily_sort","cron":"0 9 * * *","goal":"전부 분리수거해: \"캔\"\n다음","enabled":true,"timeout":3600,"ratio":0.25},{"name":"b","cron":"@daily","tags":["a","b c"],"extra":{},"none":null}],"empty":[],"nested":{"inner":{"x":-1.5}}})");
  CHECK(source.has_value());
  const std::string text = srf_engine::yaml::dump(*source);
  const auto back = srf_engine::yaml::parse(text);
  if (back.dump() != source->dump()) std::fprintf(stderr, "%s\n%s\n", text.c_str(), back.dump().c_str());
  CHECK_EQ(source->dump(), back.dump());
  // 파일 (임시 파일 → 이름 바꾸기) + 머리 주석
  const auto path = (std::filesystem::temp_directory_path() / "srf_test_dump.yaml").string();
  srf_engine::yaml::save(*source, path, "시험 파일\n두 번째 줄");
  CHECK_EQ(source->dump(), srf_engine::yaml::load(path).dump());
  std::filesystem::remove(path);
}

namespace {
const char* const kHandWritten = R"(# 부엌
extends: package://demo/room.yaml   # 물려받는 것

gravity: 9.80   # m/s²
objects:
  # 콜라 캔
  can_1: {extends: ./can.yaml, pose: {x: 1.0, y: 0.50}}  # 식탁 위
  desk:
    mass: 12.0       # 어림
    # 서랍 둘
    objects:
      top: {mass: 1}

      bottom:
        mass: 2      # 아래가 무겁다
  wall: {size: [1, 2, 3], color: '#c0ffee'}
steps:
  - go: here   # 하나
    fast: true
  - stop
  - [1, 2]
# 끝
)";

using srf_engine::yaml::parse;
using srf_engine::yaml::update;

// 줄 단위로 달라진 것: "-뺀 줄" "+넣은 줄"
std::string changed(const std::string& before, const std::string& after) {
  const auto lines = [](const std::string& text) {
    std::vector<std::string> out;
    std::istringstream stream(text);
    for (std::string line; std::getline(stream, line);) out.push_back(line);
    return out;
  };
  const auto a = lines(before), b = lines(after);
  std::size_t front = 0, back = 0;
  while (front < std::min(a.size(), b.size()) && a[front] == b[front]) ++front;
  while (back < std::min(a.size(), b.size()) - front && a[a.size() - 1 - back] == b[b.size() - 1 - back]) ++back;
  std::string out;
  for (std::size_t i = front; i < a.size() - back; ++i) out += "-" + a[i] + "\n";
  for (std::size_t i = front; i < b.size() - back; ++i) out += "+" + b[i] + "\n";
  return out;
}

srf_engine::Json without(const srf_engine::Json& from, const std::string& key) {
  auto out = srf_engine::Json::object();
  for (const auto& [name, value] : from.as_object()) if (name != key) out[name] = value;
  return out;
}
}  // namespace

SRF_TEST(util_yaml_update_touches_only_the_changed_lines) {
  const std::string text = kHandWritten;
  const auto base = parse(text);
  CHECK_EQ(text, update(text, base));
  CHECK_EQ(text, update(text, parse(srf_engine::yaml::dump(base))));  // 기계가 쓴 같은 값
  const auto diff = [&](const std::function<void(srf_engine::Json&)>& change) {
    auto now = base;
    change(now);
    const std::string out = update(text, now);
    return changed(text, out);
  };
  CHECK_EQ(std::string("-gravity: 9.80   # m/s²\n+gravity: 1.62   # m/s²\n"), diff([](auto& v) { v["gravity"] = 1.62; }));
  CHECK_EQ(std::string("-  can_1: {extends: ./can.yaml, pose: {x: 1.0, y: 0.50}}  # 식탁 위\n+  can_1: {extends: ./can.yaml, pose: {x: 2.5, y: 0.50}}  # 식탁 위\n"), diff([](auto& v) { v["objects"]["can_1"]["pose"]["x"] = 2.5; }));
  CHECK_EQ(std::string("-  can_1: {extends: ./can.yaml, pose: {x: 1.0, y: 0.50}}  # 식탁 위\n+  can_1: {extends: ./can.yaml, pose: {x: 1.0, y: 0.50, yaw: 1}, mass: 0.3}  # 식탁 위\n"),
           diff([](auto& v) { v["objects"]["can_1"]["pose"]["yaw"] = 1, v["objects"]["can_1"]["mass"] = 0.3; }));
  CHECK_EQ(std::string("-  can_1: {extends: ./can.yaml, pose: {x: 1.0, y: 0.50}}  # 식탁 위\n+  can_1: {pose: {x: 1.0, y: 0.50}}  # 식탁 위\n"), diff([](auto& v) { v["objects"]["can_1"] = without(v["objects"]["can_1"], "extends"); }));
  CHECK_EQ(std::string("-  can_1: {extends: ./can.yaml, pose: {x: 1.0, y: 0.50}}  # 식탁 위\n+  can_1: {extends: ./can.yaml, yaw: 2}  # 식탁 위\n"),  // 뒤쪽을 빼고 새로 넣기
           diff([](auto& v) { v["objects"]["can_1"] = without(v["objects"]["can_1"], "pose"), v["objects"]["can_1"]["yaw"] = 2; }));
  CHECK_EQ(std::string("-        mass: 2      # 아래가 무겁다\n+        mass: 3      # 아래가 무겁다\n"), diff([](auto& v) { v["objects"]["desk"]["objects"]["bottom"]["mass"] = 3; }));
  CHECK_EQ(std::string("+        friction: 0.4\n"), diff([](auto& v) { v["objects"]["desk"]["objects"]["bottom"]["friction"] = 0.4; }));
  CHECK_EQ(std::string("+  can_2: {extends: package://demo/can.yaml, pose: {x: 1.2}}\n"), diff([](auto& v) { v["objects"]["can_2"] = parse("{extends: package://demo/can.yaml, pose: {x: 1.2}}"); }));
  CHECK_EQ(std::string("-    mass: 12.0       # 어림\n"), diff([](auto& v) { v["objects"]["desk"] = without(v["objects"]["desk"], "mass"); }));
  CHECK_EQ(std::string("-  desk:\n+  table:\n"), diff([](auto& v) { const auto desk = v["objects"]["desk"]; v["objects"] = without(v["objects"], "desk"), v["objects"]["table"] = desk; }));
  CHECK_EQ(std::string("-  wall: {size: [1, 2, 3], color: '#c0ffee'}\n+  wall: {size: [1, 3], color: '#c0ffee'}\n"), diff([](auto& v) { v["objects"]["wall"]["size"] = parse("[1, 3]"); }));
  CHECK_EQ(std::string("+  - {go: there}\n"), diff([](auto& v) { v["steps"].push(parse("{go: there}")); }));
  CHECK_EQ(std::string("-  - stop\n"), diff([](auto& v) { v["steps"] = parse("[{go: here, fast: true}, [1, 2]]"); }));
  CHECK_EQ(std::string("-  - go: here   # 하나\n+  -\n"), diff([](auto& v) { v["steps"] = parse("[{fast: true}, stop, [1, 2]]"); }));
  CHECK_EQ(std::string("-gravity: 9.80   # m/s²\n+gravity: null   # m/s²\n"), diff([](auto& v) { v["gravity"] = srf_engine::Json(); }));
  CHECK_EQ(std::string("a: 2 # 끝"), update("a: 1 # 끝", parse("a: 2")));  // 줄바꿈 없는 끝
  CHECK_EQ(std::string("a: 1\r\n# 주석\r\nb: 2\r\nc: 3\r\n"), update("a: 1\r\n# 주석\r\nb: 1\r\n", parse("a: 1\nb: 2\nc: 3")));
  CHECK_EQ(std::string("# 빈 파일\na: 1\n"), update("# 빈 파일\n", parse("a: 1")));
  CHECK_EQ(std::string("a: 0.3\n"), update("a: 0.3\n", parse("a: 0.30000000000000004")));  // 적히는 자리 아래의 찌꺼기는 바뀐 것이 아니다
  auto bad = srf_engine::Json::object();
  bad["a"] = std::nan("");
  CHECK_THROWS_AS(update("a: 1\n", bad), std::runtime_error);
}

// 부모 바꾸기: 글 덩이가 주석째 간다
SRF_TEST(util_yaml_move_takes_the_comments_along) {
  using srf_engine::yaml::move;
  const std::string text = "# 방\nobjects:\n  # 빨간 컵\n  cup:   # 금 감\n    mass: 0.2  # 잰 것\n\n    pose:\n      x: 1\n  desk:\n    mass: 12  # 어림\n# 끝\n";
  const std::string inside = "# 방\nobjects:\n  desk:\n    mass: 12  # 어림\n    objects:\n      # 빨간 컵\n      mug:   # 금 감\n        mass: 0.2  # 잰 것\n\n        pose:\n          x: 1\n# 끝\n";
  CHECK_EQ(inside, move(text, {"objects", "cup"}, {"objects", "desk", "objects", "mug"}));
  const std::string back = move(inside, {"objects", "desk", "objects", "mug"}, {"objects", "cup"});  // 차례는 뒤로 간다. 비게 된 맵은 {}
  CHECK_EQ(std::string("# 방\nobjects:\n  desk:\n    mass: 12  # 어림\n    objects: {}\n  # 빨간 컵\n  cup:   # 금 감\n    mass: 0.2  # 잰 것\n\n    pose:\n      x: 1\n# 끝\n"), back);
  CHECK_EQ(std::string("a: {c: {y: 2}, b: {x: 1}}\n"), move("a: {c: {y: 2}}\nb: {x: 1}  # 한 줄 안으로 가면 주석은 없어진다\n", {"b"}, {"a", "b"}));
  CHECK_EQ(std::string("b:\n  x: 1\n  a: {y: 1} # 끝"), move("a: {y: 1} # 끝\nb:\n  x: 1", {"a"}, {"b", "a"}));
  const auto stops = [&](std::vector<std::string> from, std::vector<std::string> to) {
    try {
      (void)move(text, from, to);
    } catch (const std::runtime_error&) {
      return true;
    }
    return false;
  };
  CHECK(stops({"objects", "cap"}, {"objects", "x"}));
  CHECK(stops({"objects", "cup"}, {"objects", "desk"}));
  CHECK(stops({"objects", "desk"}, {"objects", "desk", "objects", "desk"}));
  CHECK(stops({"objects", "cup"}, {"objects", "desk", "mass", "cup"}));
}

// 아무 글에서 아무 값으로든: 다시 읽으면 그 값이고 (아니면 update 가 던진다)
SRF_TEST(util_yaml_update_reaches_any_value) {
  const std::vector<std::string> texts{kHandWritten, "", "# 주석뿐\n", "{a: 1, b: [1, {c: 2}]}", "- 1\n- a: 1\n  b: 2\n-\n  c: 3\n", "a:\n- 1\n- 2\nb:   # 빈 칸\nc: {}\nd: []\n", "x: {a: , b: 2}\n", "a:\n  b:\n    c: 1\nz: 1", "'a b': 1\n\"c\": [ 1 , 2 ]\n",
                                       "a:\n  long: {one: aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa, two: bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb, three: {four: [ccccccccccccccccc, 1]}}\n", "7\n"};
  for (const auto& from : texts)
    for (const auto& to : texts) CHECK_EQ(update(from, parse(to)), update(update(from, parse(to)), parse(to)));
  std::uint32_t state = 7;
  const auto roll = [&](std::uint32_t n) { state = state * 1664525u + 1013904223u; return (state >> 8) % n; };
  const std::vector<std::string> keys{"a", "b", "c d", "1", "true", "objects", "-x", "가"};
  const std::function<srf_engine::Json(int)> make = [&](int depth) -> srf_engine::Json {
    const auto kind = roll(depth > 0 ? 8 : 5);
    if (kind == 0) return srf_engine::Json();
    if (kind == 1) return srf_engine::Json(roll(2) == 0);
    if (kind == 2) return srf_engine::Json(roll(1000) / 8.0);
    if (kind == 3) return srf_engine::Json(std::vector<std::string>{"글 # 아님", "yes", "a: b", "[x", "plain", "it's \"q\"", "", "1.5"}[roll(8)]);
    if (kind == 4) return roll(2) ? srf_engine::Json::object() : srf_engine::Json::array();
    auto out = kind == 5 ? srf_engine::Json::array() : srf_engine::Json::object();
    for (std::uint32_t i = 0, n = roll(5); i < n; ++i) kind == 5 ? out.push(make(depth - 1)) : void(out[keys[roll(8)]] = make(depth - 1));
    return out;
  };
  const std::function<srf_engine::Json(const srf_engine::Json&)> mutate = [&](const srf_engine::Json& v) -> srf_engine::Json {
    if (roll(6) == 0) return make(3);
    if (v.is_object()) {
      auto out = srf_engine::Json::object();
      for (const auto& [key, item] : v.as_object()) if (roll(8) != 0) out[roll(12) == 0 ? keys[roll(8)] : key] = roll(3) == 0 ? mutate(item) : item;
      if (roll(4) == 0) out[keys[roll(8)]] = make(2);
      return out;
    }
    if (v.is_array()) {
      auto out = srf_engine::Json::array();
      for (const auto& item : v.as_array()) {
        if (roll(8) == 0) out.push(make(2));
        if (roll(8) != 0) out.push(roll(3) == 0 ? mutate(item) : item);
      }
      return out;
    }
    return v;
  };
  for (const auto& start : texts) {
    std::string text = start;
    for (int i = 0; i < 1500; ++i) {
      const auto next = mutate(parse(text));
      try {
        text = update(text, next);
      } catch (const std::exception& e) {
        std::fprintf(stderr, "%s\n--- 글\n%s\n--- 값\n%s\n", e.what(), text.c_str(), next.dump().c_str());
        CHECK(false);
        return;
      }
      if (i % 50 == 49) text = start;
    }
  }
}

SRF_TEST(util_yaml_errors_have_line) {
  const auto line_of = [](const std::string& text) {
    try {
      (void)srf_engine::yaml::parse(text);
    } catch (const srf_engine::yaml::Error& error) {
      return error.line();
    }
    return 0;
  };
  CHECK_EQ(2, line_of("a: 1\nb: [1, 2\n"));
  CHECK_EQ(3, line_of("a: 1\nb: 2\na: 3\n"));        // 같은 키
  CHECK_EQ(2, line_of("a: 1\nb: |\n  text\n"));      // 여러 줄 문자열
  CHECK_EQ(3, line_of("a:\n  b: 1\n    c: 2\n"));    // 들여쓰기
}

namespace {
srf_engine::msgs::Transform math_translation(double x, double y = 0.0, double z = 0.0) {
  srf_engine::msgs::Transform transform;
  transform.translation = {x, y, z};
  return transform;
}
}  // namespace

SRF_TEST(math_roundtrip_and_compose) {
  const auto q = srf_engine::math::from_rpy(0.2, -0.3, 0.7);
  const auto rpy = srf_engine::math::to_rpy(q);
  CHECK_NEAR(0.2, rpy.roll, 1e-9);
  CHECK_NEAR(-0.3, rpy.pitch, 1e-9);
  CHECK_NEAR(0.7, rpy.yaw, 1e-9);
  const auto point = srf_engine::math::apply(math_translation(1.0, 2.0, 3.0), srf_engine::msgs::Vector3{0.5, -0.5, 0.0});
  CHECK_NEAR(1.5, point.x, 1e-12);
  CHECK_NEAR(1.5, point.y, 1e-12);
  const auto inverse = srf_engine::math::inverse(math_translation(1.0, 2.0, 3.0));
  const auto roundtrip = srf_engine::math::compose(math_translation(1.0, 2.0, 3.0), inverse);
  CHECK_NEAR(0.0, roundtrip.translation.x, 1e-12);
  CHECK_NEAR(0.0, roundtrip.translation.y, 1e-12);
}

namespace {
std::filesystem::path yaml_dir(const std::string& name) {
  const auto dir = std::filesystem::temp_directory_path() / ("srf_test_extends_" + name);
  std::filesystem::remove_all(dir);
  std::filesystem::create_directories(dir);
  return dir;
}
void put(const std::filesystem::path& path, const std::string& text) {
  std::filesystem::create_directories(path.parent_path());
  std::ofstream(path) << text;
}
}  // namespace

SRF_TEST(util_yaml_extends_chain_and_deep_merge) {
  const auto dir = yaml_dir("chain");
  put(dir / "base" / "root.yaml", "a: 1\nlist: [1, 2, 3]\nnested: {x: 1, y: 2, deep: {k: base}}\n");
  put(dir / "base" / "mid.yaml", "extends: ./root.yaml\nb: 2\nnested: {y: 20}\n");  // root 는 mid 기준 상대 경로
  put(dir / "robot" / "child.yaml", "extends: ../base/mid.yaml\nlist: [9]\nnested: {deep: {k: child}}\n");
  const auto doc = srf_engine::yaml::load((dir / "robot" / "child.yaml").string());
  CHECK(!doc.contains("extends"));
  CHECK_EQ(1, doc["a"].as_int());
  CHECK_EQ(2, doc["b"].as_int());
  CHECK_EQ(1u, doc["list"].as_array().size());  // 목록은 바꾼다
  CHECK_EQ(9, doc["list"].as_array()[0].as_int());
  CHECK_EQ(1, doc["nested"]["x"].as_int());   // 맵은 키마다 합친다
  CHECK_EQ(20, doc["nested"]["y"].as_int());
  CHECK_EQ(std::string("child"), doc["nested"]["deep"]["k"].as_string());
}

SRF_TEST(util_yaml_extends_inside_a_map) {
  const auto dir = yaml_dir("inside");
  put(dir / "objects" / "can.yaml", "kind: can\nmass: 1\nmesh: ./can.stl\n");
  put(dir / "objects" / "crushed.yaml", "extends: ./can.yaml\ncrushed: true\n");
  put(dir / "worlds" / "a.yaml", "objects:\n  can_1: {extends: ../objects/can.yaml, x: 1}\n  can_2: {extends: ../objects/can.yaml, x: 2}\n");
  put(dir / "other" / "b.yaml", "extends: ../worlds/a.yaml\nobjects:\n  can_1: {x: 5}\n  can_2: null\n  can_3: {extends: ../objects/crushed.yaml, mass: 3}\nitems:\n  - {extends: ../objects/can.yaml, x: 9}\n");
  std::vector<std::string> files;
  const auto doc = srf_engine::yaml::load((dir / "other" / "b.yaml").string(), {}, [&](srf_engine::Json& document, const std::string& path) {
    files.push_back(std::filesystem::path(path).filename().string());
    if (document.contains("mesh")) document["mesh"] = (std::filesystem::path(path).parent_path() / document["mesh"].as_string()).lexically_normal().string();
  });
  CHECK_EQ(5, doc["objects"]["can_1"]["x"].as_int());
  CHECK_EQ(std::string("can"), doc["objects"]["can_1"]["kind"].as_string());  // 밑 파일의 extends 가 남긴 값
  CHECK(doc["objects"].contains("can_2") && doc["objects"]["can_2"].is_null());  // null 은 값으로 남는다: 빼는 것은 읽는 쪽
  CHECK_EQ(3, doc["objects"]["can_3"]["mass"].as_int());  // 그 맵에 적은 것이 제 extends 를 이긴다
  CHECK(doc["objects"]["can_3"]["crushed"].as_bool() && !doc["objects"]["can_3"].contains("extends"));
  CHECK_EQ(std::string("can"), doc["items"].as_array()[0]["kind"].as_string());  // 목록 안의 맵도
  CHECK_EQ((dir / "objects" / "can.stl").lexically_normal().string(), doc["objects"]["can_3"]["mesh"].as_string());  // 그 줄이 적힌 파일 기준
  CHECK_EQ(std::string("b.yaml"), files.front());

  const auto message = [&](const char* name, const std::string& text) {
    put(dir / name, text);
    try {
      (void)srf_engine::yaml::load((dir / name).string());
    } catch (const std::runtime_error& error) {
      return std::string(error.what());
    }
    return std::string();
  };
  const std::string missing = message("missing.yaml", "objects:\n  a: {extends: ./objects/nope.yaml}\n");
  CHECK(missing.find("missing.yaml → ") != std::string::npos && missing.find("nope.yaml") != std::string::npos);
  put(dir / "loop.yaml", "inner: {extends: ./cycle.yaml}\n");
  const std::string cycle = message("cycle.yaml", "a: {extends: ./loop.yaml}\n");
  CHECK(cycle.find("in a circle") != std::string::npos && cycle.find("loop.yaml → ") != std::string::npos);
  CHECK(message("wrong.yaml", "a: {extends: 3}\n").find("extends takes a path") != std::string::npos);
  // package:// 는 넘긴 표로 푼다. 모르는 이름이면 파일 · 줄 · 아는 이름을 말한다
  put(dir / "p.yaml", "a: {extends: package://things/can.yaml}\nb: {extends: [package://things/crushed.yaml]}\n");
  const std::map<std::string, std::string> packages{{"things", (dir / "objects").string()}};
  CHECK(srf_engine::yaml::load((dir / "p.yaml").string(), packages)["b"]["crushed"].as_bool());
  CHECK(message("q.yaml", "x: 1\na: {extends: package://nope/can.yaml}\n").find("q.yaml:2:") != std::string::npos);
  try {
    (void)srf_engine::yaml::load((dir / "q.yaml").string(), packages);
    CHECK(false);
  } catch (const std::runtime_error& error) {
    CHECK(std::string(error.what()).find("known: things") != std::string::npos);
  }
  // 스키마가 설명하는 extends 항목 (맵) 은 보통 칸이다
  put(dir / "schema.yaml", "properties:\n  extends:\n    type: string\n");
  CHECK_EQ(std::string("string"), srf_engine::yaml::load((dir / "schema.yaml").string())["properties"]["extends"]["type"].as_string());
}

SRF_TEST(a_path_without_a_dot_starts_at_the_base) {
  using srf_engine::yaml::resolve_path;
  const auto dir = std::filesystem::weakly_canonical(std::filesystem::temp_directory_path()) / "srf_test_base";
  std::filesystem::remove_all(dir);
  const auto file = [&](const std::string& name) {
    std::filesystem::create_directories((dir / name).parent_path());
    std::ofstream(dir / name) << "a: 1\n";
    return (dir / name).string();
  };
  const std::string app = file("ws/configs/app.yaml"), robot = file("ws/configs/robots/pak.yaml"), near = file("ws/configs/robots/near.yaml"), top = file("ws/meshes/a.yaml"), other = file("lib/objects/can.yaml");
  const std::string ws = (dir / "ws").string(), lib = (dir / "lib").string();
  CHECK_EQ(near, resolve_path("./near.yaml", robot, {}));
  CHECK_EQ(app, resolve_path("../app.yaml", robot, {}));
  CHECK_EQ(top, resolve_path("meshes/a.yaml", robot, {}));  // 아무도 안 정하면 프로젝트 폴더
  CHECK_EQ((dir / "x.yaml").string(), resolve_path("x.yaml", robot, {{}, dir.string()}));
  CHECK_EQ(ws + "/x.yaml", resolve_path("x.yaml", robot, {{{"all", dir.string()}}, ws}));   // 우리 프로젝트를 품은 package
  CHECK_EQ(lib + "/x.yaml", resolve_path("x.yaml", other, {{{"lib", lib}}, ws}));  // 남의 package 안의 파일
  std::string why;
  try { (void)resolve_path("near.yaml", robot, {}); } catch (const std::exception& error) { why = error.what(); }
  CHECK(why.find("write ./near.yaml") != std::string::npos);

  std::ofstream(app) << "packages: {tools: meshes}\nconfigs: {one: meshes/a.yaml, two: ./robots/pak.yaml}\n";
  const auto config = srf_engine::AppConfig::load(app);
  CHECK_EQ(1, (*config.config("one"))["a"].as_int(0));
  CHECK_EQ(1, (*config.config("two"))["a"].as_int(0));
  CHECK_EQ(ws + "/meshes", config.packages().at("tools"));
  std::ofstream(app) << "base: ../../lib\nconfigs: {one: objects/can.yaml}\n";
  CHECK_EQ(1, (*srf_engine::AppConfig::load(app).config("one"))["a"].as_int(0));
  CHECK_EQ(lib, srf_engine::AppConfig::load(app).paths().base);
  CHECK_EQ(ws, srf_engine::AppConfig::load(app, ws).paths().base);  // 프로그램이 준 것이 먼저
}

SRF_TEST(util_config_file_knows_where_values_come_from) {
  const auto dir = yaml_dir("config");
  put(dir / "objects" / "can.yaml", "mass: 1\nmesh: ./can.stl\nfriction: 0.3\n");
  put(dir / "objects" / "crushed.yaml", "extends: ./can.yaml\nfriction: 0.5\n");
  put(dir / "a.yaml", "objects:\n  can_1: {extends: ./objects/crushed.yaml, pose: {x: 1}}\n  can_2: {extends: ./objects/can.yaml}\n");
  put(dir / "far" / "b.yaml", "extends: ../a.yaml\nobjects:\n  can_1: {pose: {x: 2}}\n  can_2: null\n");
  srf_engine::ConfigFileOptions options;
  options.paths.packages = {{"things", (dir / "objects").string()}};
  options.path_fields = {"mesh"};
  options.removable = {"objects"};
  const auto root = srf_engine::load_config_file((dir / "far" / "b.yaml").string(), options);
  const auto objects = root.map("objects").maps();
  CHECK_EQ(1u, objects.size());  // can_2 는 뺐다
  const auto& can = objects.at(0).second;
  const auto name = [](const std::string& path) { return std::filesystem::path(path).filename().string(); };
  CHECK_EQ(std::string("crushed.yaml"), name(can.file("friction")));
  CHECK_EQ(std::string("can.yaml"), name(can.file("mass")));
  CHECK_EQ(std::string("b.yaml"), name(can.map("pose").file("x")));
  CHECK_EQ(2u, can.inherited().size());
  CHECK_EQ(std::string("crushed.yaml"), name(can.inherited().back()));
  CHECK_EQ((dir / "objects" / "can.stl").string(), *can.text("mesh"));  // 다른 폴더의 파일이 물려받아도 적은 파일 기준
  put(dir / "same.yaml", "extends: ./a.yaml\n");
  CHECK_EQ(2u, srf_engine::load_config_file((dir / "same.yaml").string(), options).map("objects").maps().size());  // 아무것도 안 고친 파일
  const auto message = [&](const std::string& text, auto use) {
    put(dir / "bad.yaml", text);
    try {
      use(srf_engine::load_config_file((dir / "bad.yaml").string(), options));
    } catch (const std::runtime_error& error) {
      return std::string(error.what());
    }
    return std::string();
  };
  const auto nothing = [](const srf_engine::ConfigNode&) {};
  CHECK(message("objects:\n  chair: null\n", nothing).find("objects.chair") != std::string::npos);
  put(dir / "desk.yaml", "objects:\n  drawer: {mass: 1}\n");
  CHECK(message("objects:\n  a: {extends: ./desk.yaml, objects: {drawr: null}}\n", nothing).find("objects.a.objects.drawr") != std::string::npos);  // 안쪽도
  CHECK_EQ(std::string(), message("objects:\n  a: {extends: ./desk.yaml, objects: {drawer: null}}\n", nothing));
  CHECK(message("mesh: /tmp/can.stl\n", nothing).find("absolute paths") != std::string::npos);
  CHECK(message("extends: /tmp/can.yaml\n", nothing).find("absolute paths") != std::string::npos);
  CHECK(message("mesh: package://nope/can.stl\n", nothing).find(".yaml:1:") != std::string::npos);
  CHECK(message("mas: 1\n", [](const srf_engine::ConfigNode& node) { node.only({"mass"}); }).find("mas: unknown field, did you mean mass? (known: mass)") != std::string::npos);
  CHECK(message("a: 1\nmass:3\n", nothing).find("bad.yaml: yaml line 2: write name: value") != std::string::npos);  // 어느 파일인지도
  options.variants = "one_of";  // 한 칸은 그것을 든 맵 위에 덮인다: 그 맵의 이름도 뺄 수 있다
  CHECK_EQ(std::string(), message("objects: {box: {mass: 1}}\none_of: {two: {objects: {box: null}}}\n", nothing));
  CHECK(message("objects: {box: {mass: 1}}\none_of: {two: {objects: {bax: null}}}\n", nothing).find("one_of.two.objects.bax") != std::string::npos);
  options.variants.clear();
  put(dir / "two.yaml", "objects: {box: {mass: 1, friction: 0.5}}\none_of: {two: {objects: {box: {mass: 2}}}}\n");
  const auto two = srf_engine::load_config_file((dir / "two.yaml").string(), options);
  const auto over = two.map("one_of").map("two").over(two);
  CHECK_NEAR(2.0, *over.map("objects").map("box").number("mass"), 1e-9);
  CHECK_NEAR(0.5, *over.map("objects").map("box").number("friction"), 1e-9);
  CHECK_EQ(std::string("mass"), srf_engine::strings::closest("mas", {"shape", "mass"}));
  CHECK_EQ(std::string(), srf_engine::strings::closest("colour_of_it", {"shape", "mass"}));
  CHECK(message("mass: heavy\n", [](const srf_engine::ConfigNode& node) { (void)node.number("mass"); }).find("takes a number") != std::string::npos);
  CHECK_EQ(std::string("package://things/can.stl"), srf_engine::portable_path((dir / "objects" / "can.stl").string(), (dir / "far" / "b.yaml").string(), options.paths));
  CHECK_EQ(std::string("../a.yaml"), srf_engine::portable_path((dir / "a.yaml").string(), (dir / "far" / "b.yaml").string(), options.paths));
  // 차이를 밑 위에 합치면 지금 것이 된다
  const auto base = srf_engine::yaml::parse("a: 1\nb: {c: 2, d: 3}\ne: [1, 2]\n"), now = srf_engine::yaml::parse("a: 1\nb: {c: 5}\nf: 7\n");
  CHECK_EQ(srf_engine::yaml::parse("b: {c: 5, d: null}\nf: 7\ne: null\n").dump(), srf_engine::config_changes(base, now).dump());
}

// 저장하지 않은 글로 읽기 · 디스크의 파일을 고쳐 쓰기
SRF_TEST(util_config_reads_unsaved_texts_and_saves_in_place) {
  const auto dir = yaml_dir("texts");
  put(dir / "can.yaml", "mass: 1   # 어림\nmesh: ./can.obj\n");
  put(dir / "room.yaml", "extends: ./can.yaml\nx: 1\n");
  srf_engine::ConfigFileOptions options;
  options.path_fields = {"mesh"};
  const auto mass = [&] { return srf_engine::load_config_file((dir / "room.yaml").string(), options).number("mass").value(); };
  CHECK_EQ(1.0, mass());
  options.texts[(dir / "far" / ".." / "can.yaml").string()] = "mass: 5\nmesh: ./can.obj\n";  // 물려받는 파일 · 다르게 적은 경로
  CHECK_EQ(5.0, mass());
  options.texts[(dir / "new.yaml").string()] = "extends: ./can.yaml\n";  // 디스크에 아직 없는 파일
  const auto unsaved = srf_engine::load_config_file((dir / "new.yaml").string(), options);
  CHECK_EQ(5.0, unsaved.number("mass").value());
  CHECK_EQ((dir / "can.obj").string(), unsaved.text("mesh").value());
  CHECK_EQ((dir / "can.yaml").string(), unsaved.file("mass"));
  options.texts.clear();
  CHECK_EQ(1.0, mass());

  const auto path = (dir / "can.yaml").string();
  const auto text = [&] { std::stringstream out; out << std::ifstream(path).rdbuf(); return out.str(); };
  auto value = srf_engine::yaml::parse(text());
  const auto before = std::filesystem::last_write_time(path);
  srf_engine::yaml::save_update(value, path, path);
  CHECK(before == std::filesystem::last_write_time(path));  // 같은 값이면 안 쓴다
  value["mass"] = 2;
  srf_engine::yaml::save_update(value, path, path);
  CHECK_EQ(std::string("mass: 2   # 어림\nmesh: ./can.obj\n"), text());
  value["mass"] = std::nan("");
  CHECK_THROWS_AS(srf_engine::yaml::save_update(value, path, path), std::runtime_error);
  CHECK_EQ(std::string("mass: 2   # 어림\nmesh: ./can.obj\n"), text());  // 못 쓰면 그대로
  // 다른 이름으로: 연 글의 주석이 가고, 덮이는 파일의 것은 안 남는다
  const auto other = (dir / "other.yaml").string();
  put(other, "mass: 7   # 남의 설명\n");
  value["mass"] = 3;
  srf_engine::yaml::save_update(value, other, path);
  std::stringstream copied;
  copied << std::ifstream(other).rdbuf();
  CHECK_EQ(std::string("mass: 3   # 어림\nmesh: ./can.obj\n"), copied.str());
  CHECK_EQ(std::string("mass: 2   # 어림\nmesh: ./can.obj\n"), text());
}

SRF_TEST(util_yaml_extends_list_and_cycle) {
  const auto dir = yaml_dir("list");
  put(dir / "a.yaml", "v: a\nonly_a: 1\n");
  put(dir / "b.yaml", "v: b\nonly_b: 2\n");
  put(dir / "c.yaml", "extends: [./a.yaml, ./b.yaml]\nown: 3\n");
  const auto doc = srf_engine::yaml::load((dir / "c.yaml").string());
  CHECK_EQ(std::string("b"), doc["v"].as_string());  // 뒤 부모가 이긴다
  CHECK_EQ(1, doc["only_a"].as_int());
  CHECK_EQ(2, doc["only_b"].as_int());
  CHECK_EQ(3, doc["own"].as_int());
  put(dir / "x.yaml", "extends: ./y.yaml\n");
  put(dir / "y.yaml", "extends: ./x.yaml\n");
  std::string message;
  try {
    (void)srf_engine::yaml::load((dir / "x.yaml").string());
  } catch (const std::runtime_error& error) {
    message = error.what();
  }
  CHECK(message.find("in a circle") != std::string::npos);
  CHECK(message.find("x.yaml → ") != std::string::npos && message.find("y.yaml") != std::string::npos);
  CHECK_THROWS_AS(srf_engine::yaml::load((dir / "missing_base.yaml").string()), std::runtime_error);
}


SRF_TEST(util_app_config_lists_config_files) {
  const auto root = yaml_dir("app");
  put(root / "base" / "camera.yaml", "width: 424\nserial: \"base\"\n");
  put(root / "robot" / "configs" / "app.yaml", "configs:\n  camera: ./camera.yaml\n  broken: ./missing.yaml\npackages:\n  demo: ../desc\n  abs: /opt/abs\n");
  put(root / "robot" / "configs" / "camera.yaml", "extends: ../../base/camera.yaml\nserial: \"0123\"\n");
  const auto app = srf_engine::AppConfig::load((root / "robot" / "configs" / "app.yaml").string());
  const auto camera = app.config("camera");
  CHECK(camera.has_value());
  CHECK_EQ(424, (*camera)["width"].as_int());                       // base 에서
  CHECK_EQ(std::string("0123"), (*camera)["serial"].as_string());  // 이 로봇 값
  CHECK(!app.config("none").has_value());                          // 목록에 없음
  CHECK_THROWS_AS(app.config("broken"), std::runtime_error);       // 목록에 있는데 파일이 없음
  const auto packages = app.packages();
  CHECK_EQ((root / "robot" / "desc").string(), packages.at("demo"));  // app.yaml 기준
  CHECK_EQ(std::string("/opt/abs"), packages.at("abs"));
  const auto near = std::filesystem::relative(root / "robot" / "configs" / "app.yaml").string();  // --config configs/app.yaml
  CHECK_EQ(packages.at("demo"), srf_engine::AppConfig::load(near).packages().at("demo"));
  CHECK(!srf_engine::AppConfig().config("camera").has_value());    // 빈 설정
  CHECK_THROWS_AS(srf_engine::AppConfig::load((root / "nothing.yaml").string()), std::runtime_error);
}

// app.yaml 의 경로는 어디서나 같은 꼴: 상대 · 절대 · package:// · file://. 표에 없는 이름이면 어디의 무엇이고 아는 이름이 무엇인지 말한다
SRF_TEST(util_app_config_takes_package_paths) {
  const auto root = yaml_dir("app_packages");
  put(root / "desc" / "params" / "base.yaml", "width: 424\n");
  put(root / "desc" / "params" / "camera.yaml", "extends: package://demo/params/base.yaml\nserial: \"7\"\n");
  put(root / "configs" / "app.yaml", "packages: {demo: ../desc}\nconfigs:\n  near: package://demo/params/camera.yaml\n  file: \"file://" + (root / "desc" / "params" / "base.yaml").string() + "\"\n  lost: package://other/a.yaml\n"
      "network:\n  security: true\n  secret_key_file: package://demo/robot.key\n");
  (void)srf_engine::net::create_secret_key_file((root / "desc" / "robot.key").string());
  const auto app = srf_engine::AppConfig::load((root / "configs" / "app.yaml").string());
  CHECK_EQ(424, (*app.config("near"))["width"].as_int());  // extends 도
  CHECK_EQ(424, (*app.config("file"))["width"].as_int());
  srf_engine::net::PeerNetworkOptions network;
  app.add_network(network);
  CHECK(!network.secret_key.empty());
  try {
    (void)app.config("lost");
    CHECK(false);
  } catch (const std::runtime_error& error) {
    const std::string why = error.what();
    CHECK(why.find("app.yaml") != std::string::npos && why.find("package://other/a.yaml") != std::string::npos && why.find("demo") != std::string::npos);
  }
}

// network 절: 비밀키는 파일로만 (app.yaml 기준 경로), 공개키는 글로
SRF_TEST(util_app_config_reads_the_network_keys) {
  const auto root = yaml_dir("keys");
  const auto load = [&](const std::string& text) {
    put(root / "configs" / "app.yaml", text);
    return srf_engine::AppConfig::load((root / "configs" / "app.yaml").string());
  };
  const std::string pc = public_key("pc"), viz = public_key("viz");
  std::filesystem::create_directories(root / "secrets");
  const auto own = root / "secrets" / "own.key";
  const std::string mine = srf_engine::net::create_secret_key_file(own.string());
  const auto app = load("network:\n  secret_key_file: ../secrets/own.key\n  encrypt: false\n  clients:\n    - {name: pc, public_key: \"" + pc + "\"}\n    - name: \"/robot.*/\"\n      public_key:\n        - " + viz + "\n        - \"" + pc + "\"\n  servers:\n    hub:\n      host: 10.0.0.2\n      port: 9100\n      public_key: \"" + viz + "\"\n      connect: true\n      fallback:\n        servers: [spare]\n        when: {leave: {silent: 5, slow: {over: 0.2, for: 10}}, next: 4, return: 7}\n    spare: {host: 10.0.0.3}\n  fallback: {servers: [spare]}\n  relay:\n    enabled: true\n    filter: {apps: [viz], servers: [hub]}\n  apps:\n    pak: " + viz + "\n    \"#e2a643\": " + pc + "\n");
  srf_engine::net::PeerNetworkOptions options;
  app.add_network(options);
  CHECK(srf_engine::net::public_key_of(options.secret_key) == mine && !options.encrypt);
  CHECK(options.clients.size() == 2 && options.clients.at(0).names == std::vector<std::string>{"pc"} && options.clients.at(0).public_keys == std::vector<std::string>{pc});  // 적은 순서대로
  CHECK(options.clients.at(1).names == std::vector<std::string>{"/robot.*/"} && options.clients.at(1).public_keys == (std::vector<std::string>{viz, pc}));
  CHECK(options.servers.size() == 2 && options.servers.at(0).address == "10.0.0.2:9100" && options.servers.at(0).public_key == viz);
  CHECK(options.servers.at(1).address == "10.0.0.3:9000" && options.servers.at(1).public_key.empty());
  CHECK(options.servers.at(0).name == "hub" && options.servers.at(0).connect && options.servers.at(1).name == "spare" && !options.servers.at(1).connect);  // 적은 것만 붙는다
  const auto& spare = options.servers.at(0).fallback;
  CHECK(spare && spare->servers == std::vector<std::string>{"spare"} && spare->when.leave.silent == 5.0 && spare->when.leave.slow && spare->when.leave.slow->over == 0.2 && spare->when.leave.slow->lasting == 10.0 && spare->when.return_after == 7.0 && spare->when.next == 4.0);
  CHECK(options.fallback && options.fallback->when.leave.silent == 3.0 && !options.fallback->when.return_after && !options.fallback->when.leave.slow);
  CHECK(options.relay.enabled && options.relay.filter.apps == std::vector<std::string>{"viz"} && options.relay.filter.servers == std::vector<std::string>{"hub"});
  CHECK(!load("configs: {}\n").relay() && load("network:\n  relay: {enabled: false, filter: {servers: true}}\n").relay()->filter.all_servers);
  CHECK(options.apps.size() == 2 && options.apps.at(0).app == "pak" && options.apps.at(0).public_key == viz && options.apps.at(1).app == "#e2a643");
  srf_engine::net::PeerNetworkOptions given;  // 명령줄이 준 것이 먼저다
  given.secret_key = secret_key("given");
  app.add_network(given);
  CHECK(given.secret_key == secret_key("given"));
  srf_engine::net::PeerNetworkOptions typed;  // 명령줄에 주소만 준 서버: 그 파일에 적힌 공개키를 쓰고 두 번 붙지 않는다
  typed.add_server("10.0.0.2", 9100);
  typed.add_server("10.0.0.3", 9000, pc);
  app.add_network(typed);
  CHECK(typed.servers.size() == 2 && typed.servers.at(0).public_key == viz && typed.servers.at(1).public_key == pc);
  CHECK(typed.servers.at(0).name == "hub" && typed.servers.at(0).fallback && typed.servers.at(1).connect);  // 명령줄이 붙으라고 한 것은 붙는다
  // 보안을 끄고 켜도 적어 둔 것은 남는다. 끄면 열쇠 파일은 읽지 않고, 명령줄이 파일보다 먼저다
  const std::string listed = "\n  secret_key_file: ../secrets/own.key\n  clients: [{name: pc, public_key: \"" + pc + "\"}]\n";
  const auto with = [&](const std::string& security, std::optional<bool> typed_security = {}) {
    srf_engine::net::PeerNetworkOptions out;
    load("network:" + security + listed).add_network(out, typed_security);
    return out;
  };
  for (const auto& [text, said, on] : std::vector<std::tuple<std::string, std::optional<bool>, bool>>{{"\n  security: true", {}, true}, {"\n  security: false", {}, false}, {"\n  security: false", true, true}, {"\n  security: true", false, false}, {"", false, false}}) {
    const auto got = with(text, said);
    CHECK(got.security == on && got.clients.size() == 1 && got.secret_key.empty() != on);
  }
  for (const std::string& line : std::vector<std::string>{"clients: []", "encrypt: true", "secret_key_file: ../secrets/own.key", "apps: {pak: \"" + viz + "\"}"}) {  // 적혀 있으면 값이 비었어도 뜨지 않는다. false 를 적으면 뜬다
    for (const bool said : {false, true}) {
      srf_engine::Context::Options out;
      out.network.host = "127.0.0.1", out.network.announce = false;
      load("network:\n  " + line + (said ? "\n  security: false\n" : "\n")).add_network(out.network);
      if (said) srf_engine::Context off(out);
      else CHECK_THROWS_AS(srf_engine::Context(out), std::invalid_argument);
    }
  }
  CHECK(!with("").security && !with("").secret_key.empty());  // 켤지 끌지 안 적었다: 뜰 때 오류 (session: security_is_off_unless_said)
  // 붙기만 하는 도구: 준 것으로 정한다. 문을 열면 말이 없을 때 끔
  const auto tool = [&](const std::string& text, bool opens, bool key, std::optional<bool> said = {}) {
    srf_engine::net::PeerNetworkOptions out;
    out.add_server("10.0.0.2", 9000, key ? viz : "");
    load(text).add_tool_network(out, opens, said);
    return out.security_on();
  };
  const std::string none = "configs: {}\n", closed = "network:\n  security: false\n", keyed = "network:" + listed;
  CHECK(!tool(none, false, false) && tool(none, false, true) && tool(keyed, false, false) && !tool(none, true, false));
  CHECK(!tool(closed, false, false) && !tool(closed, true, true) && tool(closed, false, true) && tool("network:\n  security: true\n", false, false));  // 명령줄로 준 열쇠는 조용히 버리지 않는다
  CHECK(tool("network:\n  clients: []\n", false, false) && tool("network:\n  encrypt: true\n", false, false));
  CHECK(tool(closed, true, false, true) && !tool(keyed, false, true, false));
  CHECK(!load("configs: {}\n").security() && load("network:\n  security: false\n").security() == false && load("network:\n  clients: []\n").clients().empty());
  CHECK(!srf_engine::net::security_argument(srf_engine::Args({"--x", "1"})) && srf_engine::net::security_argument(srf_engine::Args({"--security", "off"})) == false && srf_engine::net::security_argument(srf_engine::Args({"--security", "on"})) == true);
  CHECK_THROWS_AS(srf_engine::net::security_argument(srf_engine::Args({"--security", "no"})), std::invalid_argument);
  CHECK(load("configs: {}\n").clients().empty() && load("configs: {}\n").servers().empty() && srf_engine::AppConfig().clients().empty());
  // 조용히 넘어가면 누구나 붙거나 확인 없이 붙는 App 이 되는 것들. 오류에 적힌 값은 나오지 않는다
  const auto reason = [&](const std::string& text) -> std::string {
    try {
      srf_engine::net::PeerNetworkOptions out;
      load(text).add_network(out);
      return {};
    } catch (const std::runtime_error& error) {
      return error.what();
    }
  };
  const std::string secret = secret_key("pc"), part = secret.substr(11, 12);
  for (const std::string& text : std::vector<std::string>{std::string("token: ") + part, std::string("token_file: ") + part, std::string("client:\n    - {name: pc}"), std::string("clients:"), std::string("security: maybe"), std::string("clients: {pc: ") + part + "}",
                                  std::string("clients:\n    - {name: pc}"), "clients:\n    - {public_key: \"" + pc + "\"}", "clients:\n    - {name: pc, token_file: " + part + "}", "clients:\n    - {name: pc, public_key: " + part + "}",
                                  "clients:\n    - {name: pc, public_key: \"" + secret + "\"}", std::string("clients:\n    - {name: pc, public_key: []}"), std::string("servers:\n    b: {host: a, public_keys: x}"), std::string("servers:\n    b: {host: a, public_key: }"),
                                  "servers:\n    b: {host: a, token: " + part + "}", std::string("servers:\n    b: {port: 9100}"), std::string("servers:\n    - {host: a}"),
                                  std::string("servers:\n    b: {host: a, connect: yes please}"), std::string("servers:\n    b: {host: a, fallback: {servers: [c]}}"), std::string("servers:\n    b: {host: a, fallback: {servers: [b], wen: {}}}"),
                                  std::string("servers:\n    b: {host: a, fallback: {servers: [b], when: {leave: {silent: soon}}}}"), std::string("servers:\n    b: {host: a, fallback: {servers: [b], when: {leave: {slow: {over: 1}}}}}"), std::string("fallback: {servers: []}"), std::string("servers:\n    b: {host: a, fallback: {servers: [c], when: {next: {for: 3}}}}\n    c: {host: a}"), std::string("servers:\n    b: {host: a, fallback: {servers: [c], when: {return: true}}}\n    c: {host: a}"), std::string("servers:\n    b: {host: a, fallback: {servers: [c], when: {silent: 3}}}\n    c: {host: a}"),
                                  std::string("relay: true"), std::string("relay: {filter: {apps: [a]}}"), std::string("relay: {enabled: true, filter: {servers: [a]}}"), std::string("relay: {enabled: true, filter: {apps: []}}"), std::string("apps:\n    #e2a643: x"), "apps:\n    pak: " + part, "secret_key_file: ../secrets/missing", std::string("encrypt: maybe")}) {
    const auto why = reason("network:\n  " + text + "\n");
    if (why.empty()) std::printf("받아들였다: %s\n", text.substr(0, 40).c_str());
    CHECK(!why.empty() && why.find(part) == std::string::npos);
  }
  CHECK_THROWS_AS(load("network: [a]\n"), std::runtime_error);
}

SRF_TEST(util_secret_key_files_are_private_and_never_overwritten) {
  namespace fs = std::filesystem;
  const auto root = yaml_dir("key_files");
  fs::create_directories(root);
  const std::string path = (root / "pc.key").string();
  const std::string open = srf_engine::net::create_secret_key_file(path);
  CHECK(open.size() == 44 && open.find(':') == std::string::npos);
  CHECK((fs::status(path).permissions() & fs::perms::mask) == (fs::perms::owner_read | fs::perms::owner_write));
  const std::string secret = srf_engine::net::read_secret_key_file(path);
  CHECK(srf_engine::net::public_key_of(secret) == open);
  const auto reason = [](const std::function<void()>& run) -> std::string {
    try {
      run();
      return {};
    } catch (const std::exception& error) {
      return error.what();
    }
  };
  CHECK(reason([&] { (void)srf_engine::net::create_secret_key_file(path); }).find("already exists") != std::string::npos);
  CHECK(srf_engine::net::read_secret_key_file(path) == secret);
  // 공개키 자리에 비밀키 · 모자란 글 · 틀린 글자: 어디가 왜 틀렸는지 말하되 값은 안 찍는다
  const auto refused = [&](const std::string& text, const std::string& why) {
    const auto said = reason([&] { (void)srf_engine::net::parse_public_key(text, "here"); });
    return said.rfind("here", 0) == 0 && said.find(why) != std::string::npos && (text.empty() || said.find(text) == std::string::npos) && said.find(secret.substr(11, 12)) == std::string::npos;
  };
  CHECK(refused(secret, "a secret key") && refused(" " + secret, "a secret key") && refused("", "0 characters") && refused(open.substr(1), "43 characters") && refused("!" + open.substr(1), "wrong character"));
  fs::permissions(path, fs::perms::group_read, fs::perm_options::add);
  CHECK(reason([&] { (void)srf_engine::net::read_secret_key_file(path); }).find("chmod 600") != std::string::npos);
  const std::string other = (root / "other").string();
  for (const std::string& text : {std::string(), std::string("hunter2hunter2"), open, secret + "\n" + secret}) {
    put(other, text);
    fs::permissions(other, fs::perms::owner_read | fs::perms::owner_write);
    const auto why = reason([&] { (void)srf_engine::net::read_secret_key_file(other); });
    CHECK(!why.empty() && why.find("hunter2") == std::string::npos && why.find(secret.substr(11, 12)) == std::string::npos);
  }
  fs::permissions(path, fs::perms::owner_read | fs::perms::owner_write);
  CHECK(srf_engine::net::secret_key_argument(srf_engine::Args({"--secret-key-file", path})) == secret && srf_engine::net::secret_key_argument(srf_engine::Args(std::vector<std::string>{})).empty());
  // 비밀키의 글을 다른 자리에 적었다: 명령줄에서도 app.yaml 에서도 값은 안 찍는다. 앞글자 없이 값만 적은 것도
  const std::string bare = secret.substr(11);
  const auto hidden = [&](const std::string& why, const std::string& said) { return why.find(said) != std::string::npos && why.find(bare.substr(0, 12)) == std::string::npos && why.find(bare.substr(20, 12)) == std::string::npos; };
  CHECK(hidden(reason([&] { (void)srf_engine::net::secret_key_argument(srf_engine::Args({"--secret-key-file", secret})); }), "takes the path"));
  CHECK(hidden(reason([&] { (void)srf_engine::net::secret_key_argument(srf_engine::Args({"--secret-key-file", bare})); }), "cannot read the secret key file"));
  for (const std::string& key : {secret, bare}) CHECK(srf_engine::Args({"--secret-key=" + key}).unknown() == std::vector<std::string>{"--secret-key"});
  // '=' 를 빼고 옮긴 43 글자: 경로 자리의 값이면 가린다. 보통의 긴 경로는 그대로 나온다
  const std::string cut = bare.substr(0, 43);
  CHECK(hidden(reason([&] { (void)srf_engine::net::secret_key_argument(srf_engine::Args({"--secret-key-file", cut})); }), "cannot read the secret key file"));
  for (const std::string& text : {cut, "package://" + cut}) {
    put(root / "app.yaml", "network:\n  security: true\n  secret_key_file: " + text + "\n");
    CHECK(hidden(reason([&] { srf_engine::net::PeerNetworkOptions options; srf_engine::AppConfig::load((root / "app.yaml").string()).add_network(options); }), "<hidden>"));
  }
  const std::string far = "/home/pi/a/very/long/folder/name/for/the/secrets/of/robots/robot.key";
  CHECK(reason([&] { (void)srf_engine::net::read_secret_key_file(far); }).find(far) != std::string::npos);
  // 도움말에 없는 옵션
  const std::string usage = "usage: x [--server HOST:PORT] [--server-public-key KEY] [--secret-key-file FILE]";
  CHECK(srf_engine::Args({"--server", "a:1", "--key-file=" + bare, "--server-key", "k", "--help", "-v", "word"}).not_in(usage) == std::vector<std::string>({"--key-file", "--server-key"}));
  CHECK(srf_engine::Args({"--server=a:1", "--secret-key-file", "f"}).not_in(usage).empty() && srf_engine::Args({"--public-key", "k"}).not_in(usage).size() == 1);
  for (const std::string& text : {secret, "\"" + secret + "\"", "file://" + secret, "secret_key: " + secret.substr(11)}) {
    put(root / "app.yaml", "network:\n  secret_key_file: " + text + "\n");
    CHECK(hidden(reason([&] { srf_engine::net::PeerNetworkOptions options; srf_engine::AppConfig::load((root / "app.yaml").string()).add_network(options); }), "takes the path"));
  }
  for (const std::string& key : {secret, bare}) {
    for (const auto& [line, said] : std::vector<std::pair<std::string, std::string>>{
             {"secret_key_file: " + key, "secret key file"},          // 경로 자리
             {"secret_key_file: package://" + key + "/a", "package"},  // 모르는 package
             {"secret_key: \"" + key, "not closed"},                    // yaml 의 오류는 줄이나 값을 싣는다
             {"secret_key: [" + key, "missing"},
             {key, "write name: value"},
             {"secret_key :" + key, "write name: value"},
             {"secret_key: " + key, "network.secret_key"},  // 모르는 이름
             {key + ": x", "network."},                       // 이름 자리
             {"apps:\n    " + key + ": pak", "network.apps."}}) {
      put(root / "app.yaml", "network:\n  security: true\n  " + line + "\n");
      const auto why = reason([&] { srf_engine::net::PeerNetworkOptions options; srf_engine::AppConfig::load((root / "app.yaml").string()).add_network(options); });
      CHECK(hidden(why, said));
      if (!hidden(why, said)) std::printf("    not hidden or another error: %s\n", said.c_str());
    }
  }
  for (const char* gone : {"--token", "--token-file", "--peer-token-file"}) CHECK(reason([&] { (void)srf_engine::net::secret_key_argument(srf_engine::Args({gone, "x"})); }).find("is gone") != std::string::npos);
}

// 설정 파일 → 노드 파라미터: 점 이름 · 타입 · extends · 노드가 받는다 (정수는 double 파라미터에 넓혀 받는다)
SRF_TEST(util_load_parameters_feeds_a_node) {
  const auto root = yaml_dir("params");
  put(root / "base.yaml", "matcher:\n  tracking_device: cpu\n  relocalization_device: auto\nresolution: 0.05\nlayers: [0.6, 1.2]\n");
  put(root / "node.yaml", "extends: ./base.yaml\nmatcher:\n  relocalization_device: cuda\nmax_iterations: 30\nscale: 2\nnames: [a, b]\nenabled: true\nskip: null\n");
  const auto params = srf_engine::load_parameters((root / "node.yaml").string());
  CHECK(std::get<std::string>(params.at("matcher.tracking_device")) == "cpu");      // base 에서
  CHECK(std::get<std::string>(params.at("matcher.relocalization_device")) == "cuda");  // 덮음
  CHECK_EQ(std::int64_t{30}, std::get<std::int64_t>(params.at("max_iterations")));
  CHECK_NEAR(0.05, std::get<double>(params.at("resolution")), 1e-12);
  CHECK(std::get<std::vector<double>>(params.at("layers")).size() == 2U);
  CHECK(std::get<std::vector<std::string>>(params.at("names"))[1] == "b");
  CHECK(std::get<bool>(params.at("enabled")));
  CHECK(params.count("skip") == 0U);
  srf_engine::Context context;
  srf_engine::Node node(context, "params_node", params);
  CHECK_NEAR(2.0, node.declare_parameter<double>("scale", 1.0).value(), 1e-12);  // 정수 2 → double
  CHECK_EQ(std::int64_t{30}, node.declare_parameter<std::int64_t>("max_iterations", 10).value());
  CHECK(node.declare_parameter<std::string>("matcher.relocalization_device", "auto").value() == "cuda");
  put(root / "bad.yaml", "mixed: [1, a]\n");
  CHECK_THROWS_AS(srf_engine::load_parameters((root / "bad.yaml").string()), std::runtime_error);
}

SRF_TEST(util_resolve_package_uri) {
  const std::map<std::string, std::string> packages{{"demo", "/opt/demo"}};
  CHECK_EQ(std::string("/opt/demo/meshes/a.stl"), srf_engine::resolve_package_uri(packages, "package://demo/meshes/a.stl").value());
  CHECK_EQ(std::string("/x/b.stl"), srf_engine::resolve_package_uri(packages, "file:///x/b.stl").value());
  CHECK_EQ(std::string("rel/c.stl"), srf_engine::resolve_package_uri(packages, "rel/c.stl").value());
  CHECK(!srf_engine::resolve_package_uri(packages, "package://other/a.stl").has_value());  // 표에 없는 패키지
  CHECK(!srf_engine::resolve_package_uri(packages, "package://demo").has_value());         // 경로 없음
  CHECK(!srf_engine::resolve_package_uri(packages, "package://demo/").has_value());
  srf_engine::Context::Options options;
  options.packages = packages;
  srf_engine::Context context(options);
  CHECK_EQ(std::string("/opt/demo"), context.packages().at("demo"));
}

// 주소 속 열쇠는 보이는 글에 없다: 오류는 서비스 · 액션의 답과 상태 토픽에 실려 붙은 App 모두에게 간다
SRF_TEST(util_http_errors_hide_the_secrets_of_the_address) {
  namespace http = srf_engine::http;
  CHECK_EQ(std::string("http://host:8766/act/m"), http::shown_url("http://user:hunter2@host:8766/act/m?key=K3Y#x"));
  CHECK_EQ(std::string("http://host"), http::shown_url("http://host?key=K3Y"));
  CHECK_EQ(std::string("http://127.0.0.1:8768/detect"), http::shown_url("http://127.0.0.1:8768/detect"));
  CHECK_EQ(std::string("host:1/a"), http::shown_url("user:hunter2@host:1/a?key=K3Y"));
  CHECK_EQ(std::string(), http::shown_url(""));
  for (const char* url : {"https://user:hunter2@host/act?key=K3Y", "user:hunter2@host/act?key=K3Y", "http://user:hunter2@127.0.0.1:1/act?key=K3Y", "http://user:hunter2@127.0.0.1", "http://127.0.0.1:x?key=K3Y", "http://user:hunter2@?key=K3Y"})
    for (const auto& answer : {http::post_json(url, "{}", 1.0), http::get(url, 1.0)}) {
      CHECK(!answer.ok);
      CHECK(!answer.error.empty());
      CHECK(answer.error.find("hunter2") == std::string::npos);
      CHECK(answer.error.find("K3Y") == std::string::npos);
    }
}

// 주소를 통째로 되풀이해 답하는 서버 (302 · 404 의 글): 오류에도, 앞 200 자에서 잘려도 열쇠가 없다. 받은 글 자체는 그대로 준다
SRF_TEST(util_http_errors_hide_the_query_that_a_server_repeats) {
  namespace http = srf_engine::http;
  CHECK_EQ(std::string("no /a?…, nor …"), http::without_query("no /a?key=K3Y, nor key=K3Y", "http://h/a?key=K3Y#x"));
  CHECK_EQ(std::string("as it is"), http::without_query("as it is", "http://h/a"));
  CHECK_EQ(std::string("as it is"), http::without_query("as it is", "http://h/a?"));
  const int door = socket(AF_INET, SOCK_STREAM, 0);
  sockaddr_in address{};
  address.sin_family = AF_INET, address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  socklen_t size = sizeof(address);
  CHECK(bind(door, reinterpret_cast<sockaddr*>(&address), size) == 0 && listen(door, 4) == 0 && getsockname(door, reinterpret_cast<sockaddr*>(&address), &size) == 0);
  const std::string text = std::string(190, '.') + "/act?key=K3Y-hunter2";
  std::thread server([&] {
    for (int i = 0; i < 2; ++i) {
      const int guest = accept(door, nullptr, nullptr);
      char request[4096];
      (void)recv(guest, request, sizeof(request), 0);
      const std::string answer = "HTTP/1.1 302 Found\r\nContent-Length: " + std::to_string(text.size()) + "\r\nConnection: close\r\n\r\n" + text;
      (void)send(guest, answer.data(), answer.size(), MSG_NOSIGNAL);
      close(guest);
    }
  });
  const std::string url = "http://127.0.0.1:" + std::to_string(ntohs(address.sin_port)) + "/act?key=K3Y-hunter2";
  for (const auto& answer : {http::get(url, 5.0), http::post_json(url, "{}", 5.0)}) {
    CHECK_EQ(302, answer.status);
    CHECK_EQ(text, answer.body);
    CHECK(answer.error.find("K3") == std::string::npos && answer.error.find("key=") == std::string::npos);
  }
  server.join();
  close(door);
}
