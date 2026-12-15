#include <filesystem>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "srf_engine/util/args.hpp"
#include "srf_engine/util/base64.hpp"
#include "srf_engine/util/hash.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_engine/util/strings.hpp"
#include "srf_engine/util/yaml.hpp"
#include "srf_engine/math.hpp"
#include "test_framework.hpp"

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
