#include <filesystem>
#include <fstream>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "srf_engine/app_config.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_engine/util/base64.hpp"
#include "srf_engine/util/hash.hpp"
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
  put(dir / "base" / "mid.yaml", "extends: root.yaml\nb: 2\nnested: {y: 20}\n");  // root 는 mid 기준 상대 경로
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

SRF_TEST(util_yaml_extends_list_and_cycle) {
  const auto dir = yaml_dir("list");
  put(dir / "a.yaml", "v: a\nonly_a: 1\n");
  put(dir / "b.yaml", "v: b\nonly_b: 2\n");
  put(dir / "c.yaml", "extends: [a.yaml, b.yaml]\nown: 3\n");
  const auto doc = srf_engine::yaml::load((dir / "c.yaml").string());
  CHECK_EQ(std::string("b"), doc["v"].as_string());  // 뒤 부모가 이긴다
  CHECK_EQ(1, doc["only_a"].as_int());
  CHECK_EQ(2, doc["only_b"].as_int());
  CHECK_EQ(3, doc["own"].as_int());
  put(dir / "x.yaml", "extends: y.yaml\n");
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
  put(root / "robot" / "configs" / "app.yaml", "configs:\n  camera: camera.yaml\n  broken: missing.yaml\npackages:\n  demo: ../desc\n  abs: /opt/abs\n");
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
  CHECK(!srf_engine::AppConfig().config("camera").has_value());    // 빈 설정
  CHECK_THROWS_AS(srf_engine::AppConfig::load((root / "nothing.yaml").string()), std::runtime_error);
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
  const std::string mine = srf_engine::net::create_key_file(own.string());
  const auto app = load("network:\n  key_file: ../secrets/own.key\n  encrypt: false\n  clients:\n    - {name: pc, public_key: \"" + pc + "\"}\n    - name: \"/robot.*/\"\n      public_key:\n        - " + viz + "\n        - \"" + pc + "\"\n  servers:\n    - {host: 10.0.0.2, port: 9100, public_key: \"" + viz + "\"}\n    - host: 10.0.0.3\n  apps:\n    pak: " + viz + "\n    \"#e2a643\": " + pc + "\n");
  srf_engine::net::PeerNetworkOptions options;
  app.add_network(options);
  CHECK(srf_engine::net::public_key_of(options.secret_key) == mine && !options.encrypt);
  CHECK(options.clients.size() == 2 && options.clients.at(0).names == std::vector<std::string>{"pc"} && options.clients.at(0).public_keys == std::vector<std::string>{pc});  // 적은 순서대로
  CHECK(options.clients.at(1).names == std::vector<std::string>{"/robot.*/"} && options.clients.at(1).public_keys == (std::vector<std::string>{viz, pc}));
  CHECK(options.servers.size() == 2 && options.servers.at(0).address == "10.0.0.2:9100" && options.servers.at(0).public_key == viz);
  CHECK(options.servers.at(1).address == "10.0.0.3:9000" && options.servers.at(1).public_key.empty());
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
  // 보안을 끄고 켜도 적어 둔 것은 남는다. 끄면 열쇠 파일은 읽지 않고, 명령줄이 파일보다 먼저다
  const std::string listed = "\n  key_file: ../secrets/own.key\n  clients: [{name: pc, public_key: \"" + pc + "\"}]\n";
  const auto with = [&](const std::string& security, std::optional<bool> typed_security = {}) {
    srf_engine::net::PeerNetworkOptions out;
    load("network:" + security + listed).add_network(out, typed_security);
    return out;
  };
  for (const auto& [text, said, on] : std::vector<std::tuple<std::string, std::optional<bool>, bool>>{{"\n  security: true", {}, true}, {"\n  security: false", {}, false}, {"\n  security: false", true, true}, {"\n  security: true", false, false}, {"", false, false}}) {
    const auto got = with(text, said);
    CHECK(got.security == on && got.clients.size() == 1 && got.secret_key.empty() != on);
  }
  for (const std::string& line : std::vector<std::string>{"clients: []", "encrypt: true", "key_file: ../secrets/own.key", "apps: {pak: \"" + viz + "\"}"}) {  // 적혀 있으면 값이 비었어도 뜨지 않는다. false 를 적으면 뜬다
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
  const std::string secret = secret_key("pc"), part = secret.substr(15, 12);
  for (const std::string& text : std::vector<std::string>{std::string("token: ") + part, std::string("token_file: ") + part, std::string("client:\n    - {name: pc}"), std::string("clients:"), std::string("security: maybe"), std::string("clients: {pc: ") + part + "}",
                                  std::string("clients:\n    - {name: pc}"), "clients:\n    - {public_key: \"" + pc + "\"}", "clients:\n    - {name: pc, token_file: " + part + "}", "clients:\n    - {name: pc, public_key: " + part + "}",
                                  "clients:\n    - {name: pc, public_key: \"" + secret + "\"}", std::string("clients:\n    - {name: pc, public_key: []}"), std::string("servers:\n    - {host: a, public_keys: x}"), std::string("servers:\n    - {host: a, public_key: }"),
                                  "servers:\n    - {host: a, token: " + part + "}", std::string("servers:\n    - {port: 9100}"), std::string("apps:\n    #e2a643: x"), "apps:\n    pak: " + part, "key_file: ../secrets/missing", std::string("encrypt: maybe")}) {
    const auto why = reason("network:\n  " + text + "\n");
    if (why.empty()) std::printf("받아들였다: %s\n", text.substr(0, 40).c_str());
    CHECK(!why.empty() && why.find(part) == std::string::npos);
  }
  CHECK_THROWS_AS(load("network: [a]\n"), std::runtime_error);
}

SRF_TEST(util_key_files_are_private_and_never_overwritten) {
  namespace fs = std::filesystem;
  const auto root = yaml_dir("key_files");
  fs::create_directories(root);
  const std::string path = (root / "pc.key").string();
  const std::string open = srf_engine::net::create_key_file(path);
  CHECK(open.rfind("srf-key:", 0) == 0 && open.size() == 52);
  CHECK((fs::status(path).permissions() & fs::perms::mask) == (fs::perms::owner_read | fs::perms::owner_write));
  const std::string secret = srf_engine::net::read_key_file(path);
  CHECK(srf_engine::net::public_key_of(secret) == open);
  const auto reason = [](const std::function<void()>& run) -> std::string {
    try {
      run();
      return {};
    } catch (const std::exception& error) {
      return error.what();
    }
  };
  CHECK(reason([&] { (void)srf_engine::net::create_key_file(path); }).find("already exists") != std::string::npos);
  CHECK(srf_engine::net::read_key_file(path) == secret);
  fs::permissions(path, fs::perms::group_read, fs::perm_options::add);
  CHECK(reason([&] { (void)srf_engine::net::read_key_file(path); }).find("chmod 600") != std::string::npos);
  const std::string other = (root / "other").string();
  for (const std::string& text : {std::string(), std::string("hunter2hunter2"), open, secret + "\n" + secret}) {
    put(other, text);
    fs::permissions(other, fs::perms::owner_read | fs::perms::owner_write);
    const auto why = reason([&] { (void)srf_engine::net::read_key_file(other); });
    CHECK(!why.empty() && why.find("hunter2") == std::string::npos && why.find(secret.substr(15, 12)) == std::string::npos);
  }
  fs::permissions(path, fs::perms::owner_read | fs::perms::owner_write);
  CHECK(srf_engine::net::key_argument(srf_engine::Args({"--key-file", path})) == secret && srf_engine::net::key_argument(srf_engine::Args(std::vector<std::string>{})).empty());
  for (const char* gone : {"--token", "--token-file", "--peer-token-file"}) CHECK(reason([&] { (void)srf_engine::net::key_argument(srf_engine::Args({gone, "x"})); }).find("is gone") != std::string::npos);
}

// 설정 파일 → 노드 파라미터: 점 이름 · 타입 · extends · 노드가 받는다 (정수는 double 파라미터에 넓혀 받는다)
SRF_TEST(util_load_parameters_feeds_a_node) {
  const auto root = yaml_dir("params");
  put(root / "base.yaml", "matcher:\n  tracking_device: cpu\n  relocalization_device: auto\nresolution: 0.05\nlayers: [0.6, 1.2]\n");
  put(root / "node.yaml", "extends: base.yaml\nmatcher:\n  relocalization_device: cuda\nmax_iterations: 30\nscale: 2\nnames: [a, b]\nenabled: true\nskip: null\n");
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
