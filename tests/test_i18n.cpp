#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <random>
#include <string>
#include <thread>

#include "srf_engine/app_config.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/util/i18n/in_language.hpp"
#include "srf_engine/util/i18n/table.hpp"
#include "srf_engine/util/yaml.hpp"
#include "test_framework.hpp"

using namespace srf_engine;

namespace {

const bool kTable = i18n::add_file("test", "default.yaml", R"(
translation:
  "test.paused": "Paused"
  "test.not_translated": "Only in English"
  "test.count": "%d of %s"
  "test.changed": "the library"
  "test.bad": "bad %d"
  "test.cannot_open": "cannot open: %s"
)") && i18n::add_file("test", "ko.yaml", R"(
extends: ./default.yaml
translation:
  "test.paused": "멈춤"
  "test.count": "%2$s 가운데 %1$d"
  "test.bad": "틀린 %s"
  "test.cannot_open": "열 수 없다: %s"
)") && i18n::add_file("test", "ja.yaml", "extends: ./default.yaml\ntranslation:\n  \"test.paused\": \"停止\"\n");

struct Korean {  // 다른 시험은 영어로 돈다
  Korean() { i18n::set_language("ko"); }
  ~Korean() { i18n::set_language("en"); }
};

}  // namespace

SRF_TEST(i18n_reads_a_folder_while_it_runs) {
  const auto folder = std::filesystem::temp_directory_path() / ("srf_i18n_" + std::to_string(std::random_device{}()));
  std::filesystem::create_directories(folder / "viz");
  std::ofstream(folder / "default.yaml") << "translation:\n  \"folder.hello\": \"Hello\"\n  \"test.changed\": \"the project\"\n";
  std::ofstream(folder / "ko.yaml") << "extends: ./default.yaml\ntranslation:\n  \"folder.hello\": \"안녕\"\n";
  const Korean korean;
  const char* before = i18n::tr("test.paused");
  CHECK_EQ(std::string("folder.hello"), std::string(i18n::tr("folder.hello")));
  i18n::add_folder((folder / "viz/../").string());  // as a plugin gives it
  i18n::add_folder(folder.string());                // the same one
  CHECK_EQ(std::string("안녕"), std::string(i18n::tr("folder.hello")));  // still in the language that was chosen
  CHECK_EQ(std::string("안녕"), std::string(i18n::tr("Hello")));
  CHECK_EQ(std::string("멈춤"), std::string(before));  // what it gave before is still good
  CHECK_EQ(std::string("the project"), std::string(i18n::tr("test.changed")));  // what comes later wins
  i18n::add_folder((folder / "viz").string());  // no default.yaml: it says so and goes on
  CHECK_EQ(std::string("안녕"), std::string(i18n::tr("folder.hello")));
  std::ofstream(folder / "app.yaml") << "lang: ./\n";
  CHECK_EQ(folder.lexically_normal().string() + "/", AppConfig::load((folder / "app.yaml").string()).lang());
  CHECK_EQ(std::string(), AppConfig().lang());
  std::filesystem::remove_all(folder);
}

SRF_TEST(i18n_translates_and_falls_back_to_english) {
  CHECK(kTable);
  CHECK_EQ(std::string("Paused"), std::string(i18n::tr("test.paused")));
  CHECK_EQ(std::string("3 of seven"), i18n::text("test.count", 3, "seven"));
  {
    const i18n::InLanguage japanese("ja");  // 파일을 하나 더 두면 언어가 하나 는다
    CHECK_EQ(std::string("停止"), std::string(i18n::tr("test.paused")));
    CHECK_EQ(std::string("Only in English"), std::string(i18n::tr("test.not_translated")));
  }
  const Korean korean;
  CHECK_EQ(std::string("ko"), i18n::language());
  CHECK_EQ(std::string("멈춤"), std::string(i18n::tr("test.paused")));
  CHECK_EQ(std::string("Only in English"), std::string(i18n::tr("test.not_translated")));
  CHECK_EQ(std::string("Paused"), std::string(i18n::english("test.paused")));  // 보내는 글
  CHECK_EQ(std::string("멈춤"), std::string(i18n::tr("Paused")));             // 받은 글
  CHECK_EQ(std::string("test.no_such_key"), std::string(i18n::tr("test.no_such_key")));
  CHECK_EQ(std::string("bad 7"), i18n::text("test.bad", 7));  // 자리표가 다른 번역은 쓰지 않는다
  CHECK_EQ(std::string("seven 가운데 3"), i18n::text("test.count", 3, std::string("seven")));
  CHECK(i18n::table_json("ko").find(R"("test.paused":"멈춤")") != std::string::npos);
  CHECK(i18n::table_json("ko").find(R"("test.not_translated":"Only in English")") != std::string::npos);
  CHECK(i18n::table_json("en").find(R"("test.paused":"Paused")") != std::string::npos);
}

// 값의 타입은 넘긴 것을 따른다: 글의 %d · %zu 가 틀려도 메모리를 잘못 읽지 않는다
SRF_TEST(i18n_fills_in_the_values) {
  enum class Color : std::uint8_t { Red = 3 };
  CHECK_EQ(std::string("7 -7 18446744073709551615 3 1"), i18n::fill("%d %d %zu %d %d", {7, -7LL, std::size_t(-1), Color::Red, true}));
  CHECK_EQ(std::string("ffffffff 1F"), i18n::fill("%x %X", {-1, std::uint8_t{31}}));
  CHECK_EQ(std::string("[ 1.50] [+2] 100% [3.0]"), i18n::fill("[%5.2f] [%+d] 100%% [%.1f]", {1.5F, 2, 3}));
  CHECK_EQ(std::string("1.2 ms"), i18n::fill("%.*f ms", {1, 1.234}));
  CHECK_EQ(std::string("ab  |   c|x"), i18n::fill("%-4s|%4s|%c", {"ab", std::string("c"), 'x'}));
  CHECK_EQ(std::string("text 5 0.25"), i18n::fill("%d %s %s", {"text", 5, 0.25}));
  CHECK_EQ(std::string("one %s 50% off"), i18n::fill("%s %s 50% off", {"one"}));  // 모자란 값과 혼자인 % 는 그대로
  CHECK_EQ(std::string("%1 s"), i18n::fill("%1 s", {}));                              // Qt 의 것
  CHECK_EQ(std::string("(null)"), i18n::fill("%s", {static_cast<const char*>(nullptr)}));
}

SRF_TEST(i18n_received_text_is_translated_piece_by_piece) {
  CHECK_EQ(std::string("Paused: arm (Only in English)"), i18n::received("Paused: arm (Only in English)"));
  const Korean korean;
  CHECK_EQ(std::string("멈춤"), i18n::received("Paused"));
  CHECK_EQ(std::string("멈춤: 팔 → 멈춤 (멈춤: 3.0)\nPaused by hand"), i18n::received("Paused: 팔 → Paused (Paused: 3.0)\nPaused by hand"));
  CHECK_EQ(std::string(), i18n::received(""));
}

SRF_TEST(i18n_placeholders) {
  CHECK(i18n::same_placeholders("%d of %s", "%2$s / %1$d"));
  CHECK(i18n::same_placeholders("100%% %-8.2f", "%.1f 100%%"));
  CHECK(!i18n::same_placeholders("%d", "%s"));
  CHECK(i18n::same_placeholders("%1 s ago: %2.", "%2. %1초 전"));  // Qt 의 것
  CHECK(!i18n::same_placeholders("%1 s", "%2초"));
  CHECK(!i18n::same_placeholders("%5.1f", "%5.1d"));
  CHECK(!i18n::same_placeholders("%d", "%zu"));
  CHECK(!i18n::same_placeholders("%s", ""));
  CHECK(!i18n::same_placeholders("%*d", "%d"));
  CHECK(!i18n::same_placeholders("50% off", "50%% off"));
}

SRF_TEST(i18n_in_language_covers_only_its_thread) {
  {
    const i18n::InLanguage here("ko");
    CHECK_EQ(std::string("멈춤"), std::string(i18n::tr("test.paused")));
    std::string other;
    std::thread([&] { other = i18n::tr("test.paused"); }).join();
    CHECK_EQ(std::string("Paused"), other);
  }
  CHECK_EQ(std::string("Paused"), std::string(i18n::tr("test.paused")));
}

SRF_TEST(i18n_chooses_the_language) {
  const auto set = [](const char* all, const char* messages, const char* lang) {
    ::setenv("LC_ALL", all, 1);
    ::setenv("LC_MESSAGES", messages, 1);
    ::setenv("LANG", lang, 1);
  };
  const auto kept = [](const char* name) { const char* value = std::getenv(name); return std::string(value == nullptr ? "" : value); };
  const std::string all = kept("LC_ALL"), messages = kept("LC_MESSAGES"), lang = kept("LANG");
  set("", "", "ko_KR.UTF-8");
  CHECK(i18n::choose_language() == "ko");
  CHECK(i18n::choose_language("en") == "en");
  CHECK(i18n::choose_language("", "en") == "en");
  CHECK(i18n::choose_language("ko", "en") == "ko");
  set("", "en_US.UTF-8", "ko_KR.UTF-8");
  CHECK(i18n::choose_language() == "en");
  set("C", "ko_KR", "ko_KR");
  CHECK(i18n::choose_language() == "C");  // no texts of it: English
  set("", "", "");  // systemd 의 로봇
  CHECK(i18n::choose_language() == "en");
  set("", "", "ja_JP.UTF-8");
  CHECK(i18n::choose_language() == "ja");
  set("", "", "fr_FR.UTF-8");
  CHECK(i18n::choose_language() == "fr");
  i18n::set_language("fr");  // nobody has it
  CHECK_EQ(std::string("en"), i18n::language());
  CHECK_EQ(std::string("Paused"), std::string(i18n::tr("test.paused")));
  const auto folder = std::filesystem::temp_directory_path() / ("srf_i18n_" + std::to_string(std::random_device{}()));
  std::filesystem::create_directories(folder);
  std::ofstream(folder / "default.yaml") << "translation:\n  \"folder.yes\": \"Yes\"\n";
  std::ofstream(folder / "fr.yaml") << "extends: ./default.yaml\ntranslation:\n  \"folder.yes\": \"Oui\"\n";
  i18n::add_folder(folder.string());  // the project brings it
  CHECK_EQ(std::string("Oui"), std::string(i18n::tr("folder.yes")));
  CHECK_EQ(std::string("Paused"), std::string(i18n::tr("test.paused")));
  i18n::set_language("en");
  std::filesystem::remove_all(folder);
  set(all.c_str(), messages.c_str(), lang.c_str());
}

// 밖으로 나가는 글 (rosout · what()) 은 영어, 화면의 글만 한국어
SRF_TEST(i18n_errors_and_rosout_stay_english) {
  const Korean korean;
  const i18n::Error error("test.cannot_open", "/a");
  CHECK_EQ(std::string("cannot open: /a"), std::string(error.what()));
  CHECK_EQ(std::string("열 수 없다: /a"), i18n::local_message(error));
  CHECK_EQ(std::string("other"), i18n::local_message(std::runtime_error("other")));
  const auto message = [](const char* yaml) -> std::string {
    try {
      (void)srf_engine::yaml::parse(yaml);
    } catch (const std::exception& wrong) {
      return std::string(wrong.what()) + " / " + i18n::local_message(wrong);
    }
    return "";
  };
  CHECK_EQ(std::string("yaml line 2: the same key twice: a / yaml 2번째 줄: 같은 키가 두 번 있다: a"), message("a: 1\na: 2\n"));
  try {
    throw i18n::ErrorOf<std::invalid_argument>("test.cannot_open", "/b");  // 던진 타입으로 잡힌다
  } catch (const std::invalid_argument& wrong) {
    CHECK_EQ(std::string("cannot open: /b"), std::string(wrong.what()));
    CHECK_EQ(std::string("열 수 없다: /b"), i18n::local_message(wrong));
  }

  std::string rosout;
  NodeLogger logger("robot", [&](const msgs::Log& log) { rosout = log.msg; }, [] { return 0.0; }, [] { return LogLevel::Info; });
  logger.info("battery %.1f V", 11.5);
  CHECK_EQ(std::string("battery 11.5 V"), rosout);
}
