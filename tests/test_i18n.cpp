#include <cstdlib>
#include <string>
#include <thread>

#include "srf_engine/context.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/util/i18n.hpp"
#include "srf_engine/util/yaml.hpp"
#include "test_framework.hpp"

using namespace srf_engine;
using i18n::Language;

namespace {

const bool kTable = i18n::add_table("ko", R"({
  "Paused": "멈춤", "Resume": "다시 시작", "playback|Resume": "이어서 재생",
  "%d of %s": "%2$s 가운데 %1$d", "battery %.1f V": "배터리 %.1f V", "bad %d": "틀린 %s", "cannot open: %s": "열 수 없다: %s"})");

struct Korean {  // 다른 시험은 영어로 돈다
  Korean() { i18n::set_language(Language::Korean); }
  ~Korean() { i18n::set_language(Language::English); }
};

}  // namespace

SRF_TEST(i18n_translates_and_falls_back_to_english) {
  CHECK(kTable);
  CHECK_EQ(std::string("Paused"), std::string(i18n::tr("Paused")));
  const Korean korean;
  CHECK_EQ(std::string("멈춤"), std::string(i18n::tr("Paused")));
  CHECK_EQ(std::string("다시 시작"), std::string(i18n::tr("Resume")));
  CHECK_EQ(std::string("이어서 재생"), std::string(i18n::tr("Resume", "playback")));
  CHECK_EQ(std::string("멈춤"), std::string(i18n::tr("Paused", "nowhere")));
  CHECK_EQ(std::string("not in the table"), std::string(i18n::tr("not in the table")));
  CHECK_EQ(std::string("bad %d"), std::string(i18n::tr("bad %d")));  // 자리표가 다른 번역은 쓰지 않는다
  char text[64];
  std::snprintf(text, sizeof(text), i18n::tr("%d of %s"), 3, "seven");
  CHECK_EQ(std::string("seven 가운데 3"), std::string(text));
  CHECK(i18n::table_json(Language::Korean).find("멈춤") != std::string::npos);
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
    const i18n::InLanguage here(i18n::Language::Korean);
    CHECK_EQ(std::string("멈춤"), std::string(i18n::tr("Paused")));
    std::string other;
    std::thread([&] { other = i18n::tr("Paused"); }).join();
    CHECK_EQ(std::string("Paused"), other);
  }
  CHECK_EQ(std::string("Paused"), std::string(i18n::tr("Paused")));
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
  CHECK(i18n::choose_language() == Language::Korean);
  CHECK(i18n::choose_language("en") == Language::English);
  CHECK(i18n::choose_language("", "en") == Language::English);
  CHECK(i18n::choose_language("ko", "en") == Language::Korean);
  set("", "en_US.UTF-8", "ko_KR.UTF-8");
  CHECK(i18n::choose_language() == Language::English);
  set("C", "ko_KR", "ko_KR");
  CHECK(i18n::choose_language() == Language::English);
  set("", "", "");  // systemd 의 로봇
  CHECK(i18n::choose_language() == Language::English);
  CHECK_THROWS_AS(i18n::choose_language("fr"), std::invalid_argument);
  set(all.c_str(), messages.c_str(), lang.c_str());
}

// 밖으로 나가는 글 (rosout · what()) 은 영어, 화면의 글만 한국어
SRF_TEST(i18n_errors_and_rosout_stay_english) {
  const Korean korean;
  const i18n::Error error("cannot open: %s", "/a");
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
    throw i18n::ErrorOf<std::invalid_argument>("cannot open: %s", "/b");  // 던진 타입으로 잡힌다
  } catch (const std::invalid_argument& wrong) {
    CHECK_EQ(std::string("cannot open: /b"), std::string(wrong.what()));
    CHECK_EQ(std::string("열 수 없다: /b"), i18n::local_message(wrong));
  }

  std::string rosout;
  NodeLogger logger("robot", [&](const msgs::Log& log) { rosout = log.msg; }, [] { return 0.0; }, [] { return LogLevel::Info; });
  logger.info("battery %.1f V", 11.5);
  CHECK_EQ(std::string("battery 11.5 V"), rosout);
}
