#pragma once

#include "srf_engine/util/i18n/language.hpp"

namespace srf_engine::i18n {

// 사는 동안 이 스레드의 글만 그 언어로: 웹 게이트웨이가 브라우저의 언어로 답할 때
class InLanguage {
 public:
  explicit InLanguage(const Language& language);
  ~InLanguage();
  InLanguage(const InLanguage&) = delete;
  InLanguage& operator=(const InLanguage&) = delete;
};

}  // namespace srf_engine::i18n
