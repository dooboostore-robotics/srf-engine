#pragma once

#include <exception>
#include <stdexcept>
#include <string>
#include <utility>

#include "srf_engine/util/i18n/local_text.hpp"
#include "srf_engine/util/i18n/text.hpp"

namespace srf_engine::i18n {

template <class Base>
class ErrorOf : public Base, public LocalText {
 public:
  explicit ErrorOf(Both text) : Base(std::string()), LocalText(std::move(text)) {}
  template <class... Values>
  explicit ErrorOf(const char* key, const Values&... values) : ErrorOf(both(key, values...)) {}
  [[nodiscard]] const char* what() const noexcept override { return text_.english.c_str(); }
};

using Error = ErrorOf<std::runtime_error>;
[[nodiscard]] std::string local_message(const std::exception& error);

}  // namespace srf_engine::i18n
