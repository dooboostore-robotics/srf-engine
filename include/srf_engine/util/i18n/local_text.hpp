#pragma once

#include <string>
#include <utility>

#include "srf_engine/util/i18n/text.hpp"

namespace srf_engine::i18n {

class LocalText {
 public:
  virtual ~LocalText() = default;
  [[nodiscard]] const std::string& local() const { return text_.local; }

 protected:
  explicit LocalText(Both text) : text_(std::move(text)) {}
  Both text_;
};

}  // namespace srf_engine::i18n
