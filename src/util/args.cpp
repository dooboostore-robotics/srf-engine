#include "srf_engine/util/args.hpp"
#include "srf_engine/util/i18n/error.hpp"

#include "srf_engine/util/strings.hpp"

#include <cctype>
#include <stdexcept>
#include <utility>

namespace srf_engine {

Args::Args(int argc, const char* const* argv, std::set<std::string> flags) : flags_(std::move(flags)) {
  program_ = argc > 0 && argv[0] != nullptr ? argv[0] : "";
  for (int i = 1; i < argc; ++i) args_.emplace_back(argv[i]);
}

Args::Args(std::vector<std::string> args, std::set<std::string> flags, std::string program)
    : program_(std::move(program)), args_(std::move(args)), flags_(std::move(flags)) {}

bool Args::flag(std::string_view name) const {
  for (std::size_t i = 0; i < args_.size(); ++i) {
    if (args_[i] == name) {
      used_.insert(i);
      flags_used_.insert(i);
      return true;
    }
  }
  return false;
}

std::optional<std::string> Args::value(std::string_view name) const {
  for (std::size_t i = 0; i < args_.size(); ++i) {
    const std::string& arg = args_[i];
    if (arg == name && i + 1 < args_.size()) {
      used_.insert(i);
      used_.insert(i + 1);
      return args_[i + 1];
    }
    if (arg.size() > name.size() && arg.compare(0, name.size(), name) == 0 && arg[name.size()] == '=') {
      used_.insert(i);
      return arg.substr(name.size() + 1);
    }
  }
  return std::nullopt;
}

std::vector<std::string> Args::values(std::string_view name) const {
  std::vector<std::string> out;
  for (std::size_t i = 0; i < args_.size(); ++i) {
    const std::string& arg = args_[i];
    if (arg == name && i + 1 < args_.size()) {
      used_.insert(i);
      used_.insert(++i);
      out.push_back(args_[i]);
    } else if (arg.size() > name.size() && arg.compare(0, name.size(), name) == 0 && arg[name.size()] == '=') {
      used_.insert(i);
      out.push_back(arg.substr(name.size() + 1));
    }
  }
  return out;
}

std::string Args::get(std::string_view name, const std::string& fallback) const { return value(name).value_or(fallback); }

namespace {
template <class T, class Parse>
T number(std::string_view name, const std::optional<std::string>& text, T fallback, Parse parse) {
  if (!text) return fallback;
  const auto value = parse(*text);
  if (!value) throw i18n::ErrorOf<std::invalid_argument>("srf-engine.args.takes_a_number_got", std::string(name).c_str(), text->c_str());
  return static_cast<T>(*value);
}
}  // namespace

int Args::get(std::string_view name, int fallback) const {
  return number<int>(name, value(name), fallback, srf_engine::strings::to_int);
}

std::uint32_t Args::get(std::string_view name, std::uint32_t fallback) const {
  return number<std::uint32_t>(name, value(name), fallback, [](std::string_view t) {
    const auto v = srf_engine::strings::to_int(t);
    return v && *v >= 0 ? v : std::nullopt;
  });
}

double Args::get(std::string_view name, double fallback) const {
  return number<double>(name, value(name), fallback, srf_engine::strings::to_double);
}

std::optional<std::vector<double>> Args::numbers(std::string_view name, char sep) const {
  const auto text = value(name);
  if (!text) return std::nullopt;
  std::vector<double> out;
  for (const auto& part : srf_engine::strings::split(*text, sep)) {
    const auto number = srf_engine::strings::to_double(part);
    if (!number) throw i18n::ErrorOf<std::invalid_argument>("srf-engine.args.takes_a_list_of_numbers", std::string(name).c_str(), text->c_str());
    out.push_back(*number);
  }
  return out;
}

bool Args::help() const { return flag("-h") || flag("--help"); }

std::vector<std::string> Args::positional() const {
  std::vector<std::string> out;
  for (std::size_t i = 0; i < args_.size(); ++i) {
    const std::string& arg = args_[i];
    if (arg.size() > 1 && arg[0] == '-') {
      const bool is_flag = flags_.count(arg) != 0 || flags_used_.count(i) != 0 || arg.find('=') != std::string::npos;
      // 다음 인자가 또 다른 옵션이면 값이 아니다 (음수는 값)
      const bool next_is_option = i + 1 < args_.size() && args_[i + 1].size() > 1 && args_[i + 1][0] == '-' &&
                                  !srf_engine::strings::to_double(args_[i + 1]).has_value();
      if (!is_flag && !next_is_option && i + 1 < args_.size()) ++i;  // 옵션의 값
      continue;
    }
    out.push_back(arg);
  }
  return out;
}

std::vector<std::string> Args::not_in(std::string_view usage) const {
  const auto listed = [usage](std::string_view name) {
    for (auto at = usage.find(name); at != std::string_view::npos; at = usage.find(name, at + 1)) {
      const char next = at + name.size() < usage.size() ? usage[at + name.size()] : ' ', before = at > 0 ? usage[at - 1] : ' ';
      if (next != '-' && !std::isalnum(static_cast<unsigned char>(next)) && before != '-') return true;  // "--server" 는 "--server-public-key" 가 아니다
    }
    return false;
  };
  std::vector<std::string> out;
  for (const auto& arg : args_)
    if (const auto name = arg.substr(0, arg.find('=')); name.size() > 2 && name.starts_with("--") && name != "--help" && !listed(name)) out.push_back(name);
  return out;
}

std::vector<std::string> Args::unknown() const {
  std::vector<std::string> out;
  for (std::size_t i = 0; i < args_.size(); ++i)
    if (used_.count(i) == 0 && args_[i].size() > 1 && args_[i][0] == '-') out.push_back(args_[i].substr(0, args_[i].find('=')));  // 값은 뺀다: 비밀을 적었을 수 있다
  return out;
}

}  // namespace srf_engine
