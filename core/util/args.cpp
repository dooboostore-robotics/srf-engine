#include "srf/util/args.hpp"

#include "srf/util/strings.hpp"

#include <stdexcept>
#include <utility>

namespace srf {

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

std::string Args::get(std::string_view name, const std::string& fallback) const { return value(name).value_or(fallback); }

namespace {
template <class T, class Parse>
T number(std::string_view name, const std::optional<std::string>& text, T fallback, Parse parse) {
  if (!text) return fallback;
  const auto value = parse(*text);
  if (!value) throw std::invalid_argument(std::string(name) + " 값이 숫자가 아니다: " + *text);
  return static_cast<T>(*value);
}
}  // namespace

int Args::get(std::string_view name, int fallback) const {
  return number<int>(name, value(name), fallback, srf::strings::to_int);
}

std::uint32_t Args::get(std::string_view name, std::uint32_t fallback) const {
  return number<std::uint32_t>(name, value(name), fallback, [](std::string_view t) {
    const auto v = srf::strings::to_int(t);
    return v && *v >= 0 ? v : std::nullopt;
  });
}

double Args::get(std::string_view name, double fallback) const {
  return number<double>(name, value(name), fallback, srf::strings::to_double);
}

bool Args::help() const { return flag("-h") || flag("--help"); }

std::vector<std::string> Args::positional() const {
  std::vector<std::string> out;
  for (std::size_t i = 0; i < args_.size(); ++i) {
    const std::string& arg = args_[i];
    if (arg.size() > 1 && arg[0] == '-') {
      const bool is_flag = flags_.count(arg) != 0 || arg.find('=') != std::string::npos;
      if (!is_flag && i + 1 < args_.size()) ++i;  // 옵션의 값
      continue;
    }
    out.push_back(arg);
  }
  return out;
}

std::vector<std::string> Args::unknown() const {
  std::vector<std::string> out;
  for (std::size_t i = 0; i < args_.size(); ++i)
    if (used_.count(i) == 0 && args_[i].size() > 1 && args_[i][0] == '-') out.push_back(args_[i]);
  return out;
}

}  // namespace srf
