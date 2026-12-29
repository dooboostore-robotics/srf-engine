#include "srf_engine/topic/subscription_stats.hpp"

#include <string>

#include "srf_engine/util/i18n/text.hpp"

namespace srf_engine {

std::string to_string(const SubscriptionStats& stats) {
  std::string out = i18n::text("srf-engine.topic.received_dropped", stats.received, stats.dropped + stats.expired);
  if (stats.expired > 0) out += i18n::text("srf-engine.topic.late", stats.expired);
  if (stats.age_unknown) out += i18n::tr("srf-engine.topic.age_unknown_the_clocks_could");
  else if (stats.age >= 1.0) out += i18n::text("srf-engine.topic.age_s", stats.age);
  else if (stats.age >= 0.0) out += i18n::text("srf-engine.topic.age_ms", stats.age < 0.01 ? 1 : 0, stats.age * 1e3);
  if (stats.deadline > 0.0) out += i18n::text("srf-engine.topic.deadline_missed", stats.deadline_missed) + (stats.late ? i18n::tr("srf-engine.topic.nothing_comes_now") : "");
  if (stats.incompatible > 0) out += i18n::text("srf-engine.topic.not_connected_the_deadline_does", stats.incompatible);
  return out;
}

}  // namespace srf_engine
