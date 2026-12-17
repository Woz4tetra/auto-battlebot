#include "health/config.hpp"

#include <string>

#include "config/config_parser.hpp"
#include "health/performance_monitor_config.hpp"

namespace auto_battlebot {
namespace {

std::string link_names() {
    std::string names;
    for (const LinkSpec &spec : kLinkSpecs) {
        names += (names.empty() ? "" : ", ") + link_name(spec.link);
    }
    return names;
}

const LinkSpec *find_link(std::string_view name) {
    for (const LinkSpec &spec : kLinkSpecs) {
        if (link_name(spec.link) == name) return &spec;
    }
    return nullptr;
}

void parse_link_limits(const toml::table &links, std::array<LinkLimits, kMonitorLinkCount> &out) {
    for (const auto &[key, value] : links) {
        const std::string name(key.str());
        const std::string section = "performance_monitor.links." + name;
        const LinkSpec *spec = find_link(name);
        if (spec == nullptr) {
            throw ConfigValidationError("[" + section +
                                        "] is not a link; valid links: " + link_names());
        }
        const toml::table *table = value.as_table();
        if (table == nullptr) throw ConfigValidationError("[" + section + "] must be a table");
        LinkLimits &limits = out[static_cast<size_t>(spec->link)];
        ConfigParser parser(*table, section);
        limits.min_rate_hz = parser.get_optional_double("min_rate_hz", limits.min_rate_hz);
        limits.max_age_s = parser.get_optional_double("max_age_s", limits.max_age_s);
        parser.validate_no_extra_fields();
        if (limits.min_rate_hz < 0.0 || limits.max_age_s <= 0.0) {
            throw ConfigValidationError(section + ": min_rate_hz must be >= 0 and max_age_s > 0");
        }
    }
}

}  // namespace

HealthConfiguration load_health_from_toml(const toml::table &toml_data,
                                          std::vector<std::string> &parsed_sections) {
    HealthConfiguration config;
    auto section = toml_data["health"].as_table();
    if (!section) {
        return config;
    }

    ConfigParser parser(*section, "health");
    config.enable = parser.get_optional_bool("enable", config.enable);
    config.tegrastats_enable =
        parser.get_optional_bool("tegrastats_enable", config.tegrastats_enable);
    config.x86_tools_enable = parser.get_optional_bool("x86_tools_enable", config.x86_tools_enable);
    config.sample_period_ms = static_cast<int>(
        parser.get_optional_int("sample_period_ms", static_cast<int64_t>(config.sample_period_ms)));
    if (config.sample_period_ms <= 0) {
        throw ConfigValidationError("health.sample_period_ms must be > 0");
    }

    config.disk_used_warn_percent =
        parser.get_optional_double("disk_used_warn_percent", config.disk_used_warn_percent);
    if (config.disk_used_warn_percent <= 0.0 || config.disk_used_warn_percent > 100.0) {
        throw ConfigValidationError("health.disk_used_warn_percent must be in (0, 100]");
    }

    parser.validate_no_extra_fields();
    parsed_sections.push_back("health");
    return config;
}

PerformanceMonitorConfiguration load_performance_monitor_from_toml(
    const toml::table &toml_data, std::vector<std::string> &parsed_sections) {
    PerformanceMonitorConfiguration config;
    auto section = toml_data["performance_monitor"].as_table();
    if (!section) return config;

    ConfigParser parser(*section, "performance_monitor");
    config.parse_fields(parser);
    if (const toml::table *links = parser.get_table("links")) {
        parse_link_limits(*links, config.links);
    }
    if (config.window_s <= 0.0) {
        throw ConfigValidationError("performance_monitor.window_s must be > 0");
    }
    if (config.evaluate_period_s <= 0.0 || config.publish_period_s <= 0.0) {
        throw ConfigValidationError(
            "performance_monitor.evaluate_period_s and publish_period_s must be > 0");
    }
    parser.validate_no_extra_fields();
    parsed_sections.push_back("performance_monitor");
    return config;
}

}  // namespace auto_battlebot
