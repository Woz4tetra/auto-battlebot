#include "health/performance_check.hpp"

#include <algorithm>
#include <cctype>
#include <magic_enum.hpp>
#include <string_view>

namespace auto_battlebot {
namespace {

std::string lower(std::string_view text) {
    std::string out(text);
    std::transform(out.begin(), out.end(), out.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return out;
}

}  // namespace

std::string check_name(PerformanceCheck check) { return lower(magic_enum::enum_name(check)); }

std::string link_name(MonitorLink link) { return lower(magic_enum::enum_name(link)); }

}  // namespace auto_battlebot
