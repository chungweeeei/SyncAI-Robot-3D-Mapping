#ifndef SYNCAI_MAPPING__DYNAMIC_REMOVAL__PARAM_TEXT_HPP_
#define SYNCAI_MAPPING__DYNAMIC_REMOVAL__PARAM_TEXT_HPP_

// Params and Measurements as text, field by field through their tables
// (remover.hpp): the option clean_map takes a parameter by, a value written
// out and read back, the measurements on one line. What pgo_node puts on the
// command line of the clean_map it spawns and what clean_map reads off it are
// the two halves of this file, so the two cannot drift apart; a field added
// to the table is an option, a ROS parameter and a sidecar key at once.
//
// The standard library only, like remover.hpp.

#include <exception>
#include <iomanip>
#include <locale>
#include <sstream>
#include <string>
#include <type_traits>
#include <variant>

#include "syncai_mapping/dynamic_removal/remover.hpp"

namespace syncai_mapping::dynamic_removal
{

// "lidar_height" -> "--lidar-height".
inline std::string optionOf(const char * key)
{
  std::string option = std::string("--") + key;
  for (char & c : option) {
    if (c == '_') c = '-';
  }
  return option;
}

// The whole of `s` as a number; false for anything else ("0.5m", "").
inline bool parseDouble(const std::string & s, double & out)
{
  try {
    size_t used = 0;
    out = std::stod(s, &used);
    return used == s.size();
  } catch (const std::exception &) {
    return false;
  }
}

// A field's value as clean_map takes it: a double to 12 significant digits in
// the classic locale (a decimal comma would not parse back), an int, a bool
// as 1 / 0.
inline std::string valueText(const Params & p, const ParamField & f)
{
  return std::visit(
    [&](auto member) -> std::string {
      using T = std::decay_t<decltype(p.*member)>;
      if constexpr (std::is_same_v<T, bool>) {
        return p.*member ? "1" : "0";
      } else if constexpr (std::is_same_v<T, int>) {
        return std::to_string(p.*member);
      } else {
        std::ostringstream os;
        os.imbue(std::locale::classic());
        os << std::setprecision(12) << p.*member;
        return os.str();
      }
    },
    f.member);
}

// valueText's inverse. False, with the field as it was, for text that is not
// a value of the field's type: a bool is 1 or 0 and nothing else, an int a
// whole number.
inline bool parseValue(const std::string & text, const ParamField & f, Params & p)
{
  return std::visit(
    [&](auto member) {
      using T = std::decay_t<decltype(p.*member)>;
      if constexpr (std::is_same_v<T, bool>) {
        if (text != "0" && text != "1") return false;
        p.*member = text == "1";
        return true;
      } else {
        double d = 0.0;
        if (!parseDouble(text, d)) return false;
        if constexpr (std::is_same_v<T, int>) {
          if (d != static_cast<int>(d)) return false;
        }
        p.*member = static_cast<T>(d);
        return true;
      }
    },
    f.member);
}

// " keyframes=40 skipped_patches=0 ...": every measurement but the two
// sentences (sessions_warning, octomap_error), which are not a figure.
inline std::string measurementsText(const Measurements & m)
{
  std::ostringstream os;
  os.imbue(std::locale::classic());
  for (const MeasurementField & f : kMeasurementFields) {
    std::visit(
      [&](auto member) {
        using T = std::decay_t<decltype(m.*member)>;
        if constexpr (!std::is_same_v<T, std::string>) os << " " << f.key << "=" << m.*member;
      },
      f.member);
  }
  return os.str();
}

}  // namespace syncai_mapping::dynamic_removal

#endif  // SYNCAI_MAPPING__DYNAMIC_REMOVAL__PARAM_TEXT_HPP_
