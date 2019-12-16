#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <variant>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

namespace config {
extern double sameTrackOrientation;
extern double oppositeTrackOrientation;

uint8_t updateProperties(const std::string &name, const std::variant<bool, float> &value);
} // namespace config
