#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <variant>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif
class Config {
  public:
    Config() {}
	virtual ~Config() {}
	static uint8_t updateProperties(const std::string &name, const std::variant<bool, float> &value);
	static std::pair<double, double> getValidTrackOrientations();

  private:
	static double sameTrackOrientation;
	static double oppositeTrackOrientation;
};
