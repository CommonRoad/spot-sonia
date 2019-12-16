#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <variant>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif
class config {
  public:
	config() {
		sameTrackOrientation = M_PI / 5;
		oppositeTrackOrientation = 4 * M_PI / 5;
	};
	virtual ~config();
	uint8_t updateProperties(const std::string &name, const std::variant<bool, float> &value);
	const std::pair<double, double> getValidTrackOrientations() const;

  private:
	double sameTrackOrientation;
	double oppositeTrackOrientation;
};
