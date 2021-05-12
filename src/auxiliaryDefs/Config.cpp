#include "Config.h"

double Config::sameTrackOrientation = M_PI/5;
double Config::oppositeTrackOrientation= 4*M_PI/5;

uint8_t Config::updateProperties(const std::string &name, const std::variant<bool, float> &value) {
    if (name == "sameLaneletOrientation") {
		sameTrackOrientation = std::get<float>(value);
    } else if (name == "oppositeLaneletOrientation") {
		oppositeTrackOrientation = std::get<float>(value);
    } else {
        return 1;
    }
    return 0;
}

std::pair<double, double> Config::getValidTrackOrientations() {
    return std::pair<double, double>(sameTrackOrientation, oppositeTrackOrientation);
}
