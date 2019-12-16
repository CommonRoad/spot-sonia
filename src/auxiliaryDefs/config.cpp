#include "config.h"

uint8_t config::updateProperties(const std::string &name, const std::variant<bool, float> &value) {
    if (name == "sameLaneletOrientation") {
        sameTrackOrientation = std::get<float>(value);
    } else if (name == "oppositeLaneletOrientation") {
        oppositeTrackOrientation = std::get<float>(value);
    } else {
        return 1;
    }
    return 0;
}

const std::pair<double, double> config::getValidTrackOrientations() const {
    return std::pair<double, double>(sameTrackOrientation, oppositeTrackOrientation);
}
