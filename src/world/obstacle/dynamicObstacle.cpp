#include "dynamicObstacle.h"
#include "../../geometry/geometricOperations.h"
#include "../../geometry/rectangle.h"
#include "../../prediction/occupancyCalculation.h"
#include <typeinfo>

#include "../Journal.h"
#include <chrono>

#define max(a, b)                                                                                                      \
    ({                                                                                                                 \
        __typeof__(a) _a = (a);                                                                                        \
        __typeof__(b) _b = (b);                                                                                        \
        _a > _b ? _a : _b;                                                                                             \
    })

#define min(a, b)                                                                                                      \
    ({                                                                                                                 \
        __typeof__(a) _a = (a);                                                                                        \
        __typeof__(b) _b = (b);                                                                                        \
        _a < _b ? _a : _b;                                                                                             \
    })

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Update a specific property of this dynamic obstacle.
///
///     See Scenario::updateProperties() for more information.
///
/// \param[in] name = Name of the property to be updated. The supported properties are:
///        - v_max
///        - a_max
///        - a_max_long
///        - a_min_long
/// \param[in] value = variant<bool, float> of the value that the property should be set to. Should contain a value
///                    that matches the property.
/// \returns Number that indicates if run was successful
///          0 = success
///          2 = property not found
uint8_t dynamicObstacle::updateProperty(const std::string &name, const std::variant<bool, float> &value) {
    if (name == "v_max") {
        setVmax(std::get<float>(value));
    } else if (name == "a_max") {
        setAmax(std::get<float>(value));
    } else if (name == "a_max_long") {
        setAmaxLong(std::get<float>(value));
    } else if (name == "a_min_long") {
        setAminLong(std::get<float>(value));
    } else {
        uint8_t result = obstacle::updateProperty(name, value);
        if (result) {
            return result;
        }
    }
    return 0;
}

void dynamicObstacle::setVelocity(const double velo) { velocity = velo; }

void dynamicObstacle::setVelocityError(const double v_error) { velocity_error = v_error; }

void dynamicObstacle::setAcceleration(const double acc) { acceleration = acc; }

void dynamicObstacle::setAccelerationError(const double acc_error) { acceleration_error = acc_error; }

void dynamicObstacle::setVmax(const double vmax) { v_max = vmax; }

void dynamicObstacle::setAmax(const double amax) { a_max = amax; }

void dynamicObstacle::setAmaxLong(const double amax_long) { a_max_long = amax_long; }

void dynamicObstacle::setAminLong(const double amin_long) { a_min_long = amin_long; }

void dynamicObstacle::setReachableLanes(std::vector<lane *> lanes) {
    reachableLanes.clear();
    for (size_t i = 0; i < lanes.size(); i++) {
        reachableLanes.emplace_back(lanes[i]->getId());
    }
}

void dynamicObstacle::setOffset(const double val) { offset = val; }

void dynamicObstacle::setViolatedCvmax(const bool val) { violated_cvmax = val; }

void dynamicObstacle::setViolatedCamax(const bool val) { violated_camax = val; }

double dynamicObstacle::getOffset() const { return offset; }

double dynamicObstacle::getVelocity() const { return velocity; }

double dynamicObstacle::getVelocityError() const { return velocity_error; }

double dynamicObstacle::getAcceleration() const { return acceleration; }

double dynamicObstacle::getAccelerationError() const { return acceleration_error; }

double dynamicObstacle::getVmax() const { return v_max; }

double dynamicObstacle::getAmax() const { return a_max; }

double dynamicObstacle::getAmaxLong() const { return a_max_long; }

double dynamicObstacle::getAminLong() const { return a_min_long; }

std::vector<size_t> dynamicObstacle::getReachableLanes() { return reachableLanes; }

bool dynamicObstacle::getViolatedCvmax() const { return violated_cvmax; }

bool dynamicObstacle::getViolatedCamax() const { return violated_camax; }

/* virtual methods */

// all constraints are only applicable for dynamic obstacles
void dynamicObstacle::manageConstraints() {

    // if speed of obstacle is higher than its v_max, set v_max to actual speed
    if (std::abs(this->getVelocity()) + this->getVelocityError() > this->getVmax()) {
        Journal::getJournal()->addLog(
            "The speed of obstacle " + std::to_string(this->getId()) +
            " (v = " + std::to_string(std::abs(this->getVelocity()) + this->getVelocityError()) +
            ") is higher than its parameterized maximum speed (v_max = " + std::to_string(this->getVmax()) + ").");

        this->setVmax(std::abs(this->getVelocity()) + this->getVelocityError());

        this->setViolatedCvmax(true); // set flag for violation of assumption
    }

    /* manage constr_max_acc (maximum absolute acceleration of dynamic obstacle)
     * if acceleration of dynamic obstacle is higher than its a_max, set a_max
     * to actual acceleration
     */
    if (std::abs(this->getAcceleration()) + this->getAccelerationError() > this->getAmax()) {
        Journal::getJournal()->addLog(
            "The acceleration of obstacle " + std::to_string(this->getId()) +
            " (a = " + std::to_string((std::abs(this->getAcceleration()) + this->getAccelerationError())) +
            " is higher than its " + "maximum allowed acceleration (a_max = " + std::to_string(this->getAmax()) + ").");

        this->setAmax(std::abs(this->getAcceleration()) + this->getAccelerationError());

        this->setViolatedCamax(true); // set flag for violation of assumption
    }
}
