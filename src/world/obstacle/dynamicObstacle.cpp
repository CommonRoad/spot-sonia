#include "dynamicObstacle.h"
#include "../../geometry/geometricOperations.h"
#include "../../geometry/rectangle.h"
#include "../../prediction/occupancyCalculation.h"
#include <typeinfo>

#include <chrono>

#define DEBUG 0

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

void dynamicObstacle::setVelocity(const double velo) { velocity = velo; }

void dynamicObstacle::setVelocityError(const double v_error) { velocity_error = v_error; }

void dynamicObstacle::setAcceleration(const double acc) { acceleration = acc; }

void dynamicObstacle::setAccelerationError(const double acc_error) { acceleration_error = acc_error; }

void dynamicObstacle::setVmax(const double vmax) { v_max = vmax; }

void dynamicObstacle::setAmax(const double amax) { a_max = amax; }

void dynamicObstacle::setAmaxLong(const double amax_long) { a_max_long = amax_long; }

void dynamicObstacle::setAminLong(const double amin_long) { a_min_long = amin_long; }

void dynamicObstacle::setReachableLanes(std::vector<lane *> lanes)
{
    reachableLanes.clear();
    for (size_t i = 0; i < lanes.size(); i++)
    {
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

// constraints C1-C5 are only applicable for dynamic obstacles
void dynamicObstacle::manageConstraints()
{

    // if speed of obstacle is higher than its v_max, set v_max to actual speed
    if (std::abs(this->getVelocity()) + this->getVelocityError() > this->getVmax())
    {
#if DEBUG == 1
        std::cout << "The speed of obstacle " << this->getId()
                  << " (v = " << std::abs(this->getVelocity()) + this->getVelocityError()
                  << ") is higher than its parameterized maximum speed (v_max = " << this->getVmax() << ")."
                  << std::endl;
#endif
        this->setVmax(std::abs(this->getVelocity()) + this->getVelocityError());

        this->setViolatedCvmax(true); // set flag for violation of assumption
    }

    /* manage constraint C4 (maximum absolute acceleration of dynamic obstacle)
     * if acceleration of dynamic obstacle is higher than its a_max, set a_max
     * to actual acceleration
     */
    if (std::abs(this->getAcceleration()) + this->getAccelerationError() > this->getAmax())
    {
#if DEBUG == 1
        std::cout << "The acceleration of obstacle " << this->getId()
                  << " (a = " << std::abs(this->getAcceleration()) + this->getAccelerationError()
                  << " is higher than its "
                  << "maximum allowed acceleration (a_max = " << this->getAmax() << ")." << std::endl;
#endif
        this->setAmax(std::abs(this->getAcceleration()) + this->getAccelerationError());

        this->setViolatedCamax(true); // set flag for violation of assumption
    }
}
