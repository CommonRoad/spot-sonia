#include "occupancyCalculation.h"

#include "../world/EgoVehicle.h"
#include "../world/Journal.h"
#include "../world/lanelets/lanelet_operations.h"
#include "../world/lanelets/vehicularLanelet.h"
#include <boost/math/tools/precision.hpp>
#include <chrono>
#include <tgmath.h>

#define min(a, b)                                                                                                      \
    ({                                                                                                                 \
        __typeof__(a) _a = (a);                                                                                        \
        __typeof__(b) _b = (b);                                                                                        \
        _a < _b ? _a : _b;                                                                                             \
    })

void findAllReachableLaneletsAndLanes(vehicularLanelet *initialLanelet, std::vector<size_t> *reachableLanelets_ids,
                                      std::vector<vehicularLanelet *> &intersectionLanelets,
                                      std::vector<lane *> &reachableLanes, std::vector<lane *> &lanes,
                                      bool *v_adjacentLanelets) {

    // use stack in order to avoid recursive function calls
    std::vector<vehicularLanelet *> stack;

    // first stack element is always a lanelet of the current position
    stack.emplace_back(initialLanelet);

    vehicularLanelet *laneletPointer;

    while (!stack.empty()) {
        laneletPointer = stack.back();
        stack.pop_back();

        // traverse all successors
        if (!laneletPointer->getSuccessors().empty()) {
            for (size_t j = 0; j < laneletPointer->getSuccessors().size(); j++) {
                for (size_t i = 0; i < intersectionLanelets.size(); i++) {
                    // determine if adjacent left lane is in the set of intersection lanelets
                    if (intersectionLanelets[i]->getId() == laneletPointer->getSuccessors()[j]->getId()) {
                        // add lanelet id to reachable lanelet list (needed for M2 calc)
                        reachableLanelets_ids->emplace_back(laneletPointer->getSuccessors()[j]->getId());

                        // insert lane for lanelet
                        insertLaneFromLanelet(laneletPointer->getSuccessors()[j], lanes, reachableLanes);

                        // remove from list --> no deadlock
                        intersectionLanelets.erase(intersectionLanelets.begin() + i);

                        // push lanelet onto stack
                        stack.emplace_back(laneletPointer->getSuccessors()[j]);
                        break;
                    }
                }
            }
        }

        // traverse adjacent left lanelet
        if (laneletPointer->getAdjacentLeft().size() != 0 && laneletPointer->getAdjacentLeftDir() == "same") {
            for (size_t i = 0; i < intersectionLanelets.size(); i++) {
                if (intersectionLanelets[i]->getId() == laneletPointer->getAdjacentLeft()[0]->getId()) {
                    reachableLanelets_ids->emplace_back(laneletPointer->getAdjacentLeft()[0]->getId());
                    insertLaneFromLanelet(laneletPointer->getAdjacentLeft()[0], lanes, reachableLanes);
                    intersectionLanelets.erase(intersectionLanelets.begin() + i);
                    stack.emplace_back(laneletPointer->getAdjacentLeft()[0]);
                    *v_adjacentLanelets = true;
                    break;
                }
            }
        }

        // traverse adjacent right lanelet
        if (laneletPointer->getAdjacentRight().size() != 0 && laneletPointer->getAdjacentRightDir() == "same") {
            for (size_t i = 0; i < intersectionLanelets.size(); i++) {
                if (intersectionLanelets[i]->getId() == laneletPointer->getAdjacentRight()[0]->getId()) {
                    reachableLanelets_ids->emplace_back(laneletPointer->getAdjacentRight()[0]->getId());
                    insertLaneFromLanelet(laneletPointer->getAdjacentRight()[0], lanes, reachableLanes);
                    intersectionLanelets.erase(intersectionLanelets.begin() + i);
                    stack.emplace_back(laneletPointer->getAdjacentRight()[0]);
                    *v_adjacentLanelets = true;
                    break;
                }
            }
        }
    }
}

mpolygon_t minimalTurningRadius(double wheelbase, double alphaMax, double orientation_error) {
    mpolygon_t circles;
    circles.reserve(2);
    polygon_type circleObj_left, circleObj_right;
    double rWx = 0;
    double rWy = 0;

    double min_turningRadius = (rWx + wheelbase) * std::tan(M_PI / 2.0 - (alphaMax * M_PI) / 180.0) + rWy;

    // constuct points with respect to orientation uncertainties
    vertice left, right;
    left.x = 0.0 * std::cos(orientation_error) - min_turningRadius * std::sin(orientation_error + 0.001);
    left.y = 0.0 * std::sin(orientation_error) + min_turningRadius * std::cos(orientation_error + 0.001);
    right.x = 0.0 * std::cos(-orientation_error) - (-min_turningRadius) * std::sin(-orientation_error - 0.001);
    right.y = 0.0 * std::sin(-orientation_error) + (-min_turningRadius) * std::cos(-orientation_error - 0.001);

    // appeoximate circles by a specified number of vertices
    size_t num_steps = 16;
    circleObj_left.outer().reserve(num_steps + 1);
    circleObj_right.outer().reserve(num_steps + 1);
    double step_size = (2 * M_PI) / (double)num_steps;
    for (size_t i = 0; i < num_steps; i++) {
        circleObj_left.outer().emplace_back(point_type{left.x + min_turningRadius * std::cos(i * step_size),
                                                       left.y + min_turningRadius * std::sin(i * step_size)});
        circleObj_right.outer().emplace_back(point_type{right.x + min_turningRadius * std::cos(i * step_size),
                                                        right.y + min_turningRadius * std::sin(i * step_size)});
    }

    circleObj_left.outer().emplace_back(circleObj_left.outer()[0]);
    circleObj_right.outer().emplace_back(circleObj_right.outer()[0]);

    boost::geometry::correct(circleObj_left);
    boost::geometry::correct(circleObj_right);

    circles.emplace_back(circleObj_left);
    circles.emplace_back(circleObj_right);

    return circles;
}

polygon_type subtractMinimalTurningRadius(const mpolygon_t &circles, polygon_type &q) {
    // if the car is capable of performing a 360 degree turn --> no minimal tunring radius
    if (boost::geometry::within(circles[0], q)) {
        return q;
    }

    mpolygon_t intermediate, intersectionPoints;

    boost::geometry::correct(q);

    // intersect with right circle
    boost::geometry::difference(q, circles[1], intermediate);
    if (intermediate.empty()) {
        return q;
    }
    boost::geometry::correct(intermediate[0]);

    // intersect with left circle
    boost::geometry::difference(intermediate[0], circles[0], intersectionPoints);
    if (intersectionPoints.empty()) {
        return q;
    }

    return intersectionPoints[0];
}

void accelerationOccupancyLocal(double vx, double v_error, double a_max, double tk, double tkplus1,
                                double orientation_error, std::vector<vertice> *q, bool b_back) {
    // set velocity vector in local coordinates, where vx = velocity, vy = 0
    vertice v, v_err;
    v.x = vx;
    v.y = 0;
    v_err.x = v_error;
    v_err.y = 0;

    // compute center coordinates [cx, cy]
    vertice c_tk, c_tkplus1, c_tkplus1_max;
    c_tk.x = (v.x - v_err.x) * tk;
    c_tk.y = (v.y - v_err.y) * tk;
    c_tkplus1.x = (v.x - v_err.x) * tkplus1;
    c_tkplus1.y = (v.y - v_err.y) * tkplus1;
    c_tkplus1_max.x = (v.x + v_err.x) * tkplus1;
    c_tkplus1_max.y = (v.y + v_err.y) * tkplus1;

    // compute radius
    double r_tk = 0.5 * std::abs(a_max) * std::pow(tk, 2);
    double r_tkplus1 = 0.5 * std::abs(a_max) * std::pow(tkplus1, 2);
    // double r_tkplus1_max = r_tkplus1; // radius same as for v_min

    // calculate the boundary bx(tkplus1): time at d(bx(t))/dt = 0
    double tStar = sqrt(2.0 / 3.0) * ((vx - v_err.x) / std::abs(a_max));
    double bx_tkplus1;
    if (tkplus1 < tStar) {
        bx_tkplus1 = ((vx - v_err.x) * tkplus1) - (std::pow(a_max, 2) * std::pow(tkplus1, 3) / (2 * (vx - v_err.x)));
    } else {
        bx_tkplus1 = ((vx - v_err.x) * tStar) - (std::pow(a_max, 2) * std::pow(tStar, 3) / (2 * (vx - v_err.x)));
    }

    /*
     * compute vertices of the convex hull (Lemma 1 with modification):
     * (polygon to over-approximate the occupancy described by two circles at
     * tk and tkplus1)
     */

    // vertices around the first circle (q1 and q6)
    if (((c_tk.x - r_tk) > (c_tkplus1.x - r_tkplus1))) {
        q->reserve(11);
        /*
         * if the first circle is enclosed by the second one,
         * construct q only around the second circle (which is at tkplus1)
         */
        vertice q1, q3, q4, q6;
        if (orientation_error > 0.0) {
            double lowerBound = c_tkplus1.x - r_tkplus1;
            if (lowerBound < 0 && b_back) {
                lowerBound = 0;
            }
            // construct q with orientation uncertainty
            q1.x = (lowerBound)*std::cos(orientation_error) - std::sin(orientation_error) * (c_tkplus1.y + r_tkplus1);
            q1.y = (lowerBound)*std::sin(orientation_error) + std::cos(orientation_error) * (c_tkplus1.y + r_tkplus1);
            q3.x = (c_tkplus1_max.x + r_tkplus1) * std::cos(orientation_error) -
                   std::sin(orientation_error) * (c_tkplus1_max.y + r_tkplus1);
            q3.y = (c_tkplus1_max.x + r_tkplus1) * std::sin(orientation_error) +
                   std::cos(orientation_error) * (c_tkplus1_max.y + r_tkplus1);
            q4.x = (c_tkplus1_max.x + r_tkplus1) * std::cos(-orientation_error) -
                   std::sin(-orientation_error) * (c_tkplus1_max.y - r_tkplus1);
            q4.y = (c_tkplus1_max.x + r_tkplus1) * std::sin(-orientation_error) +
                   std::cos(-orientation_error) * (c_tkplus1_max.y - r_tkplus1);
            q6.x = (lowerBound)*std::cos(-orientation_error) - std::sin(-orientation_error) * (c_tkplus1.y - r_tkplus1);
            q6.y = (lowerBound)*std::sin(-orientation_error) + std::cos(-orientation_error) * (c_tkplus1.y - r_tkplus1);
        } else {
            q1.x = c_tkplus1.x - r_tkplus1;
            q1.y = c_tkplus1.y + r_tkplus1;
            q3.x = c_tkplus1_max.x + r_tkplus1;
            q3.y = c_tkplus1_max.y + r_tkplus1;
            q4.x = c_tkplus1_max.x + r_tkplus1;
            q4.y = c_tkplus1_max.y - r_tkplus1;
            q6.x = c_tkplus1.x - r_tkplus1;
            q6.y = c_tkplus1.y - r_tkplus1;
        }

        // set the polygon q
        q->emplace_back(q1);
        q->emplace_back(q3);

        if (orientation_error > 0.0) {
            // enclose section of circle by polygon
            vertice w_0, w_1, w_2, w_3, w_4, w_5, w_6;
            double radius = c_tkplus1_max.x + r_tkplus1;
            w_0.x = (radius / (std::cos(orientation_error / 2.0))) * std::cos(orientation_error);
            w_0.y = (radius / (std::cos(orientation_error / 2.0))) * std::sin(orientation_error);
            w_1.x = (radius / (std::cos(orientation_error / 4.0))) * std::cos(orientation_error / 2.0);
            w_1.y = (radius / (std::cos(orientation_error / 4.0))) * std::sin(orientation_error / 2.0);
            w_2.x = (radius / (std::cos(orientation_error / 6.0))) * std::cos(orientation_error / 3.0);
            w_2.y = (radius / (std::cos(orientation_error / 6.0))) * std::sin(orientation_error / 3.0);
            w_3.x = radius;
            w_3.y = 0;
            w_4.x = (radius / (std::cos(orientation_error / 6.0))) * std::cos(-orientation_error / 3.0);
            w_4.y = (radius / (std::cos(orientation_error / 6.0))) * std::sin(-orientation_error / 3.0);
            w_5.x = (radius / (std::cos(orientation_error / 4.0))) * std::cos(-orientation_error / 2.0);
            w_5.y = (radius / (std::cos(orientation_error / 4.0))) * std::sin(-orientation_error / 2.0);
            w_6.x = (radius / (std::cos(orientation_error / 2.0))) * std::cos(-orientation_error);
            w_6.y = (radius / (std::cos(orientation_error / 2.0))) * std::sin(-orientation_error);

            q->emplace_back(w_0);
            q->emplace_back(w_1);
            q->emplace_back(w_2);
            q->emplace_back(w_3);
            q->emplace_back(w_4);
            q->emplace_back(w_5);
            q->emplace_back(w_6);
        }

        q->emplace_back(q4);
        q->emplace_back(q6);
    } else {
        q->reserve(13);
        vertice q1, q2, q3, q4, q5, q6;
        if (orientation_error > 0.0) {
            // construct q with orientation uncertainty
            q1.x = (c_tk.x - r_tk) * std::cos(orientation_error) - std::sin(orientation_error) * (c_tk.y + r_tk);
            q1.y = (c_tk.x - r_tk) * std::sin(orientation_error) + std::cos(orientation_error) * (c_tk.y + r_tk);
            q2.x = bx_tkplus1 * std::cos(orientation_error) - std::sin(orientation_error) * (c_tkplus1.y + r_tkplus1);
            q2.y = bx_tkplus1 * std::sin(orientation_error) + std::cos(orientation_error) * (c_tkplus1.y + r_tkplus1);
            q3.x = (c_tkplus1_max.x + r_tkplus1) * std::cos(orientation_error) -
                   std::sin(orientation_error) * (c_tkplus1_max.y + r_tkplus1);
            q3.y = (c_tkplus1_max.x + r_tkplus1) * std::sin(orientation_error) +
                   std::cos(orientation_error) * (c_tkplus1_max.y + r_tkplus1);
            q4.x = (c_tkplus1_max.x + r_tkplus1) * std::cos(-orientation_error) -
                   std::sin(-orientation_error) * (c_tkplus1_max.y - r_tkplus1);
            q4.y = (c_tkplus1_max.x + r_tkplus1) * std::sin(-orientation_error) +
                   std::cos(-orientation_error) * (c_tkplus1_max.y - r_tkplus1);
            q5.x = bx_tkplus1 * std::cos(-orientation_error) - std::sin(-orientation_error) * (c_tkplus1.y - r_tkplus1);
            q5.y = bx_tkplus1 * std::sin(-orientation_error) + std::cos(-orientation_error) * (c_tkplus1.y - r_tkplus1);
            q6.x = (c_tk.x - r_tk) * std::cos(-orientation_error) - std::sin(-orientation_error) * (c_tk.y - r_tk);
            q6.y = (c_tk.x - r_tk) * std::sin(-orientation_error) + std::cos(-orientation_error) * (c_tk.y - r_tk);

            // enclose section of circle by polygon
            vertice w_0, w_1, w_2, w_3, w_4, w_5, w_6;
            double radius = c_tkplus1_max.x + r_tkplus1;
            w_0.x = (radius / std::cos(orientation_error / 2.0)) * std::cos(orientation_error);
            w_0.y = (radius / std::cos(orientation_error / 2.0)) * std::sin(orientation_error);
            w_1.x = (radius / std::cos(orientation_error / 4.0)) * std::cos(orientation_error / 2.0);
            w_1.y = (radius / std::cos(orientation_error / 4.0)) * std::sin(orientation_error / 2.0);
            w_2.x = (radius / std::cos(orientation_error / 6.0)) * std::cos(orientation_error / 3.0);
            w_2.y = (radius / std::cos(orientation_error / 6.0)) * std::sin(orientation_error / 3.0);
            w_3.x = radius;
            w_3.y = 0;
            w_4.x = (radius / std::cos(orientation_error / 6.0)) * std::cos(-orientation_error / 3.0);
            w_4.y = (radius / std::cos(orientation_error / 6.0)) * std::sin(-orientation_error / 3.0);
            w_5.x = (radius / std::cos(orientation_error / 4.0)) * std::cos(-orientation_error / 2.0);
            w_5.y = (radius / std::cos(orientation_error / 4.0)) * std::sin(-orientation_error / 2.0);
            w_6.x = (radius / std::cos(orientation_error / 2.0)) * std::cos(-orientation_error);
            w_6.y = (radius / std::cos(orientation_error / 2.0)) * std::sin(-orientation_error);

            // set the polygon q
            q->emplace_back(q1);
            q->emplace_back(q2);
            q->emplace_back(q3);
            q->emplace_back(w_0);
            q->emplace_back(w_1);
            q->emplace_back(w_2);
            q->emplace_back(w_3);
            q->emplace_back(w_4);
            q->emplace_back(w_5);
            q->emplace_back(w_6);
            q->emplace_back(q4);
            q->emplace_back(q5);
            q->emplace_back(q6);
        } else {
            // construct q around the first and second circle
            q1.x = c_tk.x - r_tk;
            q1.y = c_tk.y + r_tk;
            q2.x = bx_tkplus1;
            q2.y = c_tkplus1.y + r_tkplus1;
            q3.x = c_tkplus1_max.x + r_tkplus1;
            q3.y = c_tkplus1_max.y + r_tkplus1;
            q4.x = c_tkplus1_max.x + r_tkplus1;
            q4.y = c_tkplus1_max.y - r_tkplus1;
            q5.x = bx_tkplus1;
            q5.y = c_tkplus1.y - r_tkplus1;
            q6.x = c_tk.x - r_tk;
            q6.y = c_tk.y - r_tk;

            // set the polygon q
            q->emplace_back(q1);
            q->emplace_back(q2);
            q->emplace_back(q3);
            q->emplace_back(q4);
            q->emplace_back(q5);
            q->emplace_back(q6);
        }
    }

    q->shrink_to_fit();
}

std::vector<vertice> accelerationOccupancyLocal_fast(double vx, double v_error, double a_max, double tk, double tkplus1,
                                                     double orientation_error) {
    std::vector<vertice> box(4);
    // set velocity vector in local coordinates, where vx = velocity, vy = 0
    vertice v, v_err;
    v.x = vx;
    // v.y = 0;
    v_err.x = v_error;
    // v_err.y = 0;

    // compute center coordinates [cx, cy]
    vertice c_tk, c_tkplus1_max;
    c_tk.x = v.x * tk;
    // c_tk.y = v.y * tk;
    c_tkplus1_max.x = (v.x + v_err.x) * tkplus1;
    // c_tkplus1_max.y = (v.y + v_err.y) * tkplus1;

    // compute radius
    double r_tk = 0.5 * std::abs(a_max) * std::pow(tk, 2);
    double r_tkplus1 = 0.5 * std::abs(a_max) * std::pow(tkplus1, 2);

    double y_max;
    double x_min, x_max;

    x_max = c_tkplus1_max.x + r_tkplus1;
    y_max = (c_tkplus1_max.x + r_tkplus1) * std::sin(orientation_error) + std::cos(orientation_error) * (r_tkplus1);
    x_min = (c_tk.x - r_tk) * std::cos(orientation_error) - std::sin(orientation_error) * (r_tk);

    vertice q1, q2, q3, q4;
    q1.x = x_min;
    q1.y = y_max;
    q2.x = x_max;
    q2.y = y_max;
    q3.x = x_max;
    q3.y = -y_max;
    q4.x = x_min;
    q4.y = -y_max;

    box[0] = q1;
    box[1] = q2;
    box[2] = q3;
    box[3] = q4;

    return box;
}

double maximalVelocity(double t, double a_max, double v0, double v_s, double v_max) {
    if (v0 >= v_max) {
        return v_max;
    }

    double t1, t2;
    double v1 = 0.0;
    // compute the relevant time intervals (t = t1 + t2 + t3)
    // time interval 1: accelerate from v0 to v_s with a = a_max
    if ((v0) < v_s && (v0) < v_max) {
        //(v_s - v0)/a_max refers to the time needed to reach v = v_s
        t1 = min(((v_s - (v0)) / a_max), t);
        v1 = a_max * t1 + v0;
        if (t1 >= t) {
            return v1;
        }
    } else {
        t1 = 0;
        v1 = v0;
    }

    t2 = min(((std::pow(v_max, 2.0) - std::pow(v1, 2.0)) / (2.0 * a_max * v_s)), (t - t1));
    if (t2 >= t - t1) {
        return sqrt(t2 * 2 * a_max * v_s + v1 * v1);
    }

    return v_max;
}

// ToDO: distinguish between braking and backwards acceleration
double minimalVelocity(double t, double v0, double a_max, bool constr_no_backward) {
    // calculate velocity with maximum braking
    double t1 = min(v0 / a_max, t);
    if (t1 < t) {
        if (constr_no_backward) {
            return 0.0;
        } else // backward driving allowed
        {
            return -a_max * (t - t1);
        }
    }

    return v0 - a_max * t;
}

// motion with constant acceleration (a = const)
double constantAccelerationMotion(double t, double a, double v0, double v_max, double *newVelocity) {
    double dist = 0;
    if (a >= 0) {
        if (a * t + v0 < v_max) {
            dist = 0.5 * a * std::pow(t, 2.0) + v0 * t;
            *newVelocity = a * t + v0;
        } else {
            if (a > 0) {
                double t_vmax = (v_max - v0) / a;
                dist = 0.5 * a * std::pow(t_vmax, 2.0) + v0 * t_vmax;
                dist += (t - t_vmax) * v_max;
                *newVelocity = v_max;
            } else {
                dist = v0 * t;
                *newVelocity = v0;
            }
        }
    } else {
        double t1 = min(v0 / (-a), t);
        *newVelocity = v0 + a * t1;
        dist = (0.5 * a * std::pow(t1, 2.0)) + (v0 * t1);
    }

    return dist;
}

double closestLongitudinalReach(double t, double v0, double a_break, double a_long_max, bool constr_no_backward) {
    // To find the closest reach, the vehicle performs full braking. Hence,
    // a = - a_max.

    double t1;

    double xi = 0.0;

    // compute the relevant time
    if (constr_no_backward && std::abs(a_break) > 0.0000001) {
        // as constr_no_backward holds, the velocity must not be negative
        // v0/a_max refers to the time needed to reach v = 0
        t1 = min(v0 / (-a_break), t);

        // compute the traveled distance s = (1/2 * a * t^2) + (v0 * t) + (s0)
        xi = (0.5 * a_break * std::pow(t1, 2.0)) + (v0 * t1);
    } else // constr_no_backward = false
    {
        // backward driving is allowed
        t1 = t;

        xi = (0.5 * -a_long_max * std::pow(t1, 2.0)) + (v0 * t1);
    }

    return xi;
}

double furthestLongitudinalReach_old(double t, double v0, double v_error, double v_s, double v_max, double a_max) {
    double t1, t2, t3, v1, xi, xi1, xi2, xi3;
    // compute the relevant time intervals (t = t1 + t2 + t3)
    // time interval 1: accelerate from v0 to v_s with a = a_max
    if (std::abs(a_max) > 0.0000001) {
        if ((v0 + v_error) < v_s && (v0 + v_error) < v_max) {
            //(v_s - v0)/a_max refers to the time needed to reach v = v_s
            t1 = min(((v_s - (v0 + v_error)) / a_max), t);
        } else {
            t1 = 0;
        }
        v1 = a_max * t1 + v0 + v_error;

        // time interval 2: accelerate from v_s to v_max with a = a_max * v_s/v
        if (v1 >= v_s && v1 < v_max) // (and if also t1 ~= 0, then v1 == v_s)
        {
            // v_max^2 - v1^2)/(2 * a_max * v_s) refers to the time needed to
            // reach v = v_max (Weiß, (5.9))
            t2 = min(((std::pow(v_max, 2.0) - std::pow(v1, 2.0)) / (2.0 * a_max * v_s)), (t - t1));
        } else {
            t2 = 0;
        }

        // time interval 3: constant velocity (a = 0)
        // t3 is the remaining time
        t3 = t - t1 - t2;

        // compute the travelled distance in each time interval
        xi1 = (0.5 * a_max * std::pow(t1, 2)) + ((v0 + v_error) * t1);
        if (t2 > 0) {
            xi2 = (std::pow((2.0 * a_max * v_s * t2) + std::pow(v1, 2), 1.5) - std::pow(v1, 3)) /
                  (3.0 * a_max * v_s); // (Wei�, (5.8))
        } else {
            xi2 = 0;
        }
        xi3 = v_max * t3;

        // sum of travelled distances
        xi = xi1 + xi2 + xi3;
    } else {
        xi = (v0 + v_error) * t;
    }

    return xi;
}

/*
 * ToDo: take into account the distance to the closest vertex on the shortest path. Currently the distance can be
 * negative or positive. For the future the closest vertex has to be in front of the car (positive distance). The fist
 * step then is to drive to this vertex and then adjust the velocity profile. It does not make sense to adjust the
 * initial velocity of the car.
 * --> these changes have been removed, since velenis is not in use
 */
double furthestLongitudinalReach(double tf, double v0, double v_s, double v_max, double a_max, size_t index,
                                 lane *curLane) {
    double xi; // furthest reach
    double a_x;
    double v_c;
    double t;

    size_t i;
    double s_diff;
    std::vector<double> velProf = curLane->getOptVelProfile(); // offline calculated velocity profile
    shortestPath shPath = curLane->getShortestPath();

    // ToDO: move this if-clause into an own function. No need to adjust the velocity profile for every iteration of the
    // loop.
    if (v0 >= 0) {
        std::vector<double> v_initial;
        v_initial.resize(velProf.size());
        v_initial[index] = v0;
        velProf[index] = min(velProf[index], v_initial[index]);

        // adjust velocity profile by the initial velocity of the car. We start at the closest vertex.
        for (i = index; i < velProf.size(); i++) {
            v_c = v_initial[i - 1];
            s_diff = std::abs(shPath.xi[i - 1] - shPath.xi[i]); // distance to next vertex.

            // accelerate with a_x = a_max as long as v < v_s
            if (v_c < v_s && s_diff > 0) {
                a_x = a_max;
                double t1 = (v_s - v_c) / a_max;                                    // time needed to reach v_s
                t = -v_c / a_x + sqrt(std::pow((v_c / a_x), 2) + 2 * s_diff / a_x); // time needed to reach next vertex
                if (t < t1) {
                    s_diff = 0; // accelerate with maximum acceleration for the whole distance left
                    v_c = v_c + a_x * t;
                } else {
                    s_diff -= v_c * t1 + 0.5 * a_x * t1 * t1;
                    v_c = v_s;
                }
            }
            // accelerate with a_x = a_max * (v_s/v) as long as v_s < v < v_max
            if (v_c >= v_s && v_c < v_max && s_diff > 0) {
                // v_max^2 - v1^2)/(2 * a_max * v_s) refers to the time needed to
                // reach v = v_max (Weiß, (5.9))
                double t2 = (std::pow(v_max, 2.0) - std::pow(v_c, 2.0)) / (2.0 * a_max * v_s);
                // distance until v_max is reached
                double s_temp = (std::pow((2.0 * a_max * v_s * t2) + std::pow(v_c, 2), 1.5) - std::pow(v_c, 3)) /
                                (3.0 * a_max * v_s);
                if (s_temp > s_diff) {
                    // time needed to reach next vertex
                    t = (std::pow(cbrt(3 * a_max * s_diff * v_s + std::pow(v_c, 3)), 2) - (v_c * v_c)) /
                        (2 * a_max * v_s);
                    v_c = sqrt(t * 2 * a_max * v_s + v_c * v_c);
                    s_diff = 0;
                } else {
                    s_diff -= s_temp;
                    v_c = v_max; // reached v_max
                }
            }
            // accelerate with a_x = 0 if v = v_max
            if (v_c <= v_max && s_diff > 0) {
                v_c = v_max;
            }
            v_initial[i] = min(v_c, v_max); // critical velocity higher than speed-limit/maximum power of car
            velProf[i] = min(velProf[i], v_initial[i]); // minimum of offline and online calculations at vertex
        }
    }

    double t_step;
    t = 0;
    xi = 0;

    /*
     * Calculate furthest reach with respect to v_s and v_max. We have to keep track of the distance between to vertice
     * and the final time for the interval
     */
    while (index < velProf.size() - 1) {
        double v = velProf[index];
        double a;
        t_step = 0;
        s_diff = std::abs(shPath.xi[index] - shPath.xi[index + 1]); // distance to next vertex

        if (v < v_s && s_diff > 0) {
            a = a_max;
            // time needed to reach v_s
            double t_vs = (v_s - v) / a_max;
            // distance travelled until v_s is reached
            double s_temp = v * t_vs + 0.5 * a * t_vs * t_vs;

            if (tf > t_vs + t && s_temp < s_diff) {
                s_diff -= s_temp;
                v = v_s;
                t += t_vs;
            } else {
                t_step = -v / a + sqrt(std::pow((v / a), 2) + 2 * s_diff / a);
                if (t_step + t >= tf) // reached final time?
                {
                    xi += v * (tf - t) + 0.5 * a * (tf - t) * (tf - t);
                    break;
                }
                xi += std::abs(shPath.xi[index] - shPath.xi[index + 1]);
                t += t_step;
                index++;
                continue; // reached next vertex
            }
        }
        if (v >= v_s && v < v_max && s_diff > 0 && t < tf) {
            // v_max^2 - v1^2)/(2 * a_max * v_s) refers to the time needed to
            // reach v = v_max (Weiß, (5.9))
            double t_vmax = (std::pow(v_max, 2.0) - std::pow(v, 2.0)) / (2.0 * a_max * v_s);
            // distance until v_max is reached
            double s_temp =
                (std::pow((2.0 * a_max * v_s * t_vmax) + std::pow(v, 2), 1.5) - std::pow(v, 3)) / (3.0 * a_max * v_s);
            if (t_vmax + t < tf && s_temp < s_diff) {
                s_diff -= s_temp;
                v = v_max;
                t += t_vmax;
            } else {
                t_step = (std::pow(cbrt(3 * a_max * s_diff * v_s + std::pow(v, 3)), 2) - (v * v)) / (2 * a_max * v_s);
                if (t + t_step > tf) // reached final time?
                {
                    xi += std::abs(shPath.xi[index] - shPath.xi[index + 1]) - s_diff +
                          (std::pow((2.0 * a_max * v_s * (tf - t)) + std::pow(v, 2), 1.5) - std::pow(v, 3)) /
                              (3.0 * a_max * v_s);
                    break;
                }
                xi += std::abs(shPath.xi[index] - shPath.xi[index + 1]);
                t += t_step;
                index++;
                continue; // reached next vertex
            }
        }
        if (s_diff > 0) // v = v_max
        {
            t_step = s_diff / v_max;
            if (t_step + t >= tf) // reached final time?
            {
                xi += v_max * (tf - t) + std::abs(shPath.xi[index] - shPath.xi[index + 1]) - s_diff;
                break;
            }
            t += t_step;
            s_diff -= t_step * v;
        }

        xi +=
            std::abs(shPath.xi[index] - shPath.xi[index + 1]); // add distance between two vertices's to furthest reach
        index++;
    }

    return xi;
}

size_t inflectionPointSegmentation(size_t iPath_Obstacle, double xiObstacle, double xiClosest,
                                   const shortestPath &shPath, const border &leftBorder, const border &rightBorder,
                                   vertice *vert) {
    // transform the path variable according to the obstacle's position, i.e.
    // such that xi is zero at the obstacle's position

    std::vector<double> xi(shPath.xi.size());

    for (size_t i = 0; i < shPath.xi.size(); i++) {
        xi[i] = shPath.xi[i] - shPath.xi[iPath_Obstacle] + xiObstacle;
    }

    // compute the front and final bound, but make sure xiClosest and xiFurthest
    // are within the current lane:
    // (if they are not and EXTEND_LANES, the front and last bound will be
    // constructed by extending the lane border as a straight line, else
    // the occupancy will start at the beginning or end at the end of the lane,
    // repsectively)
    size_t iLeftBorder_frontBound = 0;
    size_t iRightBorder_frontBound = 0;
    std::vector<vertice> frontBound, finalBound;

    // front bound
    if (xiClosest < xi[0]) {
        // closest longitudinal reach is behind the lane
        iLeftBorder_frontBound = 0;
        iRightBorder_frontBound = 0;
    } else if (xiClosest > xi.back()) {
        // both bounds are ahead of the lane but will be cut, i.e
        // the occupancy is empty
        return 0;
    } else {
        // regular computation of the front bound
        frontBound = constructBound(iPath_Obstacle, xiClosest, "front", xi, shPath, leftBorder, rightBorder,
                                    &iLeftBorder_frontBound, &iRightBorder_frontBound);
    }

    /*
     * determine if the closest reachable point is in the set of reachable lanelets
     */

    if (!frontBound.empty()) {
        *vert = vertice{0.5 * (frontBound[0].x + frontBound[1].x), 0.5 * (frontBound[0].y + frontBound[1].y)};
    } else {
        *vert = vertice{0.5 * (leftBorder.vertices[0].x + rightBorder.vertices[1].x),
                        0.5 * (leftBorder.vertices[0].y + rightBorder.vertices[1].y)};
    }

    size_t limit = min(iLeftBorder_frontBound, iRightBorder_frontBound);

    limit = getNextIndex(leftBorder.vertices, limit, "backward", leftBorder.distances);

    return limit;
}

polygon_type inflectionPointSegmentation(size_t iPath_Obstacle, double xiObstacle, double xiClosest, double xiFurthest,
                                         const shortestPath &shPath, const border &leftBorder,
                                         const border &rightBorder, std::vector<size_t> *reachableLanelets_ids,
                                         std::vector<vehicularLanelet *> &&assLanelets) {

    polygon_type vertices;
    // transform the path variable according to the obstacle's position, i.e.
    // such that xi is zero at the obstacle's position
    std::vector<double> xi(shPath.xi.size());

    for (size_t i = 0; i < shPath.xi.size(); i++) {
        xi[i] = shPath.xi[i] - shPath.xi[iPath_Obstacle] + xiObstacle;
    }

    bool closestReachable = true;

    // compute the front and final bound, but make sure xiClosest and xiFurthest
    // are within the current lane:
    // (if they are not and EXTEND_LANES, the front and last bound will be
    // constructed by extending the lane border as a straight line, else
    // the occupancy will start at the beginning or end at the end of the lane,
    // repsectively)
    size_t iLeftBorder_frontBound, iRightBorder_frontBound;
    std::vector<vertice> frontBound, finalBound;

    // front bound
    if (xiClosest < xi[0]) {

        // closest longitudinal reach is behind the lane
        iLeftBorder_frontBound = 0;
        iRightBorder_frontBound = 0;
    } else if (xiClosest > xi.back()) {
        // both bounds are ahead of the lane but will be cut, i.e
        // the occupancy is empty
        return vertices;
    } else {
        // regular computation of the front bound
        frontBound = constructBound(iPath_Obstacle, xiClosest, "front", xi, shPath, leftBorder, rightBorder,
                                    &iLeftBorder_frontBound, &iRightBorder_frontBound);
    }

    /*
     * determine if the closest reachable point is in the set of reachable lanelets
     */
    size_t limit = min(iLeftBorder_frontBound, iRightBorder_frontBound);
    size_t lanelet_idx = 0;
    int vert_index = assLanelets[lanelet_idx]->getLeftBorder().size() - 1;
    while (vert_index < (int)limit && lanelet_idx < assLanelets.size() - 1) {
        lanelet_idx++;
        vert_index += assLanelets[lanelet_idx]->getLeftBorder().size() - 1;
    }
    if (std::find((*reachableLanelets_ids).begin(), (*reachableLanelets_ids).end(),
                  assLanelets[lanelet_idx]->getId()) == (*reachableLanelets_ids).end()) {
        closestReachable = false; // closest point not reachable
    }

    size_t iLeftBorder_finalBound, iRightBorder_finalBound;
    // final bound
    if (xiFurthest < xi[0]) {
        // furthest longitudinal reach is behind the lane
        // both bounds are behind the lane but will be cut, i.e.
        // the occupancy is empty
        // std::cout << "Occupancy is behind lane. Empty occupancy" << std::endl;
        return vertices;
    } else if (xiFurthest > xi.back()) {
        // furthest longitudinal reach is ahead of the lane
        // std::cout << "Lane is not long enough in forward driving direction torepresent the whole occupancy until
        // furthest reach" << std::endl;

        iLeftBorder_finalBound = leftBorder.vertices.size() - 1;
        iRightBorder_finalBound = iLeftBorder_finalBound;
    } else {
        // regular computation of the final bound
        finalBound = constructBound(iPath_Obstacle, xiFurthest, "final", xi, shPath, leftBorder, rightBorder,
                                    &iLeftBorder_finalBound, &iRightBorder_finalBound);
    }

    // If the closest reachable point is not reachable determine if the furthest reachable point is in the set of
    // reachable lanelets.
    if (!closestReachable) {

        lanelet_idx = 0;
        vert_index = assLanelets[lanelet_idx]->getLeftBorder().size() - 1;
        size_t limit = std::max(iLeftBorder_finalBound, iRightBorder_finalBound);
        while (vert_index < (int)limit + 1 && lanelet_idx < assLanelets.size() - 1) {
            lanelet_idx++;
            vert_index += assLanelets[lanelet_idx]->getLeftBorder().size() - 1;
        }

        if (std::find((*reachableLanelets_ids).begin(), (*reachableLanelets_ids).end(),
                      assLanelets[lanelet_idx]->getId()) == (*reachableLanelets_ids).end()) {
            // closest and furthest reachable point are not reachable --> M2 is empty
            return vertices;
        } else {
            // loop until predecessor is not reachable

            iLeftBorder_frontBound = vert_index;
            iRightBorder_frontBound = vert_index;

            while (lanelet_idx >= 0) {
                iLeftBorder_frontBound -= assLanelets[lanelet_idx]->getLeftBorder().size() - 1;
                iRightBorder_frontBound -= assLanelets[lanelet_idx]->getLeftBorder().size() - 1;
                if (std::find((*reachableLanelets_ids).begin(), (*reachableLanelets_ids).end(),
                              assLanelets[lanelet_idx - 1]->getId()) == (*reachableLanelets_ids).end()) {
                    break;
                }
                lanelet_idx--;
            }

            frontBound.clear();
        }
    }

    // save the vertices array of the computed occupancy (clockwise-ordered)
    int i;

    int diff_left = std::max(((int)iLeftBorder_finalBound - (int)iLeftBorder_frontBound) + 1, 0);
    int diff_right = std::max(((int)iRightBorder_finalBound - (int)iRightBorder_frontBound) + 1, 0);

    vertices.outer().reserve(frontBound.size() + finalBound.size() + +diff_left + diff_right + 1);

    for (i = 0; i < (int)frontBound.size(); i++) {
        vertices.outer().emplace_back(point_type{frontBound[i].x, frontBound[i].y});
    }
    for (i = (int)iLeftBorder_frontBound; i <= (int)iLeftBorder_finalBound; i++) {
        vertices.outer().emplace_back(point_type{leftBorder.vertices[i].x, leftBorder.vertices[i].y});
    }
    for (i = 0; i < (int)finalBound.size(); i++) {
        vertices.outer().emplace_back(point_type{finalBound[i].x, finalBound[i].y});
    }
    for (i = (int)iRightBorder_finalBound; i >= int(iRightBorder_frontBound); i--) {
        vertices.outer().emplace_back(point_type{rightBorder.vertices[i].x, rightBorder.vertices[i].y});
    }

    if (frontBound.size() > 0) {
        vertices.outer().emplace_back(point_type{frontBound[0].x, frontBound[0].y});
    } else {
        vertices.outer().emplace_back(
            point_type{leftBorder.vertices[iLeftBorder_frontBound].x, leftBorder.vertices[iLeftBorder_frontBound].y});
    }
    vertices.outer().shrink_to_fit();

    polygon_type out;                               // to hold new geometry
    boost::geometry::simplify(vertices, out, 0.01); // very small epsilon value(vertices);
    boost::geometry::correct(out);

    if (out.outer().size() > 3) {
        return out;
    }

    return polygon_type({});
}

std::vector<vertice> constructBound(size_t iPath_Obstacle, double xiBound, std::string typeOfBound,
                                    const std::vector<double> &xi, const shortestPath &shPath, const border &leftBorder,
                                    const border &rightBorder, size_t *iLeftBorder_Bound, size_t *iRightBorder_Bound) {

    // construct the bound of the occupancy, such that xiBound is enclosed
    // (over-approximation):
    // (note that xiBound might be negative if backward driving is allowed)
    size_t j;

    if (xiBound >= xi[iPath_Obstacle]) {
        // follow the shortest path forwards until just before xiClosest is reached
        for (j = iPath_Obstacle; j < (xi.size() - 1); j++) {
            if (xi[j + 1] > xiBound) {
                // the bound is between the vertex j and the next vertex (j+1)
                break;
            }

            // else step forward to vertice (j+1)
        }
    } else // (xiBound - xiObstacle) < 0
    {
        // check if iPath_Obstacle is not at the beginning of the bound
        if (iPath_Obstacle > 0) {
            // follow the shortest path backwards until xiBound is passed
            for (j = (iPath_Obstacle - 1); j > 0; j--) {
                if (xi[j] < xiBound) {
                    // the bound is between vertex j and previous vertex (j+1),
                    // which is closer to the obstacle
                    break;
                }
                // else step back to vertex (j-1)
            }
        } else // iPath_Obstacle == 1
        {
            j = 0;
        }
    }

    // the bound is between the vertices j and (j+1):
    // set indexes on inner bound
    size_t iPath_Bound_j = j;
    size_t iInnerBound_Bound_j = shPath.indexBorder[iPath_Bound_j];

    // assign the inner bound at vertice j
    border innerBound, outerBound;
    if (shPath.side[iPath_Bound_j]) // i.e. left
    {
        innerBound = leftBorder;
        outerBound = rightBorder;
    } else // i.e. right
    {
        innerBound = rightBorder;
        outerBound = leftBorder;
    }

    // find the next (non-identical) vertex on the inner bound
    size_t iInnerBound_Bound_jplus1 =
        getNextIndex(innerBound.vertices, iInnerBound_Bound_j, "forward", innerBound.distances);

    //  distance on inner bound between vertex j and xiBound
    double distanceBound = xiBound - xi[iPath_Bound_j];

    // temporary fix for shortest path problem of jumping inner bound
    double boundDist = std::sqrt(
        std::pow(innerBound.vertices[iInnerBound_Bound_jplus1].x - innerBound.vertices[iInnerBound_Bound_j].x, 2.0) +
        std::pow(innerBound.vertices[iInnerBound_Bound_jplus1].y - innerBound.vertices[iInnerBound_Bound_j].y, 2.0));
    if (boundDist < distanceBound) {
        if (typeOfBound == "final") {
            /*
            size_t step = 0;
            while(boundDist < distanceBound)
            {
                    distanceBound -= distanceBound;
                    size_t temp = iInnerBound_Bound_jplus1;
                    iInnerBound_Bound_jplus1 = getNextIndex(innerBound.vertices, iInnerBound_Bound_j+step, "forward",
            innerBound.distances); if(iInnerBound_Bound_jplus1 == temp)
                    {
                            break;
                    }
                    boundDist = std::sqrt(std::pow(innerBound.vertices[iInnerBound_Bound_jplus1].x -
            innerBound.vertices[iInnerBound_Bound_j].x, 2.0) + std::pow(innerBound.vertices[iInnerBound_Bound_jplus1].y
            - innerBound.vertices[iInnerBound_Bound_j].y, 2.0)); step++;
            }
            */
            distanceBound = 0.99 * boundDist;
        } else {
            distanceBound = 0.99 * boundDist;
        }
    }

    // calculate the coordinates of xiBound on the inner bound
    // (vector equation: pointInnerBound = vertex(Bound_j) + lamda * vector)
    vertice vectorInnerBound;
    vectorInnerBound.x = innerBound.vertices[iInnerBound_Bound_jplus1].x - innerBound.vertices[iInnerBound_Bound_j].x;
    vectorInnerBound.y = innerBound.vertices[iInnerBound_Bound_jplus1].y - innerBound.vertices[iInnerBound_Bound_j].y;
    double lamdaInnerBound;
    if (std::pow(std::pow(vectorInnerBound.x, 2.0) + std::pow(vectorInnerBound.y, 2.0), 0.5) != 0) {
        lamdaInnerBound =
            distanceBound / (std::pow(std::pow(vectorInnerBound.x, 2.0) + std::pow(vectorInnerBound.y, 2.0), 0.5));
    } else {
        lamdaInnerBound = 0;
    }

    vertice pXiBound;
    pXiBound.x = innerBound.vertices[iInnerBound_Bound_j].x + lamdaInnerBound * vectorInnerBound.x;
    pXiBound.y = innerBound.vertices[iInnerBound_Bound_j].y + lamdaInnerBound * vectorInnerBound.y;

    // construct tangent at pXiBound
    vertice t;
    t.x = innerBound.vertices[iInnerBound_Bound_jplus1].x - innerBound.vertices[iInnerBound_Bound_j].x;
    t.y = innerBound.vertices[iInnerBound_Bound_jplus1].y - innerBound.vertices[iInnerBound_Bound_j].y;

    // construct normal vector to tangent at pXiBound
    vertice n;
    n.x = -t.y;
    n.y = t.x;

    // find vertex on outer bound, such that mu_j is the first
    // vertice in front of n in driving direction
    vertice mu_j;
    vertice temp;
    size_t iOuterBound_Bound_jplus1 = 0;
    for (j = iInnerBound_Bound_j; j < outerBound.vertices.size(); j++) {
        iOuterBound_Bound_jplus1 = j;
        mu_j = outerBound.vertices[iOuterBound_Bound_jplus1];
        // due to the specific orientation of n, mu_j is always on
        // the right of n to be in front in driving direction
        temp.x = pXiBound.x + n.x;
        temp.y = pXiBound.y + n.y;
        if (!(isLeft(pXiBound, temp, mu_j))) {
            break;
        }
    }

    // check if normal vector directs in the backward direction
    if (iInnerBound_Bound_j == iOuterBound_Bound_jplus1) {
        while (j > 0) {
            j--;
            mu_j = outerBound.vertices[j];
            // due to the specific orientation of n, mu_j is always on
            // the right of n to be in front in driving direction
            temp.x = pXiBound.x + n.x;
            temp.y = pXiBound.y + n.y;
            if (isLeft(pXiBound, temp, mu_j)) {
                break;
            }
            iOuterBound_Bound_jplus1 = j;
        }
    }

    size_t iOuterBound_Bound_j =
        getNextIndex(outerBound.vertices, iOuterBound_Bound_jplus1, "backward", outerBound.distances);

    // calculate projection of pXiBound on outer bound
    // (pXiOuterBound = pXiBound + alpha*n, where alpha is found by intersection
    // with outer bound)

    vertice temp2;
    temp2.x = outerBound.vertices[iOuterBound_Bound_jplus1].x - outerBound.vertices[iOuterBound_Bound_j].x;
    temp2.y = outerBound.vertices[iOuterBound_Bound_jplus1].y - outerBound.vertices[iOuterBound_Bound_j].y;

    double alpha = calcVectorIntersectionPointAlpha(pXiBound, n, outerBound.vertices[iOuterBound_Bound_j], temp2);

    vertice pXiOuterBound;
    pXiOuterBound.x = pXiBound.x + alpha * n.x;
    pXiOuterBound.y = pXiBound.y + alpha * n.y;

    std::vector<vertice> bound;
    if (typeOfBound == "front") {
        // the front bound is from the right to the left border at pBound
        // and continues at index (j+1) on the border
        if (shPath.side[iPath_Bound_j]) // i.e. left
        {
            bound.push_back(pXiOuterBound);
            bound.push_back(pXiBound);
            *iLeftBorder_Bound = iInnerBound_Bound_jplus1;
            *iRightBorder_Bound = iOuterBound_Bound_jplus1;
        } else // i.e. right
        {
            bound.push_back(pXiBound);
            bound.push_back(pXiOuterBound);
            *iLeftBorder_Bound = iOuterBound_Bound_jplus1;
            *iRightBorder_Bound = iInnerBound_Bound_jplus1;
        }
    } else if (typeOfBound == "final") {
        // the final bound is from the left to the right border at pBound
        // and runs until index j on the border
        if (shPath.side[iPath_Bound_j]) // i.e. left
        {
            bound.push_back(pXiBound);
            bound.push_back(pXiOuterBound);
            *iLeftBorder_Bound = iInnerBound_Bound_j;
            *iRightBorder_Bound = iOuterBound_Bound_j;
        } else // i.e. right
        {
            bound.push_back(pXiOuterBound);
            bound.push_back(pXiBound);
            *iLeftBorder_Bound = iOuterBound_Bound_j;
            *iRightBorder_Bound = iInnerBound_Bound_j;
        }
    }

    return bound;
}

mpolygon_t followCenterLine(lane *lanePtr, size_t &idx, double &minDist, double &maxDist, bool bounded, int finalId,
                            vertice boundVertice, bool frontInfinity) {

    const std::vector<vertice> &centerVertices = lanePtr->getCenterVertices();
    const std::vector<vertice> &leftBorderVertices = lanePtr->getLeftBorderVertices();
    const std::vector<vertice> &rightBorderVertices = lanePtr->getRightBorderVertices();
    const std::vector<double> &centerDistances = lanePtr->getCenterDistances();

    double dist = maxDist;

    size_t idx_back = idx;
    size_t idx_final = idx;

    std::vector<vertice> front;
    front.reserve(2);
    std::vector<vertice> final;
    final.reserve(2);

    vertice tempFinal;

    if (!frontInfinity) {
        if (dist < 0.0) {
            dist *= -1; // iterate backwards

            while (dist > 0.0 && idx_final > 0) {
                if (dist - centerDistances[idx_final] < 0) {
                    break;
                }
                dist -= centerDistances[idx_final];
                idx_final--;
            }
            if (dist > 0.0 && idx_final > 0) {
                // interpolate between two vertices
                double d_t = dist;
                double t = d_t / centerDistances[idx_final];
                tempFinal.x = (1 - t) * centerVertices[idx_final].x + t * centerVertices[idx_final - 1].x;
                tempFinal.y = (1 - t) * centerVertices[idx_final].y + t * centerVertices[idx_final - 1].y;
                vertice leftFinalBound =
                    closestPointOnLine(leftBorderVertices[idx_final], leftBorderVertices[idx_final - 1], tempFinal);
                vertice rightFinalBound =
                    closestPointOnLine(rightBorderVertices[idx_final], rightBorderVertices[idx_final - 1], tempFinal);

                idx_final--;

                final.emplace_back(leftFinalBound);
                final.emplace_back(rightFinalBound);
            }
        } else {
            while (dist > 0.0 && idx_final < centerVertices.size() - 1) {
                if (dist - centerDistances[idx_final + 1] < 0) {
                    break;
                }

                dist -= centerDistances[idx_final + 1];
                idx_final++;
            }
            if (dist > 0.0 && idx_final < centerVertices.size() - 1) {
                // interpolate between two vertices
                double d_t = dist;
                double t = d_t / centerDistances[idx_final + 1];
                tempFinal.x = (1 - t) * centerVertices[idx_final].x + t * centerVertices[idx_final + 1].x;
                tempFinal.y = (1 - t) * centerVertices[idx_final].y + t * centerVertices[idx_final + 1].y;
                vertice leftFinalBound =
                    closestPointOnLine(leftBorderVertices[idx_final], leftBorderVertices[idx_final + 1], tempFinal);
                vertice rightFinalBound =
                    closestPointOnLine(rightBorderVertices[idx_final], rightBorderVertices[idx_final + 1], tempFinal);

                final.emplace_back(leftFinalBound);
                final.emplace_back(rightFinalBound);
            }
        }
    }

    dist = minDist;

    vertice tempBack;

    if (dist < 0.0) {
        dist *= -1; // iterate backwards

        while (dist > 0.0 && idx_back > 0) {
            if (dist - centerDistances[idx_back] < 0) {
                break;
            }
            dist -= centerDistances[idx_back];
            idx_back--;
        }
        if (dist > 0.0 && idx_back > 0) {
            // interpolate between two vertices
            double d_t = dist;
            double t = d_t / centerDistances[idx_back];
            tempBack.x = (1 - t) * centerVertices[idx_back].x + t * centerVertices[idx_back - 1].x;
            tempBack.y = (1 - t) * centerVertices[idx_back].y + t * centerVertices[idx_back - 1].y;
            vertice leftFrontBound =
                closestPointOnLine(leftBorderVertices[idx_back], leftBorderVertices[idx_back - 1], tempBack);
            vertice rightFrontBound =
                closestPointOnLine(rightBorderVertices[idx_back], rightBorderVertices[idx_back - 1], tempBack);

            front.emplace_back(rightFrontBound);
            front.emplace_back(leftFrontBound);
        }
    } else {
        while (dist > 0.0 && idx_back < centerVertices.size() - 1) {

            if (dist - centerDistances[idx_back + 1] < 0) {
                break;
            }
            dist -= centerDistances[idx_back + 1];
            idx_back++;
        }
        if (dist > 0.0 && idx_back < centerVertices.size() - 1) {
            // interpolate between two vertices
            double d_t = dist;
            double t = d_t / centerDistances[idx_back + 1];
            tempBack.x = (1 - t) * centerVertices[idx_back].x + t * centerVertices[idx_back + 1].x;
            tempBack.y = (1 - t) * centerVertices[idx_back].y + t * centerVertices[idx_back + 1].y;
            vertice leftFrontBound =
                closestPointOnLine(leftBorderVertices[idx_back], leftBorderVertices[idx_back + 1], tempBack);
            vertice rightFrontBound =
                closestPointOnLine(rightBorderVertices[idx_back], rightBorderVertices[idx_back + 1], tempBack);

            idx_back++;

            front.emplace_back(rightFrontBound);
            front.emplace_back(leftFrontBound);
        }
    }

    mpolygon_t bounds;
    bounds.clear();

    if (bounded) {

        if (finalId < (int)idx_back) {
            if (finalId + 1 == (int)idx_back) {
                if (!front.empty()) {
                    double dist1 = std::sqrt(std::pow(tempBack.x - centerVertices[idx_back].x, 2.0) +
                                             std::pow(tempBack.y - centerVertices[idx_back].y, 2.0));
                    double dist2 = std::sqrt(std::pow(boundVertice.x - centerVertices[idx_back].x, 2.0) +
                                             std::pow(boundVertice.y - centerVertices[idx_back].y, 2.0));
                    if (dist1 < dist2) {
                        front.clear();
                        if (idx_back > 0) {
                            vertice leftFrontBound = closestPointOnLine(leftBorderVertices[idx_back],
                                                                        leftBorderVertices[idx_back - 1], boundVertice);
                            vertice rightFrontBound = closestPointOnLine(
                                rightBorderVertices[idx_back], rightBorderVertices[idx_back - 1], boundVertice);

                            front.emplace_back(rightFrontBound);
                            front.emplace_back(leftFrontBound);
                        }
                    }
                }
            } else {
                return bounds;
            }
        }
        if (!frontInfinity) {
            if (finalId <= (int)idx_final) {
                if (finalId == (int)idx_final) {
                    if (!final.empty()) {
                        double dist1 = std::sqrt(std::pow(tempBack.x - centerVertices[idx_final].x, 2.0) +
                                                 std::pow(tempBack.y - centerVertices[idx_final].y, 2.0));
                        double dist2 = std::sqrt(std::pow(boundVertice.x - centerVertices[idx_final].x, 2.0) +
                                                 std::pow(boundVertice.y - centerVertices[idx_final].y, 2.0));
                        if (dist1 > dist2) {
                            final.clear();

                            if (idx_final < leftBorderVertices.size() - 1) {
                                vertice leftFinalBound = closestPointOnLine(
                                    leftBorderVertices[idx_final], leftBorderVertices[idx_final + 1], boundVertice);
                                vertice rightFinalBound = closestPointOnLine(
                                    rightBorderVertices[idx_final], rightBorderVertices[idx_final + 1], boundVertice);

                                final.emplace_back(leftFinalBound);
                                final.emplace_back(rightFinalBound);
                            }
                        }
                    }
                } else {
                    idx_final = finalId;
                    final.clear();

                    vertice leftFinalBound = closestPointOnLine(leftBorderVertices[idx_final],
                                                                leftBorderVertices[idx_final + 1], boundVertice);
                    vertice rightFinalBound = closestPointOnLine(rightBorderVertices[idx_final],
                                                                 rightBorderVertices[idx_final + 1], boundVertice);

                    final.emplace_back(leftFinalBound);
                    final.emplace_back(rightFinalBound);
                }

                idx_final = finalId;
                final.clear();

                vertice leftFinalBound =
                    closestPointOnLine(leftBorderVertices[idx_final], leftBorderVertices[idx_final + 1], boundVertice);
                vertice rightFinalBound = closestPointOnLine(rightBorderVertices[idx_final],
                                                             rightBorderVertices[idx_final + 1], boundVertice);

                final.emplace_back(leftFinalBound);
                final.emplace_back(rightFinalBound);
            }
        }
    }

    int i;

    // construct complement of M3
    polygon_type frontBound, finalBound;

    int index;

    if (!leftBorderVertices.empty()) {
        frontBound.outer().resize(idx_back * 2 + front.size() + !leftBorderVertices.empty());
        index = 0;
        for (i = 0; i < (int)idx_back; i++) {
            frontBound.outer()[index] = point_type{leftBorderVertices[i].x, leftBorderVertices[i].y};
            index++;
        }
        for (i = (int)front.size() - 1; i >= 0; i--) {
            frontBound.outer()[index] = point_type{front[i].x, front[i].y};
            index++;
        }
        for (i = (int)idx_back - 1; i >= 0; i--) {
            frontBound.outer()[index] = point_type{rightBorderVertices[i].x, rightBorderVertices[i].y};
            index++;
        }

        frontBound.outer().back() = point_type{leftBorderVertices[0].x, leftBorderVertices[0].y};

        if (frontBound.outer().size() > 3) {
            polygon_type out;                                 // to hold new geometry
            boost::geometry::simplify(frontBound, out, 0.01); // very small epsilon value(vertices);
            boost::geometry::correct(out);
            bounds.push_back(out);
        }
    }

    if (!frontInfinity) {
        finalBound.outer().resize(2 + 2 * (leftBorderVertices.size() - (idx_final + 1)) + 1);

        index = 0;
        if (!final.empty()) {
            for (i = (int)final.size() - 1; i >= 0; i--) {
                finalBound.outer()[index] = point_type{final[i].x, final[i].y};
                index++;
            }
        } else {
            finalBound.outer()[index] = point_type{rightBorderVertices[idx_final].x, rightBorderVertices[idx_final].y};
            index++;
            finalBound.outer()[index] = point_type{leftBorderVertices[idx_final].x, leftBorderVertices[idx_final].y};
            index++;
        }
        for (i = (int)idx_final + 1; i < (int)leftBorderVertices.size(); i++) {
            finalBound.outer()[index] = point_type{leftBorderVertices[i].x, leftBorderVertices[i].y};
            index++;
        }
        for (i = (int)rightBorderVertices.size() - 1; i > (int)idx_final; i--) {
            finalBound.outer()[index] = point_type{rightBorderVertices[i].x, rightBorderVertices[i].y};
            index++;
        }
        if (!final.empty()) {
            finalBound.outer().back() = point_type{final[1].x, final[1].y};
        } else {
            finalBound.outer().back() = point_type{rightBorderVertices[idx_final].x, rightBorderVertices[idx_final].y};
        }
        if (finalBound.outer().size() > 3) {
            polygon_type out;                                 // to hold new geometry
            boost::geometry::simplify(finalBound, out, 0.01); // very small epsilon value(vertices);
            boost::geometry::correct(out);
            bounds.push_back(out);
        }
    }

    return bounds;
}

polygon_type followCenterLine(lane *lanePtr, size_t &idx, double &minDist, double &maxDist) {

    const std::vector<vertice> &centerVertices = lanePtr->getCenterVertices();
    const std::vector<vertice> &leftBorderVertices = lanePtr->getLeftBorderVertices();
    const std::vector<vertice> &rightBorderVertices = lanePtr->getRightBorderVertices();
    const std::vector<double> &centerDistances = lanePtr->getCenterDistances();

    double dist = maxDist;

    size_t idx_back = idx;
    size_t idx_final = idx;

    std::vector<vertice> front;
    front.reserve(2);
    std::vector<vertice> final;
    final.reserve(2);

    int i; // iterator

    vertice tempFinal;

    if (dist < 0.0) {

        dist *= -1; // iterate backwards

        while (dist > 0.0 && idx_final > 0) {
            if (dist - centerDistances[idx_final] < 0) {
                break;
            }
            dist -= centerDistances[idx_final];
            idx_final--;
        }
        if (dist > 0.0 && idx_final > 0) {
            // interpolate between two vertices
            double d_t = dist;
            double t = d_t / centerDistances[idx_final];
            tempFinal.x = (1 - t) * centerVertices[idx_final].x + t * centerVertices[idx_final - 1].x;
            tempFinal.y = (1 - t) * centerVertices[idx_final].y + t * centerVertices[idx_final - 1].y;
            vertice leftFinalBound =
                closestPointOnLine(leftBorderVertices[idx_final - 1], leftBorderVertices[idx_final], tempFinal);
            vertice rightFinalBound =
                closestPointOnLine(rightBorderVertices[idx_final - 1], rightBorderVertices[idx_final], tempFinal);

            idx_final--;

            final.emplace_back(leftFinalBound);
            final.emplace_back(rightFinalBound);
        }
    } else {
        while (dist > 0.0 && idx_final < centerVertices.size() - 1) {
            if (dist - centerDistances[idx_final + 1] < 0) {
                break;
            }

            dist -= centerDistances[idx_final + 1];
            idx_final++;
        }
        if (dist > 0.0 && idx_final < centerVertices.size() - 1) {
            // interpolate between two vertices
            double d_t = dist;
            double t = d_t / centerDistances[idx_final + 1];
            tempFinal.x = (1 - t) * centerVertices[idx_final].x + t * centerVertices[idx_final + 1].x;
            tempFinal.y = (1 - t) * centerVertices[idx_final].y + t * centerVertices[idx_final + 1].y;
            vertice leftFinalBound =
                closestPointOnLine(leftBorderVertices[idx_final], leftBorderVertices[idx_final + 1], tempFinal);
            vertice rightFinalBound =
                closestPointOnLine(rightBorderVertices[idx_final], rightBorderVertices[idx_final + 1], tempFinal);

            final.emplace_back(leftFinalBound);
            final.emplace_back(rightFinalBound);
        }
    }

    dist = minDist;

    vertice tempBack;

    if (dist < 0.0) {

        dist *= -1; // iterate backwards

        while (dist > 0.0 && idx_back > 0) {
            if (dist - centerDistances[idx_back] < 0) {
                break;
            }

            dist -= centerDistances[idx_back];
            idx_back--;
        }
        if (dist > 0.0 && idx_back > 0) {
            // interpolate between two vertices
            double d_t = dist;
            double t = d_t / centerDistances[idx_back];
            tempBack.x = (1 - t) * centerVertices[idx_back].x + t * centerVertices[idx_back - 1].x;
            tempBack.y = (1 - t) * centerVertices[idx_back].y + t * centerVertices[idx_back - 1].y;
            vertice leftFrontBound =
                closestPointOnLine(leftBorderVertices[idx_back - 1], leftBorderVertices[idx_back], tempBack);
            vertice rightFrontBound =
                closestPointOnLine(rightBorderVertices[idx_back - 1], rightBorderVertices[idx_back], tempBack);

            front.emplace_back(rightFrontBound);
            front.emplace_back(leftFrontBound);
        }
    } else {

        while (dist > 0.0 && idx_back < centerVertices.size() - 1) {
            if (dist - centerDistances[idx_back + 1] < 0) {
                break;
            }
            dist -= centerDistances[idx_back + 1];
            idx_back++;
        }
        if (dist > 0.0 && idx_back < centerVertices.size() - 1) {
            // interpolate between two vertices
            double d_t = dist;
            double t = d_t / centerDistances[idx_back + 1];
            tempBack.x = (1 - t) * centerVertices[idx_back].x + t * centerVertices[idx_back + 1].x;
            tempBack.y = (1 - t) * centerVertices[idx_back].y + t * centerVertices[idx_back + 1].y;
            vertice leftFrontBound =
                closestPointOnLine(leftBorderVertices[idx_back], leftBorderVertices[idx_back + 1], tempBack);
            vertice rightFrontBound =
                closestPointOnLine(rightBorderVertices[idx_back], rightBorderVertices[idx_back + 1], tempBack);

            idx_back++;

            front.emplace_back(rightFrontBound);
            front.emplace_back(leftFrontBound);
        }
    }

    polygon_type polygon;
    polygon.outer().resize(front.size() + 2 * ((idx_final - idx_back) + 1) + final.size() + 1);
    size_t index = 0;

    for (i = 0; i < (int)front.size(); i++) {
        polygon.outer()[index] = point_type{front[i].x, front[i].y};
        index++;
    }
    for (i = idx_back; i <= (int)idx_final; i++) {
        polygon.outer()[index] = point_type{leftBorderVertices[i].x, leftBorderVertices[i].y};
        index++;
    }
    for (i = 0; i < (int)final.size(); i++) {
        polygon.outer()[index] = point_type{final[i].x, final[i].y};
        index++;
    }
    for (i = idx_final; i >= (int)idx_back; i--) {
        polygon.outer()[index] = point_type{rightBorderVertices[i].x, rightBorderVertices[i].y};
        index++;
    }
    polygon.outer().back() = polygon.outer().front();

    return polygon;
}

polygon_type calculateBslack(vehicularLanelet *lanelet, bool left, double dSlack) {

    linestring_t border_lineString;

    std::vector<vertice> laneletBorder;

    if (left) {
        laneletBorder = lanelet->getLeftBorder();
    } else {
        laneletBorder = lanelet->getRightBorder();
    }

    border_lineString.resize(laneletBorder.size());
    for (size_t i = 0; i < laneletBorder.size(); i++) {
        border_lineString[i] = point_type{laneletBorder[i].x, laneletBorder[i].y};
    }

    linestring_t out;                                         // to hold new geometry
    boost::geometry::simplify(border_lineString, out, 0.001); // very small epsilon value(vertices);
    boost::geometry::unique(out);
    boost::geometry::correct(out);

    // Declare strategies
    boost::geometry::strategy::buffer::distance_symmetric<double> distance_strategy(dSlack);
    boost::geometry::strategy::buffer::join_round join_strategy;
    boost::geometry::strategy::buffer::end_round end_strategy;
    boost::geometry::strategy::buffer::point_circle circle_strategy;
    boost::geometry::strategy::buffer::side_straight side_strategy;

    // Declare output
    mpolygon_t result;

    // Create the buffer of a linestring
    boost::geometry::buffer(out, result, distance_strategy, side_strategy, join_strategy, end_strategy,
                            circle_strategy);

    // Declare output
    mpolygon_t result1;

    polygon_type buffered_poly;
    boost::geometry::simplify(result[0], buffered_poly, 0.001); // very small epsilon value(vertices);
    boost::geometry::unique(buffered_poly);
    boost::geometry::correct(buffered_poly);

    boost::geometry::intersection(buffered_poly, lanelet->getOuterPolygon(), result1);

    if (!result1.empty()) {
        return result1[0];
    }
    return polygon_type({});
}

bool verifyTrajectory(std::vector<obstacle *> *obstacles, EgoVehicle *egoCar) {
    bool safe = true;

    std::vector<std::vector<occTypes>> egoOccupancyMatrix = egoCar->getVehicleObj().getOccupancyMatrix();

#pragma omp parallel for schedule(guided) reduction(min : safe) // if a thread recognizes a collision --> safe = false
    for (size_t idx = 0; idx < obstacles->size(); idx++) {
        std::vector<std::vector<occTypes>> occupancyMatrix = (*obstacles)[idx]->getOccupancyMatrix();
        for (size_t i = 0; i < occupancyMatrix.size(); i++) {
            for (size_t k = 0; k < occupancyMatrix[i].size(); k++) {
                for (size_t l = 0; l < occupancyMatrix[i][k].vertices.size(); l++) {
                    if (!egoOccupancyMatrix[i].empty()) {
                        for (size_t m = 0; m < egoOccupancyMatrix[i].size(); m++) {
                            if (!egoOccupancyMatrix[i][m].vertices.empty()) {
                                if (boost::geometry::intersects(occupancyMatrix[i][k].vertices[l],
                                                                egoOccupancyMatrix[i][m].vertices[0])) {
                                    // std::cout << "not ok beacause of obstacle " << (*obstacles)[idx]->getId() << " at
                                    // timestep " << 0.1*i  << " - " << 0.1*(i+1) << std::endl;
                                    safe = false;
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    return safe;
}

bool illegalOccupancy(std::vector<vehicularLanelet *> lanelets, std::vector<size_t> *reachableLanelets_ids,
                      polygon_type occ, polygon_type obstShape) {
    if (boost::geometry::intersects(occ, obstShape)) {
        return false;
    }

    for (size_t i = 0; i < lanelets.size(); i++) {
        // fix to avoid pointer of pointer (does not work with pybind)
        vehicularLanelet *lanelet_temp = lanelets[i];
        polygon_type polygon_temp;
        if (!lanelet_temp->getLeftBorder().empty()) {
            polygon_temp.outer().resize(lanelet_temp->getLeftBorder().size() * 2 + 1);
            int v_iter;
            int idx_poly = 0;
            for (v_iter = 0; v_iter < lanelet_temp->getLeftBorder().size(); v_iter++) {
                polygon_temp.outer()[idx_poly] =
                    point_type{lanelet_temp->getLeftBorder()[v_iter].x, lanelet_temp->getLeftBorder()[v_iter].y};
                idx_poly++;
            }
            for (v_iter = lanelet_temp->getRightBorder().size() - 1; v_iter >= 0; v_iter--) {
                polygon_temp.outer()[idx_poly] =
                    point_type{lanelet_temp->getRightBorder()[v_iter].x, lanelet_temp->getRightBorder()[v_iter].y};
                idx_poly++;
            }
            polygon_temp.outer()[idx_poly] =
                point_type{lanelet_temp->getLeftBorder()[0].x, lanelet_temp->getLeftBorder()[0].y};
        }
        // boost::geometry::intersects(occ, lanelets[i]->getOuterPolygon())

        if (boost::geometry::intersects(occ, polygon_temp)) {

            if (!lanelets[i]->getAdjacentLeft().empty()) {
                if (std::find(reachableLanelets_ids->begin(), reachableLanelets_ids->end(),
                              lanelets[i]->getAdjacentLeft()[0]->getId()) != reachableLanelets_ids->end()) {
                    return false;
                }
            }

            if (!lanelets[i]->getAdjacentRight().empty()) {
                if (std::find(reachableLanelets_ids->begin(), reachableLanelets_ids->end(),
                              lanelets[i]->getAdjacentRight()[0]->getId()) != reachableLanelets_ids->end()) {
                    return false;
                }
            }
        }
    }
    return true;
}

mpolygon_t bSlack_of_union(mpolygon_t &unionLanelets, double d_slack) {

    mpolygon_t w_forbidden;

    boost::geometry::strategy::buffer::join_round join_strategy;
    boost::geometry::strategy::buffer::end_round end_strategy;
    boost::geometry::strategy::buffer::point_circle circle_strategy;
    boost::geometry::strategy::buffer::side_straight side_strategy;

    size_t i;

    for (i = 0; i < unionLanelets.size(); i++) {

        if (!unionLanelets[i].outer().empty()) {
            linestring_t border_lineString;

            border_lineString.resize(unionLanelets[i].outer().size());
            for (size_t j = 0; j < unionLanelets[i].outer().size(); j++) {
                border_lineString[j] = unionLanelets[i].outer()[j];
            }

            // Declare strategies
            boost::geometry::strategy::buffer::distance_symmetric<double> distance_strategy_slack(d_slack);

            // Declare output
            mpolygon_t result, result_intersection;

            // Create the buffer of a linestring
            boost::geometry::buffer(border_lineString, result, distance_strategy_slack, side_strategy, join_strategy,
                                    end_strategy, circle_strategy);

            boost::geometry::intersection(unionLanelets[i], result, result_intersection);

            w_forbidden.insert(std::end(w_forbidden), std::begin(result_intersection), std::end(result_intersection));
        }

        for (size_t k = 0; k < unionLanelets[i].inners().size(); k++) {
            linestring_t border_lineString_inner;

            border_lineString_inner.resize(unionLanelets[i].inners()[k].size());
            for (size_t j = 0; j < unionLanelets[i].inners()[k].size(); j++) {
                border_lineString_inner[j] = unionLanelets[i].inners()[k][j];
            }

            // Declare output
            mpolygon_t result, result_intersection;

            // Declare strategies
            boost::geometry::strategy::buffer::distance_symmetric<double> distance_strategy_slack(1.0);

            // Create the buffer of a linestring
            boost::geometry::buffer(border_lineString_inner, result, distance_strategy_slack, side_strategy,
                                    join_strategy, end_strategy, circle_strategy);

            boost::geometry::intersection(unionLanelets[i], result, result_intersection);

            w_forbidden.insert(std::end(w_forbidden), std::begin(result_intersection), std::end(result_intersection));
        }
    }

    return w_forbidden;
}

void manageSpeedingFactor(vehicle *vehicleObj) {
    /*
     * Manage constr_max_speed (maximum speed of obstacle):
     * if speed of obstacle is higher than the speed limit * speeding
     * factor, increase speeding factor
     */
    if (!(vehicleObj->getInLane().empty())) {
        if ((vehicleObj->getVelocity() + vehicleObj->getVelocityError()) >
            (vehicleObj->getInLane().front()->getMaxSpeedLimit() * (1 + vehicleObj->getSpeedingFactor()))) {

            std::cout << "id: " << vehicleObj->getId()
                      << "this->getVelocity() + this->getVelocityError(): " << vehicleObj->getVelocity()
                      << " v: " << vehicleObj->getVelocityError()
                      << " lvamx: " << vehicleObj->getInLane().front()->getMaxSpeedLimit() << std::endl;

            double speedingFactor_currently = ((vehicleObj->getVelocity() + vehicleObj->getVelocityError()) /
                                               vehicleObj->getInLane().front()->getMaxSpeedLimit()) -
                                              1;

            vehicleObj->setSpeedingFactor(speedingFactor_currently);
            vehicleObj->setViolatedCvmaxLane(true); // set flag for violation of speedlimit constraint
        }
    }
}

bool checkInLanelet(vehicle *vehicleObj, std::vector<vehicularLanelet *> inLanelet,
                    std::vector<vehicularLanelet *> &lanelets, timeStruct &timeInterval, mpolygon_t verticesM1) {
    // no M2 nor M3 calc if obstacle is not in a lanelet
    if (inLanelet.empty()) {
        // return M1 occupancies if obstacle is in road network (but not in a lanelet with approx. same orientation)
        if (lanelets.empty() || vehicleObj->getInRoadNetwork()) {
            if (vehicleObj->getInRoadNetwork()) {
                vehicleObj->setNoInitialLanelet(true);
            }

            size_t timeLength = round((timeInterval.ending - timeInterval.startingTime) / timeInterval.timeStep);

            std::vector<std::vector<occTypes>> occMatrix = vehicleObj->getOccupancyMatrix();
            occMatrix.resize(timeLength);

            timeStruct tInterval;
            for (size_t k = 0; k < timeLength; k++) {
                occMatrix[k].resize(1);
                tInterval.startingTime = timeInterval.startingTime + timeInterval.timeStep * k;
                tInterval.timeStep = timeInterval.timeStep;
                tInterval.ending = timeInterval.startingTime + (k + 1) * timeInterval.timeStep;
                occMatrix[k][0].timeInterval = tInterval;
                if (vehicleObj->getCompute_Occ_M1()) {
                    occMatrix[k][0].vertices.emplace_back(verticesM1[k]);
                } else {
                    occMatrix[k][0].vertices.emplace_back(polygon_type{});
                }
            }
            vehicleObj->setOccupancyMatrix(std::move(occMatrix));
            Journal::getJournal()->addLog("Obstacle " + std::to_string(vehicleObj->getId()) +
                                          " is not in Lane. Only considering M1.");

        } else {
            Journal::getJournal()->addLog("Obstacle " + std::to_string(vehicleObj->getId()) +
                                          " is not in a Lane. This object is not considered.");
        }
        return true;
    }
}

std::vector<size_t> manageLaneChange(vehicle *vehicleObj, bool flip, std::vector<lane *> &reachableLanes,
                                     std::vector<vehicularLanelet *> &inLanelet, std::vector<lane *> &flippedLanes,
                                     std::vector<lane *> &lanes) {
    std::vector<size_t> reachableLanelets_ids;

    // only considering lane flipping if constr_no_lane_change is disabled or obstacle is solely in lanelets
    // with opposite driving direction
    if (flip || !vehicleObj->getConstrNoLaneChange()) {
        // flip lane functionality
        for (size_t i = 0; i < inLanelet.size(); i++) {

            double laneletOrientation = calcAngleOfVerticesAtPosition(
                inLanelet[i]->getCenterVertices(), vertice{vehicleObj->getXpos(), vehicleObj->getYpos()});

            // flip lane if difference of orientation is larger than pi/2
            if (M_PI - std::abs(std::abs(vehicleObj->getOrientation() - laneletOrientation) - M_PI) > M_PI / 2) {

                if (inLanelet[i]->getAdjacentLeft().size() > 0 && inLanelet[i]->getAdjacentLeftDir() == "opposite") {
                    std::vector<lane *> laneletLanes = findLaneByLanelet(lanes, inLanelet[i]->getId());
                    inLanelet.emplace_back(inLanelet[i]->getAdjacentLeft()[0]);
                    for (size_t k = 0; k < laneletLanes.size(); k++) {
                        lane *tempPointer = laneletLanes[k];
                        for (size_t j = 0; j < tempPointer->getAssLanelets().size(); j++) {
                            reachableLanelets_ids.emplace_back(tempPointer->getAssLanelets()[j]->getId());
                        }

                        lane *temp = flipLane(tempPointer);
                        flippedLanes.emplace_back(temp);
                        reachableLanes.emplace_back(flippedLanes.back());
                        Journal::getJournal()->addLog("lane " + std::to_string(tempPointer->getId()) +
                                                      " flipped for obstacle " + std::to_string(vehicleObj->getId()) +
                                                      " in lanelet " + std::to_string(inLanelet[i]->getId()));
                    }
                }
                inLanelet.erase(inLanelet.begin() + i);
            } else if (!vehicleObj->getConstrNoLaneChange()) {
                // if constr_no_lane_change is false the vehicle can change to a adjacent lane with opposite
                // direction
                if (inLanelet[i]->getAdjacentLeft().size() > 0 && inLanelet[i]->getAdjacentLeftDir() == "opposite") {
                    std::vector<lane *> laneletLanes =
                        findLaneByLanelet(lanes, inLanelet[i]->getAdjacentLeft()[0]->getId());
                    for (size_t k = 0; k < laneletLanes.size(); k++) {
                        lane *tempPointer = laneletLanes[k];
                        for (size_t j = 0; j < tempPointer->getAssLanelets().size(); j++) {
                            reachableLanelets_ids.emplace_back(tempPointer->getAssLanelets()[j]->getId());
                        }

                        lane *temp = flipLane(tempPointer);
                        flippedLanes.emplace_back(temp);

                        reachableLanes.emplace_back(flippedLanes.back());
                        Journal::getJournal()->addLog("lane " + std::to_string(tempPointer->getId()) +
                                                      " flipped for obstacle " + std::to_string(vehicleObj->getId()) +
                                                      " in lanelet " + std::to_string(inLanelet[i]->getId()));
                    }
                }
            }
        }
    }

    return reachableLanelets_ids;
}

std::vector<size_t> findLaneletsFromCurrent(std::vector<vehicularLanelet *> currentLanelets) {
    std::vector<size_t> new_reachable_lanelets_ids;

    for (size_t j = 0; j < currentLanelets.size(); j++) {
        new_reachable_lanelets_ids.emplace_back(currentLanelets[j]->getId());
        // find successors based on occupancyCalculation::findAllReachableLaneletsAndLanes
        std::vector<vehicularLanelet *> stack;
        stack.emplace_back(currentLanelets[j]);
        vehicularLanelet *laneletPointer;
        while (!stack.empty()) {
            laneletPointer = stack.back();
            stack.pop_back();
            if (!laneletPointer->getSuccessors().empty()) {
                for (size_t k = 0; k < laneletPointer->getSuccessors().size(); k++) {
                    new_reachable_lanelets_ids.emplace_back(laneletPointer->getSuccessors()[k]->getId());
                    stack.emplace_back(laneletPointer->getSuccessors()[k]);
                    Journal::getJournal()->addLog("lanelet " +
                                                  std::to_string(laneletPointer->getSuccessors()[k]->getId()) +
                                                  " is added to egoVehicle_lanelets_ids which has now size of " +
                                                  std::to_string(new_reachable_lanelets_ids.size()));
                }
            }
        }
    }

    return new_reachable_lanelets_ids;
}

void manageIntersectionEgo(vehicle *vehicleObj, std::deque<polygon_type> intersection, size_t col, size_t row,
                           std::vector<std::vector<occTypes>> &occMatrix, mpolygon_t verticesM3, lane *reachableLane,
                           mpolygon_t polygonShape) {

    std::deque<polygon_type> intersectionWithM3;
    std::vector<size_t> reachableLanelets_ids = vehicleObj->getReachableLanes();
    double minimalSize = vehicleObj->getGeoShape().getLength() * vehicleObj->getGeoShape().getWidth();

    vehicleObj->setOccType(3);

    // intersect with M3. Currently done by intersection with the complement of M3 due to buggy
    // difference function (boost)
    for (size_t m = 0; m < verticesM3.size(); m++) {

        boost::geometry::intersection(intersection[0], verticesM3[m], intersectionWithM3);
        Journal::getJournal()->addLog("After intersecting M1, M2, and M3: Is output1 empty? " +
                                      boost::lexical_cast<std::string>(intersectionWithM3.empty()) +
                                      " (at m = " + std::to_string(m) + ")");

        if (!intersectionWithM3.empty()) {
            bool illegal = false;
            if (boost::geometry::area(intersectionWithM3[0]) < minimalSize) {
                illegal = illegalOccupancy(reachableLane->getAssLanelets(), &reachableLanelets_ids,
                                           intersectionWithM3[0], polygonShape[0]);
            }
            if (!illegal) {
                occMatrix[col][row].vertices.emplace_back(intersectionWithM3[0]);
                Journal::getJournal()->addLog("output1 is saved as occupancy with area of " +
                                              std::to_string(boost::geometry::area(intersectionWithM3[0])));

            } else {
                occMatrix[col][row].vertices.emplace_back(polygon_type{});
            }
        } else {
            occMatrix[col][row].vertices.emplace_back(polygon_type{});
        }
    }
}

void checkPolygons(lane *reachableLane, polygon_type verticeM1, polygon_type verticeM2) {
    boost::geometry::validity_failure_type failure;

    boost::geometry::correct(verticeM1);
    boost::geometry::correct(verticeM2);

    if (!boost::geometry::is_valid(verticeM1, failure)) {
        Journal::getJournal()->addLog("failure: " + std::to_string(failure));
        Journal::getJournal()->addLog("Not valid M1");

        for (size_t f = 0; f < verticeM1.outer().size(); f++) {
            Journal::getJournal()->addLog(std::to_string(verticeM1.outer()[f].x()) + " " +
                                          std::to_string(verticeM1.outer()[f].y()));
        }
    }

    if (!boost::geometry::is_valid(verticeM2, failure)) {
        Journal::getJournal()->addLog("failure: " + std::to_string(failure));
        Journal::getJournal()->addLog("Not valid M2");

        if (!boost::geometry::is_valid(reachableLane->getOuterPolygon(), failure)) {
            Journal::getJournal()->addLog("lane not ok");
        }

        for (size_t f = 0; f < verticeM2.outer().size(); f++) {
            Journal::getJournal()->addLog(std::to_string(verticeM2.outer()[f].x()) + " " +
                                          std::to_string(verticeM2.outer()[f].y()));
        }
    }
}

std::vector<std::vector<vertice>> getIntersectedOccupancyPedestrian(pedestrian *pedestrianObj, timeStruct &timeInterval,
                                                                    double t_vmax, mpolygon_t accOcc,
                                                                    mpolygon_t velOcc) {
    // get time interval properties
    float ts = timeInterval.startingTime;
    float dt = timeInterval.timeStep;
    float tf = timeInterval.ending;
    size_t numTimeIntervals = round((tf - ts) / dt);
    std::vector<std::vector<vertice>> dynOcc;

    dynOcc.resize(numTimeIntervals);
    for (size_t i = 0; i < numTimeIntervals; i++) {
        std::vector<vertice> dynOcc_i;
        if ((ts + i * dt <= t_vmax) && accOcc[i].outer().size() != 0) {

            std::vector<point_type> const &points = accOcc[i].outer();
            dynOcc_i.resize(points.size());
            size_t idx = 0;
            for (std::vector<point_type>::size_type it = 0; it < points.size(); ++it) {
                vertice temp;
                temp.x = double(get<0>(points[it]));
                temp.y = double(get<1>(points[it]));
                dynOcc_i[idx] = temp;
                idx++;
            }
        } else if (accOcc[i].outer().size() != 0 && velOcc[i].outer().size() != 0) {
            std::deque<polygon_type> output;
            boost::geometry::intersection(accOcc[i], velOcc[i], output);

            if (output.size() != 0) {
                std::vector<point_type> const &points = output[0].outer();
                dynOcc_i.resize(points.size());
                size_t idx = 0;
                for (std::vector<point_type>::size_type it = 0; it < points.size(); ++it) {
                    vertice temp;
                    temp.x = double(get<0>(points[it]));
                    temp.y = double(get<1>(points[it]));
                    dynOcc_i[idx] = temp;
                    idx++;
                }
            } else {
                std::cout << "something went wrong" << std::endl;
            }
        } else {
            std::runtime_error("Error");
        }
        // translate and rotate vertices according to the pedestrian's position and orientation
        dynOcc[i] = rotateAndTranslateVertices(dynOcc_i, vertice{pedestrianObj->getXpos(), pedestrianObj->getYpos()},
                                               pedestrianObj->getOrientation());
    }

    return dynOcc;
}
vehicularLanelet *getClosestLaneletPedestrian(std::vector<vehicularLanelet *> &lanelets,
                                              std::vector<vehicularLanelet *> &inLanelet, vertice pos) {
    vertice pLambda;
    double shortest_dist = 99999;
    double cur_dist;
    vehicularLanelet *closestLanelet = 0;

    if (inLanelet.empty()) {
        for (size_t j = 0; j < lanelets.size(); j++) {
            for (size_t idx = 0; idx < lanelets[j]->getLeftBorder().size() - 1; idx++) {
                pLambda =
                    closestPointOnLine(lanelets[j]->getLeftBorder()[idx], lanelets[j]->getLeftBorder()[idx + 1], pos);
                cur_dist = std::sqrt(std::pow((pLambda.x - pos.x), 2.0) + std::pow((pLambda.y - pos.y), 2.0));
                if (cur_dist < shortest_dist) {
                    shortest_dist = cur_dist;
                    closestLanelet = lanelets[j];
                }
                pLambda =
                    closestPointOnLine(lanelets[j]->getRightBorder()[idx], lanelets[j]->getRightBorder()[idx + 1], pos);
                cur_dist = std::sqrt(std::pow((pLambda.x - pos.x), 2.0) + std::pow((pLambda.y - pos.y), 2.0));
                if (cur_dist < shortest_dist) {
                    shortest_dist = cur_dist;
                    closestLanelet = lanelets[j];
                }
            }
        }
    } else {
        // use lanelet with minimal curvature
        if (inLanelet.size() > 1) {
            double min_curvature = 0;
            bool init = true;

            for (size_t lanelet_iter = 0; lanelet_iter < inLanelet.size(); lanelet_iter++) {
                if (inLanelet[lanelet_iter]->getRightBorder().size() > 2) {
                    double curvature = curvatureOfPoints(
                        inLanelet[lanelet_iter]->getRightBorder().front(),
                        inLanelet[lanelet_iter]
                            ->getRightBorder()[inLanelet[lanelet_iter]->getRightBorder().size() / 2.0],
                        inLanelet[lanelet_iter]->getRightBorder().back());
                    if (curvature < min_curvature || init) {
                        min_curvature = curvature;
                        init = false;
                        closestLanelet = inLanelet[lanelet_iter];
                    }
                } else {
                    init = false;
                    closestLanelet = inLanelet[lanelet_iter];
                    break;
                }
            }
        } else {
            closestLanelet = inLanelet.front();

            for (size_t idx = 0; idx < closestLanelet->getLeftBorder().size() - 1; idx++) {
                pLambda = closestPointOnLine(closestLanelet->getLeftBorder()[idx],
                                             closestLanelet->getLeftBorder()[idx + 1], pos);
                cur_dist = std::sqrt(std::pow((pLambda.x - pos.x), 2.0) + std::pow((pLambda.y - pos.y), 2.0));
                if (cur_dist < shortest_dist) {
                    shortest_dist = cur_dist;
                }
                pLambda = closestPointOnLine(closestLanelet->getRightBorder()[idx],
                                             closestLanelet->getRightBorder()[idx + 1], pos);
                cur_dist = std::sqrt(std::pow((pLambda.x - pos.x), 2.0) + std::pow((pLambda.y - pos.y), 2.0));
                if (cur_dist < shortest_dist) {
                    shortest_dist = cur_dist;
                }
            }
        }
    }

    return closestLanelet;
}

vehicularLanelet *getAdjacentPointer(vehicularLanelet *closestLanelet, std::string direction) {
    std::vector<vehicularLanelet *> adjPointer;
    std::string dir;
    int right;

    if (direction == "right") {
        adjPointer = closestLanelet->getAdjacentRight();
        dir = closestLanelet->getAdjacentRightDir();
        right = 1;
    } else {
        adjPointer = closestLanelet->getAdjacentLeft();
        dir = closestLanelet->getAdjacentLeftDir();
        right = 0;
    }

    if (dir != "same") {
        right = (direction == "right") ? 0 : 1;
    }

    vehicularLanelet *adjacentPointer = closestLanelet;

    while (adjPointer.size() > 0) {

        if (right == 1) {
            dir = adjPointer[0]->getAdjacentRightDir();
            adjacentPointer = adjPointer[0];
            adjPointer = adjPointer[0]->getAdjacentRight();
        } else {
            dir = adjPointer[0]->getAdjacentLeftDir();
            adjacentPointer = adjPointer[0];
            adjPointer = adjPointer[0]->getAdjacentLeft();
        }
    }

    return adjacentPointer;
}

vertice getClosestVertice(vehicularLanelet *adjPointer, std::string direction, vertice pos) {
    std::vector<vehicularLanelet *> adj1;
    std::vector<vertice> adj1_border;
    std::vector<vertice> adj2_border;
    double shortest_dist = 99999;
    double cur_dist;
    vertice pLambda;
    vertice closest_vert = vertice{0, 0};

    if (direction == "right") {
        adj1 = adjPointer->getAdjacentRight();
        adj1_border = adjPointer->getRightBorder();
        adj2_border = adjPointer->getLeftBorder();
    } else {
        adj1 = adjPointer->getAdjacentLeft();
        adj1_border = adjPointer->getLeftBorder();
        adj2_border = adjPointer->getRightBorder();
    }

    if (adj1.size() == 0) {
        // compute closest point on lanelet boundary
        for (size_t idx = 0; idx < adj1_border.size() - 1; idx++) {
            pLambda = closestPointOnLine(adj1_border[idx], adj1_border[idx + 1], pos);
            cur_dist = std::sqrt(std::pow((pLambda.x - pos.x), 2.0) + std::pow((pLambda.y - pos.y), 2.0));
            if (cur_dist < shortest_dist) {
                shortest_dist = cur_dist;
                closest_vert = pLambda;
            }
        }
    } else {
        // compute closest point on lanelet boundary
        for (size_t idx = 0; idx < adj2_border.size() - 1; idx++) {
            pLambda = closestPointOnLine(adj2_border[idx], adj2_border[idx + 1], pos);
            cur_dist = std::sqrt(std::pow((pLambda.x - pos.x), 2.0) + std::pow((pLambda.y - pos.y), 2.0));
            if (cur_dist < shortest_dist) {
                shortest_dist = cur_dist;
                closest_vert = pLambda;
            }
        }
    }

    return closest_vert;
}
