/*
 * Circle.cpp
 *
 *  Created on: Jun 26, 2018
 *      Author: sebastian
 */

#include "Circle.h"

/* setter functions */

void Circle::setRadius(const double rad) { radius = rad; }

void Circle::setCenter(const double x, const double y) { center = vertice{.x = x, .y = y}; }

/* getter functions */

double Circle::getRadius() const { return radius; }

vertice Circle::getCenter() const { return center; }

void Circle::scaleShape(double factor) { this->setRadius(this->getRadius() * factor); }

std::string Circle::getType() { return "Circle"; }