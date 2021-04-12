/*
 * geometry class for circles
 */

#ifndef HEADER_CIRCLE
#define HEADER_CIRCLE

#include "../auxiliaryDefs/structs.h"
#include "Shape.h"

class Circle : public Shape {
  public:
    Circle() {
        radius = 0;
        center = vertice{.x = 0, .y = 0};
    }
    Circle(double &rad) {
        radius = rad;
        center = {0.0, 0.0};
    }
    Circle(double &rad, vertice &vert) {
        radius = rad;
        center = vert;
    }
    Circle(const Circle &) = default;            // copy constructor
    Circle &operator=(const Circle &) = default; // copy assignment
    Circle(Circle &&) = default;                 // move constructor
    Circle &operator=(Circle &&) = default;      // move assignment
    ~Circle() = default;                         // virtual destructor

    /*
     * setter functions
     */
    void setRadius(double rad) override;
    void setCenter(double x, double y) override;

    /*
     * getter functions
     */
    [[nodiscard]] double getRadius() const override;
    [[nodiscard]] vertice getCenter() const override;

    void scaleShape(double factor) override;
    std::string getType() override;

  private:
    double radius;
    vertice center;
};

#endif
