/*
 * geometry class for rectangles
 */

#pragma once

#include "Shape.h"

class Rectangle : public Shape {
  public:
    Rectangle() {
        length = 4.5;
        width = 1.8;
        raw_length = 0;
        raw_width = 0;
    }

    Rectangle(const double &l, const double &w) {
        length = l;
        width = w;
        raw_length = 0;
        raw_width = 0;
    }

    Rectangle(const double &l, const double &w, const double &raw_l, const double &raw_w) : Shape() {
        length = l;
        width = w;
        raw_length = raw_l;
        raw_width = raw_w;
    }
    Rectangle(const Rectangle &) = default;            // copy constructor
    Rectangle &operator=(const Rectangle &) = default; // copy assignment
    Rectangle(Rectangle &&) = default;                 // move constructor
    Rectangle &operator=(Rectangle &&) = default;      // move assignment
    ~Rectangle() = default;                            // virtual destructor

    /*
     * setter functions
     */
    void setLength(const double &l) override;
    void setWidth(const double &w) override;
    void setLength_raw(const double &raw_l) override;
    void setWidth_raw(const double &raw_w) override;

    /*
     * getter functions
     */
    double getLength() const override;
    double getWidth() const override;
    double getRawLength() const override;
    double getRawWidth() const override;

    void scaleShape(double factor) override;
    void printParameters() override;
    std::string getType() override;

  private:
    double length;
    double width;
    double raw_length;
    double raw_width;
};

