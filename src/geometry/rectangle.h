/*
 * geometry class for rectangles
 */

#ifndef HEADER_RECTANGLE
#define HEADER_RECTANGLE

#include "shape.h"

class rectangle : public shape {
  public:
    /*
     * constructor
     */
    rectangle();
    rectangle(const double &l, const double &w);
    rectangle(const double &l, const double &w, const double &raw_l, const double &raw_w);

    /*
     * destructor
     */
    ~rectangle() {}

    /*
     * setter functions
     */
    void setLength(const double &l);
    void setWidth(const double &w);
    void setLength_raw(const double &raw_l);
    void setWidth_raw(const double &raw_w);

    /*
     * getter functions
     */
    double getLength() const;
    double getWidth() const;
    double getRawLength() const;
    double getRawWidth() const;


    void scaleShape(double factor);
    void printParameters();
    std::string getType() override;

  private:
    double length;
    double width;
    double raw_length;
    double raw_width;
};

#endif
