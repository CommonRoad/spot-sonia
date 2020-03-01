/*
 * representation of lanelets
 */

#ifndef HEADER_LANELET
#define HEADER_LANELET

#include "../../auxiliaryDefs/structs.h"
#include "../track/track.h"

class lanelet : public track {
  public:
    lanelet() { id = 0; }
    lanelet(const lanelet &) = default;            // copy constructor
    lanelet &operator=(const lanelet &) = default; // copy assignment
    lanelet(lanelet &&) = default;                 // move constructor
    lanelet &operator=(lanelet &&) = default;      // move assignment
    virtual ~lanelet() = default;                  // virtual destructor

    /*
     * setter functions
     */
    void addLeftVertice(const vertice left);
    void addRightVertice(const vertice right);
    void addCenterVertice(const vertice center);
    // Takes lvalue and copies the vectors --> obsolete?
    virtual void setLeftBorderVertices(const std::vector<vertice> &leftBorderVertices);
    virtual void setRightBorderVertices(const std::vector<vertice> &rightBorderVertices);
    virtual void setCenterVertices(const std::vector<vertice> &center);

    // Takes rvalue and moves the data
    void moveLeftBorder(std::vector<vertice> &&leftBorderVertices);
    void moveRightBorder(std::vector<vertice> &&rightBorderVertices);
    void moveCenterVertices(std::vector<vertice> &&center);
    void createCenterVertices();

    /*
     * getter functions
     */
    std::vector<vertice> getLeftBorder() const;
    std::vector<vertice> getRightBorder() const;
    std::vector<vertice> getCenter() const;
    const std::vector<vertice> &getCenterVertices() const;
    virtual const std::vector<vertice> &getLeftBorderVertices() const;
    virtual const std::vector<vertice> &getRightBorderVertices() const;

  private:
    std::vector<vertice> leftBorder;  // vertices of left border
    std::vector<vertice> rightBorder; // vertices of right border
};

#endif
