/*
 * representation of lanelets
 */

#ifndef HEADER_LANELET
#define HEADER_LANELET

#include "../../auxiliaryDefs/structs.h"
#include "../track/track.h"

class Lanelet : public track {
  public:
    Lanelet() { id = 0; }
    Lanelet(const Lanelet &) = default;            // copy constructor
    Lanelet &operator=(const Lanelet &) = default; // copy assignment
    Lanelet(Lanelet &&) = default;                 // move constructor
    Lanelet &operator=(Lanelet &&) = default;      // move assignment
    virtual ~Lanelet() = default;                  // virtual destructor

    /*
     * setter functions
     */
    void addLeftVertice(const vertice left);
    void addRightVertice(const vertice right);
    void addCenterVertice(const vertice center);
    // TODO: Takes lvalue and copies the vectors --> obsolete?
    void setLeftBorderVertices(const std::vector<vertice> &leftBorderVertices) override;
    void setRightBorderVertices(const std::vector<vertice> &rightBorderVertices) override;
    void setCenterVertices(const std::vector<vertice> &center) override;

    // Takes rvalue and moves the data
    void moveLeftBorder(std::vector<vertice> &&leftBorderVertices);
    void moveRightBorder(std::vector<vertice> &&rightBorderVertices);
    void moveCenterVertices(std::vector<vertice> &&center);
    void createCenterVertices();

    /*
     * getter functions
     */
    std::vector<vertice> getLeftBorderVerticesDirect() const;
    std::vector<vertice> getRightBorderVerticesDirect() const;
    std::vector<vertice> getCenterVerticesDirect() const;

    const std::vector<vertice> &getCenterVertices() const override;
    const std::vector<vertice> &getLeftBorderVertices() const override;
    const std::vector<vertice> &getRightBorderVertices() const override;

  private:
    std::vector<vertice> leftBorder;  // vertices of left border
    std::vector<vertice> rightBorder; // vertices of right border
};

#endif
