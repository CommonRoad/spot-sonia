/*
 * representation of lanelets
 */

#ifndef HEADER_LANELET
#define HEADER_LANELET

#include "../../auxiliaryDefs/structs.h"
#include "../laneLaneletsInterface.h"

class lanelet : public laneLaneletsInterface {
  public:
    /*
     * constructor
     */
    lanelet();

    /*
     * destructor
     */
    ~lanelet();

    /*
     * setter functions
     */
    void setId(const size_t num);
    void addLeftVertice(const vertice left);
    void addRightVertice(const vertice right);
    void addCenterVertice(const vertice center);
    // Takes lvalue and copies the vectors --> obsolete?
    void setLeftBorder(const std::vector<vertice> &leftBorderVertices);
    void setRightBorder(const std::vector<vertice> &rightBorderVertices);
    void setCenterVertices(const std::vector<vertice> &center);

    // Takes rvalue and moves the data
    void moveLeftBorder(std::vector<vertice> &&leftBorderVertices);
    void moveRightBorder(std::vector<vertice> &&rightBorderVertices);
    void moveCenterVertices(std::vector<vertice> &&center);
    void createCenterVertices();

    /*
     * getter functions
     */
    size_t getId() const;
    std::vector<vertice> getLeftBorder() const;
    std::vector<vertice> getRightBorder() const;
    std::vector<vertice> getCenter() const;
    const std::vector<vertice> &getCenterVertices() const;
    const polygon_type &getOuterPolygon() const;
    box getBoundingBox() const;

    void constructOuterPolygon(); // construct outer polygon from borders

  private:
    size_t id;                           // unique id
    std::vector<vertice> leftBorder;     // vertices of left border
    std::vector<vertice> rightBorder;    // vertices of right border
    std::vector<vertice> centerVertices; // center vertices of lanelet
    polygon_type outerPolygon;           // outer shape of the lanelets as Boost polyon
    box boundingBox;                     // Boost bounding box of the lanelet
};

#endif
