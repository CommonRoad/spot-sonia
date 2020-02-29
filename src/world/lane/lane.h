/*
 * class for representing a drivable union of road segments
 */

#ifndef HEADER_LANE
#define HEADER_LANE

#include "../../auxiliaryDefs/structs.h"
#include "../track/track.h"
#include <memory>
#include <vector>

class vehicularLanelet;

struct shortestPath {
    std::vector<size_t> indexBorder;
    std::vector<double> xi;
    std::vector<size_t> side;
    std::vector<double> curvature;
};

class lane : public track {
  public:
    lane() {
        // if static variable is not initialized yet
        if (!lane::initialized) {
            lane::laneIdCount = 0;
            lane::initialized = true;
        }
        lane::laneIdCount++;
        id = laneIdCount;
        adjacentLeftDir = "";
        adjacentRightDir = "";
        maxSpeedLimit = 9999;
    }
    lane(const lane &) = default;            // copy constructor
    lane &operator=(const lane &) = default; // copy assignment
    lane(lane &&) = default;                 // move constructor
    lane &operator=(lane &&) = default;      // move assignment
    ~lane() = default;                       // virtual destructor

    /*
     * setter functions
     */
    void setLeftBorder(const std::vector<vertice> &vertices, const std::vector<double> &distances,
                       const std::vector<double> &curvature);
    void setRightBorder(const std::vector<vertice> &vertices, const std::vector<double> &distances,
                        const std::vector<double> &curvature);
    virtual void setLeftBorderVertices(const std::vector<vertice> &vertices);
    virtual void setRightBorderVertices(const std::vector<vertice> &vertices);
    void addAssemblingLanelet(vehicularLanelet *ass);
    void setAssemblingLanelets(std::vector<vehicularLanelet *> ass);
    void setSpeedLimit(const std::vector<double> lim);
    void setAdjacentLeft(lane *adjLane, const std::string drv);
    void setAdjacentRight(lane *adjLane, const std::string drv);
    virtual void setCenterVertices(const std::vector<vertice> &centerVer);
    void addCenterVertice(const vertice &centerVer);
    void setLeftBorderDistances(const std::vector<double> &distances);
    void setRightBorderDistances(const std::vector<double> &distances);
    void setLeftBorderCurvature(const std::vector<double> &curvature);
    void setRightBorderCurvature(const std::vector<double> &curvature);
    void setBorders(const border lBorder, const border rBorder);
    void setShortestPath(shortestPath shortest);

    // Move operations (moves information from parameter to member variables)
    void addCenterVertices(std::vector<vertice> &&centerVer);     // Moves content to class variable
    void addLeftBorderVertices(std::vector<vertice> &&vertices);  // Moves content to class variable
    void addRightBorderVertices(std::vector<vertice> &&vertices); // Moves content to class variable
    void addSpeedLimit(std::vector<double> &&lim);

    // Copy constructor (actual copy function) //todo change to copyConstructor
    void copyLane(lane &copiedLane);

    /*
     * getter functions
     */
    const border &getLeftBorder() const;
    virtual const std::vector<vertice> &getLeftBorderVertices() const;
    const std::vector<double> &getLeftBorderDistances() const;
    const std::vector<double> &getLeftBorderCurvature() const;
    const std::vector<double> &getRightBorderDistances() const;
    const std::vector<double> &getRightBorderCurvature() const;
    const border &getRightBorder() const;
    virtual const std::vector<vertice> &getRightBorderVertices() const;
    std::vector<vehicularLanelet *> getAssLanelets() const;
    std::vector<double> getSpeedLimit() const;
    double getMaxSpeedLimit() const;
    std::vector<lane *> getAdjacentLeft();
    std::string getAdjacentLeftDir() const;
    std::vector<lane *> getAdjacentRight();
    std::string getAdjacentRightDir() const;
    const std::vector<vertice> &getCenterVertices() const;
    const shortestPath &getShortestPath() const;
    std::vector<double> getOptVelProfile() const;
    const std::vector<double> &getCenterDistances() const;

    void calculateShortestPath();       // shortest path through lane
    void calcCenterVerticesDistances(); // distances between neighboring center vertices
    void
    calculateOptimalVelocityProfile(); // calculate the maximal feasible velocity at every point of the shortest path
    void calcMaxSpeedLimit();          // maximum speed of all assemling lanelets

    // Overloaded << operator to directly print whole lanelet
    friend std::ostream &operator<<(std::ostream &os, const lane &LaneToPrint);

    static size_t laneIdCount;
    static bool initialized;

  private:
    border leftBorder;
    border rightBorder;
    std::vector<vehicularLanelet *> assemblingLanelets; // sorted list of lanelets which assemble to the lane object
    std::vector<double> speedLimit;                     // official speed limit of the lane in m/s at each vertice
    std::vector<lane *> adjacentLeft;
    std::string adjacentLeftDir;
    std::vector<lane *> adjacentRight;
    std::string adjacentRightDir;
    shortestPath shPath;
    std::vector<double> centerDistances;
    std::vector<double> optVelocityProfile;
    double maxSpeedLimit;
};

// struct for road network
struct road_network {
    std::vector<vehicularLanelet> lanelets;
    std::vector<lane> lanes;
    mpolygon_t unionLanelets;
};

#endif
