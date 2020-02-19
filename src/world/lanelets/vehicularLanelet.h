/*
 * representation of road lanelets
 */

#ifndef HEADER_VEHICULARLANELET
#define HEADER_VEHICULARLANELET

#include "lanelet.h"

class lane;

class vehicularLanelet : public lanelet {
  public:
    struct adjacent {
        std::vector<vehicularLanelet *> adj;
        std::string dir;
    };

    vehicularLanelet() : lanelet() {
        speedLimit = 99999;
        adjacentLeft.dir = "";
        adjacentRight.dir = "";
    }
    vehicularLanelet(const vehicularLanelet &) = default;            // copy constructor
    vehicularLanelet &operator=(const vehicularLanelet &) = default; // copy assignment
    vehicularLanelet(vehicularLanelet &&) = default;                 // move constructor
    vehicularLanelet &operator=(vehicularLanelet &&) = default;      // move assignment
    ~vehicularLanelet() override = default;                          // virtual destructor

    /*
     * setter functions
     */
    void setSpeedLimit(const double &lim);
    void addPredecessor(vehicularLanelet *pre);
    void addSuccessor(vehicularLanelet *suc);
    void setLeftAdjacent(vehicularLanelet *left, std::string dir);
    void setRightAdjacent(vehicularLanelet *right, std::string dir);

    /*
     * getter functions
     */
    double getSpeedLimit() const;
    std::vector<vehicularLanelet *> getPredecessors() const;
    std::vector<vehicularLanelet *> getSuccessors() const;
    std::vector<vehicularLanelet *> getAdjacentRight() const;
    std::vector<vehicularLanelet *> getAdjacentLeft() const;
    std::string getAdjacentRightDir() const;
    std::string getAdjacentLeftDir() const;

    // Overloaded << operator to directly print whole lanelet
    friend std::ostream &operator<<(std::ostream &os, const vehicularLanelet &vehicle);

    // Get left and right adjacent pointers
    vehicularLanelet *getAdjacentPointer(std::string direction);

    // Get closest vertex on road boundary
    vertice getClosestVertice(std::string direction, vertice pos);

  private:
    double speedLimit;                                   // official speed limit of the lanelet
    std::vector<vehicularLanelet *> predecessorLanelets; // previous lanelets
    std::vector<vehicularLanelet *> successorLanelets;   // longitudinally adjacent lanelets
    adjacent adjacentLeft;                               // left adjacent lanelet with driving tag
    adjacent adjacentRight;                              // right adjacent lanelet with driving tag
};

#endif
