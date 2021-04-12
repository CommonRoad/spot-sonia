/*
 * representation of road lanelets
 */

#ifndef HEADER_VEHICULARLANELET
#define HEADER_VEHICULARLANELET

#include "Lanelet.h"

class Lane;

class VehicularLanelet : public Lanelet {
  public:
    struct adjacent {
        std::vector<VehicularLanelet *> adj;
        std::string dir;
    };

    VehicularLanelet() : Lanelet() {
        speedLimit = 99999;
        adjacentLeft.dir = "";
        adjacentRight.dir = "";
    }
    VehicularLanelet(const VehicularLanelet &) = default;            // copy constructor
    VehicularLanelet &operator=(const VehicularLanelet &) = default; // copy assignment
    VehicularLanelet(VehicularLanelet &&) = default;                 // move constructor
    VehicularLanelet &operator=(VehicularLanelet &&) = default;      // move assignment
    ~VehicularLanelet() override = default;                          // virtual destructor

    /*
     * setter functions
     */
    void setSpeedLimit(const double &lim);
    void addPredecessor(VehicularLanelet *pre);
    void addSuccessor(VehicularLanelet *suc);
    void setLeftAdjacent(VehicularLanelet *left, std::string dir);
    void setRightAdjacent(VehicularLanelet *right, std::string dir);

    /*
     * getter functions
     */
    double getSpeedLimit() const;
    std::vector<VehicularLanelet *> getPredecessors() const;
    std::vector<VehicularLanelet *> getSuccessors() const;
    std::vector<VehicularLanelet *> getAdjacentRight() const;
    std::vector<VehicularLanelet *> getAdjacentLeft() const;
    std::string getAdjacentRightDir() const;
    std::string getAdjacentLeftDir() const;

    // Overloaded << operator to directly print whole Lanelet
    friend std::ostream &operator<<(std::ostream &os, const VehicularLanelet &vehicle);

    // Get left and right adjacent pointers
    VehicularLanelet *getAdjacentPointer(std::string direction);

    // Get closest vertex on road boundary
    vertice getClosestVertice(std::string direction, vertice pos);

  private:
    double speedLimit;                                   // official speed limit of the Lanelet
    std::vector<VehicularLanelet *> predecessorLanelets; // previous lanelets
    std::vector<VehicularLanelet *> successorLanelets;   // longitudinally adjacent lanelets
    adjacent adjacentLeft;                               // left adjacent Lanelet with driving tag
    adjacent adjacentRight;                              // right adjacent Lanelet with driving tag
};

#endif
