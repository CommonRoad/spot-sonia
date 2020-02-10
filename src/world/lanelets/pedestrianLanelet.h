/*
 * representation of pedestrian lanelets. In developement and currently not used.
 */

#ifndef HEADER_PEDESTRIANLANELET
#define HEADER_PEDESTRIANLANELET

#include "lanelet.h"

enum pedestrianLanelet_type { SideWalk, Crossing };

class pedestrianLanelet : public lanelet {
  public:
    pedestrianLanelet() : lanelet() {
        prio = 1;
        side = "";
    }
    pedestrianLanelet(const pedestrianLanelet &) = default;            // copy constructor
    pedestrianLanelet &operator=(const pedestrianLanelet &) = default; // copy assignment
    pedestrianLanelet(pedestrianLanelet &&) = default;                 // move constructor
    pedestrianLanelet &operator=(pedestrianLanelet &&) = default;      // move assignment
    ~pedestrianLanelet() override = default;                           // virtual destructor

    /*
     * setter functions
     */
    void setPriority(const size_t priority);
    void setType(const pedestrianLanelet_type type);
    void setSide(const std::string sideOfSideWalk);
    void addConnectedLanelet(pedestrianLanelet *connectedLanelet);
    void addPredecessor(pedestrianLanelet *pre);
    void addSuccessor(pedestrianLanelet *suc);

    /*
     * getter functions
     */
    size_t getPriority() const;
    pedestrianLanelet_type getType() const;
    std::string getSide() const;
    std::vector<pedestrianLanelet *> getConnectedLanelets() const;
    std::vector<pedestrianLanelet *> getPredecessors() const;
    std::vector<pedestrianLanelet *> getSuccessors() const;

    std::vector<pedestrianLanelet *> findReachableLanelets(bool bPrio,
                                                           std::vector<pedestrianLanelet *> reachablelanelets);

  private:
    pedestrianLanelet_type type;                          // 'crossing' pr 'sideWalk'
    size_t prio;                                          // priority of crossing
    std::string side;                                     // on which side of the lane the sidewalk is located
    std::vector<pedestrianLanelet *> connectedLanelets;   // adjacent PedestrianLanelets
    std::vector<pedestrianLanelet *> predecessorLanelets; // previous lanelets
    std::vector<pedestrianLanelet *> successorLanelets;   // longitudinally adjacent lanelets
};

#endif
