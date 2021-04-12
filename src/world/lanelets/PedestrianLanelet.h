/*
 * representation of Pedestrian lanelets. In developement and currently not used.
 */

#pragma once


#include "Lanelet.h"

enum pedestrianLanelet_type { SideWalk, Crossing };

class PedestrianLanelet : public Lanelet {
  public:
    PedestrianLanelet() : Lanelet() {
        prio = 1;
        side = "";
    }
    PedestrianLanelet(const PedestrianLanelet &) = default;            // copy constructor
    PedestrianLanelet &operator=(const PedestrianLanelet &) = default; // copy assignment
    PedestrianLanelet(PedestrianLanelet &&) = default;                 // move constructor
    PedestrianLanelet &operator=(PedestrianLanelet &&) = default;      // move assignment
    ~PedestrianLanelet() override = default;                           // virtual destructor

    /*
     * setter functions
     */
    void setPriority(const size_t priority);
    void setType(const pedestrianLanelet_type type);
    void setSide(const std::string sideOfSideWalk);
    void addConnectedLanelet(PedestrianLanelet *connectedLanelet);
    void addPredecessor(PedestrianLanelet *pre);
    void addSuccessor(PedestrianLanelet *suc);

    /*
     * getter functions
     */
    size_t getPriority() const;
    pedestrianLanelet_type getType() const;
    std::string getSide() const;
    std::vector<PedestrianLanelet *> getConnectedLanelets() const;
    std::vector<PedestrianLanelet *> getPredecessors() const;
    std::vector<PedestrianLanelet *> getSuccessors() const;

    std::vector<PedestrianLanelet *> findReachableLanelets(bool bPrio,
                                                           std::vector<PedestrianLanelet *> reachablelanelets);

  private:
    pedestrianLanelet_type type;                          // 'crossing' pr 'sideWalk'
    size_t prio;                                          // priority of crossing
    std::string side;                                     // on which side of the Lane the sidewalk is located
    std::vector<PedestrianLanelet *> connectedLanelets;   // adjacent PedestrianLanelets
    std::vector<PedestrianLanelet *> predecessorLanelets; // previous lanelets
    std::vector<PedestrianLanelet *> successorLanelets;   // longitudinally adjacent lanelets
};
