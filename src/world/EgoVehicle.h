/*
 * class of the ego vehicle
 */

#ifndef HEADER_EGOVEHICLE
#define HEADER_EGOVEHICLE

#include "obstacle/vehicle.h"
#include <limits>

class EgoVehicle {
  public:
    EgoVehicle() {}

    ~EgoVehicle() = default;

    /*
     * setter functions
     */
    void addTrajectory(const trajLane calcualtedTraj);
    void setAccComfortMin(const double val);
    void setAccComfortMax(const double val);
    void setAllTrajectories(std::vector<trajLane> &&trajectory);
    void setInLanelet(vehicularLanelet *l);
    void setDistRearAxisRear(const double dist);
    void setFollowLaneId(const size_t lane_id);
    void setCurvatureVehicleMove(const double val);
    void setVehicleObj(vehicle vehicleObj);

    /*
     * getter functions
     */
    double getAcomfortMax() const;
    double getAcomfortMin() const;
    vehicularLanelet *getInLanelet();
    double getDistRearAxisRear() const;
    size_t getFollowLaneId() const;
    double getCurvatureVehicleMove() const;
    void calcTrajectory(timeStruct timeInterval);
    vehicle &getVehicleObj();

    // motion of the ego vehicle with constant acceleration/velocity: lane from member is used (previously also unused
    // lane* parameter given
    void constantVelocityPrediction(timeStruct &timeInterval);
    void constantAccelerationPrediction(timeStruct &timeInterval);

    // the front bound of the safe-distance occ is the clostest travelled distance at time t
    void calcM3Bound(std::vector<obstacle *> &obstacles,
                     timeStruct timeInterval); // Todo: Finalize handling of parameters: const obstacles possible?

    /*
     *
     */
    uint8_t updateProperty(const std::string &name, const std::variant<bool, float> &value);

    // current lanes based on lanelets; furthermore, the current lanelet is inferred (only one)
    void lanes_of_position(std::vector<lane *> &lanes, std::vector<vehicularLanelet *> &lanelets);

    void M1_accelerationBasedOccupancy(timeStruct &timeInterval, mpolygon_t *occM1);
    void M1_fast(timeStruct timeInterval, mpolygon_t *occM1);

    std::vector<trajLane> getTrajectory() const;

  private:
    double a_comfort_max{4}; // used for trajectory prediction
    double a_comfort_min{-1};
    double dist_rearAxis_rear{0};         // needed for BMW ROS
    double curvature_vehicle_move{0.0};   // Curvature of the vehicle motion
    std::vector<trajLane> trajectory;     // predicted trajectory of the ego vehicle
    vehicularLanelet *inLanelet{nullptr}; // current lanelet
    size_t followed_laneId{0}; // id of the lane chosen for the constant velocity/acceleration motion in the last
                               // measurement
    vehicle vehicleObj;        // Vehicle object
};

#endif
