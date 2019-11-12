/*
 * class of the ego vehicle
 */

#ifndef HEADER_EGOVEHICLE
#define HEADER_EGOVEHICLE

#include "vehicle.h"

#include <limits>

// todo in the long run think about making egoVehicle independent from obstacles
// todo egoVehicle as a self-sufficient class
class egoVehicle : public vehicle {
  public:
    /*
     * constructor
     */
    egoVehicle() : vehicle() {
        a_comfort_max = 4; // m/s
        a_comfort_min = -1;
        inLanelet = NULL;
        dist_rearAxis_rear = 0;
        followed_laneId = 0;
        curvature_vehicle_move = 0.0;
        useShape = false;
    }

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
    void useShapeAsRef(const bool val);
    void setCurvatureVehicleMove(const double val);

    /*
     * getter functions
     */
    double getAcomfortMax() const;
    double getAcomfortMin() const;
    std::vector<trajLane> getTrajectory() const;
    vehicularLanelet *getInLanelet();
    double getDistRearAxisRear() const;
    size_t getFollowLaneId() const;
    bool getUseShape() const;
    double getCurvatureVehicleMove() const;
    void calcTrajectory(timeStruct timeInterval);

    // motion of the ego vehicle with constant acceleration/velocity: lane from member is used (previously also unused
    // lane* parameter given
    void constantVelocityPrediction(timeStruct &timeInterval);
    void constantAccelerationPrediction(timeStruct &timeInterval);

    // the front bound of the safe-distance occ is the clostest travelled distance at time t
    void calcM3Bound(std::vector<obstacle *> &obstacles,
                     timeStruct timeInterval); // Todo: Finalize handling of parameters: const obstacles possible?
    uint8_t updateProperty(const std::string &name, const std::variant<bool, float> &value) override;

    // get a polygonShape representing the occupancy of the egoVehicle
    polygon_type getOccupancyPolygonShape();
    // updates inLane/inLanelets to all lanes/lanelets in which the ego vehicle is positioned in (depending on useShape)
    void updateInLane(std::vector<lane *> &lanes); // Todo: Finalize handling of parameters: const lanes possible?
    void updateInLanelets(
        std::vector<vehicularLanelet *> &lanelets); // Todo: Finalize handling of parameters: const lanelets possible?

    // get lanes/lanelets at position of object or at Shape
    template <typename T> std::vector<T *> tracksAtObjPositionOrShape(std::vector<T *> &tracks);

    // current lanes based on lanelets; furthermore, the current lanelet is inferred (only one)
    void lanes_of_position(std::vector<lane *> &lanes, std::vector<vehicularLanelet *> &lanelets);

    void M1_accelerationBasedOccupancy(timeStruct &timeInterval, mpolygon_t *occM1);
    void M1_fast(timeStruct timeInterval, mpolygon_t *occM1);

  private:
    double a_comfort_max, a_comfort_min; // used for trajectory prediction
    std::vector<trajLane> trajectory;    // predicted trajectory of the ego vehicle
    vehicularLanelet *inLanelet;         // current lanelet
    double dist_rearAxis_rear;           // needed for BMW ROS
    size_t followed_laneId; // id of the lane chosen for the constant velocity/acceleration motion in the last
                            // measurement
    bool useShape; // if set the whole shape is used for inferring the current lanes instead of a single center point
    double curvature_vehicle_move; // Curvature of the vehicle motion
};

#include "egoVehicle.ipp"

#endif
