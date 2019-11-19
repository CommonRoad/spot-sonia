/*
 * representation for vehicles.
 */

#ifndef HEADER_VEHICLE
#define HEADER_VEHICLE

#include "../lane/lane_operations.h"
#include "dynamicObstacle.h"

#include <limits>

class vehicle : public dynamicObstacle {
  public:
    /*
     * constructor
     */
    vehicle() : dynamicObstacle() {
        v_s = 5;
        v_max = 83.3333;
        a_max = 8;
        a_max_long = 8;  // maximal longitudinal acceleration
        a_min_long = -8; // minimal longitudinal acceleration
        long_acceleration = 0;
        long_acceleration_error = 0;
        constr_no_backward = true;
        constr_no_lane_change = true;
        compute_occ_m1 = true;
        compute_occ_m2 = true;
        compute_occ_m3 = true;
        speedingFactor = 0.2;
        onlyInLane = false;
        wheelbase = 1.27;
        alphaMax = 32.0;
        violated_cback = false;
        violated_cengine = false;
        violated_cvmax_lane = false;
        violated_camax_lon = false;
        no_initial_lanelet = false;
        in_road_network = false;
    }

    vehicle(const double &amax, const double &vmax, const double &vs, const double &factor, const bool &occM1,
            const bool &occM2, const bool &occM3)
        : dynamicObstacle() {
        v_s = vs;
        v_max = vmax;
        a_max = amax;
        a_max_long = amax;  // maximal longitudinal acceleration
        a_min_long = -amax; // minimal longitudinal acceleration
        long_acceleration_error = 0;
        long_acceleration = 0;
        constr_no_backward = true;
        constr_no_lane_change = true;
        compute_occ_m1 = occM1;
        compute_occ_m2 = occM2;
        compute_occ_m3 = occM3;
        speedingFactor = factor;
        onlyInLane = false;
        wheelbase = 1.27;
        alphaMax = 32.0;
        violated_cback = false;
        violated_cengine = false;
        violated_cvmax_lane = false;
        violated_camax_lon = false;
        no_initial_lanelet = false;
        in_road_network = false;
    }

    virtual ~vehicle() {}

    uint8_t updateProperty(const std::string &name, const std::variant<bool, float> &value) override;

    /*
     * setter functions
     */
    void setVs(const double velo);
    void setConstrNoBackward(const bool c);
    void setConstrNoLaneChange(const bool c);
    void setConstrMaxSpeed(const bool c);
    void setConstrMaxEngine(const bool c);
    void setConstrMaxAcc(const bool c);
    void setSpeedingFactor(const double factor);
    void setCompute_Occ_M1(const bool m1);
    void setCompute_Occ_M2(const bool m2);
    void setCompute_Occ_M3(const bool m3);
    void updateParameters(double &amax, double &vmax, double &vs, double &factor, bool &occM1, bool &occM2,
                          bool &occM3); // currently not used
    void setOnlyInLane(const bool val);
    void setWheelbase(const double wBase);
    void setAlphaMax(const double alpha);
    void setViolatedCvmaxLane(const bool val);
    void setViolatedCengine(const bool val);
    void setViolatedCback(const bool val);
    void setViolatedCamaxLon(const bool val);
    void setNoInitialLanelet(const bool val);
    void setInRoadNetwork(const bool val);
    void setAccelerationLongitudinal(const double acc);
    void setAccelerationLongitudinalError(const double acc_error);

    /*
     * getter functions
     */
    double getVs() const;
    bool getConstrNoBackward() const;
    bool getConstrNoLaneChange() const;
    bool getConstrMaxSpeed() const;
    bool getConstrMaxEngine() const;
    bool getConstrMaxAcc() const;
    const bool &getCompute_Occ_M1() const;
    const bool &getCompute_Occ_M2() const;
    const bool &getCompute_Occ_M3() const;
    double getSpeedingFactor() const;
    bool getOnlyInLane() const;
    double getWheelbase() const;
    double getAlphaMax() const;
    bool getViolatedCvmaxLane() const;
    bool getViolatedCengine() const;
    bool getViolatedCback() const;
    bool getViolatedCamaxLon() const;
    bool getNoInitialLanelet() const;
    bool getInRoadNetwork() const;
    double getAccelerationLongitudinal() const;
    double getAccelerationLongitudinalError() const;

    void printParameters();

    /*
     * The Vienna Convention on Road Traffic demands sufficient distance between two successive vehicles.
     * Therefore a safe distance is calculated with respect to the ego vehicle
     */
    void M3_safeDistanceOccupancy(lane *egoLane, timeStruct timeInterval, size_t k, obstacle *egoVehicle,
                                  size_t egoLane_idx, mpolygon_t *occM3_complement, bool overtakingPossible,
                                  ssize_t *time_inFrontOfEgo, double *vehicleBrakeDistance, polygon_type occM1M2,
                                  double vehicleShape_area, lane *reachableLanes_i);

    // takes into account the maximum velocity
    void M2_laneFollowingOccupancy(lane *curLane, timeStruct timeInterval, std::vector<size_t> *reachableLanelets_ids,
                                   mpolygon_t *occM2);

    // infers if it is possible to perform an overtaking maneuver
    bool overtakingPossible(bool multiLanes, obstacle *egoVehicle, size_t egoLane_idx, lane *curLane);

    // infers if an obstacle could have changed to a lane; needed for M3
    bool performedLaneChange(obstacle *egoVehicle, size_t egoLane_idx, lane *curLane, polygon_type poly,
                             double shape_area, size_t k);

    // infers if the vehicle can be legally in front of the ego vehicle (need for M3)
    bool isInFrontOfEgo_Markus(obstacle *egoVehicle, size_t egoLane_idx, lane *egoLane, polygon_type occM1M2,
                               double vehicleShape_area, double xiSafe_front, size_t k);

    // virtual functions
    // Todo check if all this different functions have to be virtual
    void computeOccupancyCore(std::vector<vehicularLanelet *> &lanelets, std::vector<lane *> &lanes,
                              timeStruct &timeInterval, obstacle *egoVehicle, mpolygon_t &unionLanelets);
    bool possibleIntersection(polygon_type *egoM1Polygon, timeStruct &timeInterval);
    virtual void M1_accelerationBasedOccupancy(timeStruct &timeInterval, mpolygon_t *occM1);
    virtual void M1_accelerationBasedOccupancy_tRadius(timeStruct timeInterval, mpolygon_t *occM1);
    virtual void M1_fast(timeStruct timeInterval, mpolygon_t *occM1);
    void manageConstraints();

  protected:
    double v_s; // switching velocity in m/s (modeling limited engine power)

    bool constr_no_backward;    // backward driving is not allowed by default
    bool constr_no_lane_change; // changing and crossing lanes is forbidden unless allowed by traffic regulations
    bool constr_max_speed;      // maximum speed of obstacle
    bool constr_max_engine;     // modeling maximum engine power
    bool constr_max_acc;        // maximum absolute acceleration

    // boolean variabeles; the respective abstraction is not incorporated if it is disabled
    bool compute_occ_m1;
    bool compute_occ_m2;
    bool compute_occ_m3;

    double wheelbase;
    double alphaMax; // maximum steering angle

    bool onlyInLane; // occupancy calculation only for lanes of position

    double speedingFactor; // parameter, how many percent above the speed limit the obstacle's

    // for counting number of violations
    bool violated_cengine;
    bool violated_cvmax_lane;
    bool violated_cback;
    bool violated_camax_lon;

    // true if the vehicle is in the road network but no lanelet has approximately the same orientation
    bool no_initial_lanelet;
    bool in_road_network;

    double long_acceleration;       // longitudinal acceleration of the obstacle in m/s^2
    double long_acceleration_error; // measurement uncertainty regarding longitudinal acceleration

  private:
};

#endif
