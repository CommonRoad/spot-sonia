/*
 * representation for vehicles.
 */

#ifndef HEADER_VEHICLE
#define HEADER_VEHICLE
#include "../../geometry/Rectangle.h"
#include "../../geometry/Shape.h"
#include "../lane/LaneOperations.h"
#include <limits>

class Vehicle : public Obstacle {
  public:
    // constructor
    Vehicle() : Obstacle() {

        a_max = a_max_vehicle;
        v_max = v_max_vehicle;
        a_max_long = a_max_long_vehicle;
        a_min_long = a_min_long_vehicle;
    }

    Vehicle(const double &amax, const double &vmax, const double &vs, const double &factor, const bool &occM1,
            const bool &occM2, const bool &occM3)
        : Obstacle() {
        v_s = vs;
        v_max = vmax;
        a_max = amax;
        a_max_long = amax;
        a_min_long = -amax;
        compute_occ_m1 = occM1;
        compute_occ_m2 = occM2;
        compute_occ_m3 = occM3;
        speedingFactor = factor;
    }
    Vehicle(const Vehicle &) = default;            // copy constructor
    Vehicle &operator=(const Vehicle &) = default; // copy assignment
    Vehicle(Vehicle &&) = default;                 // move constructor
    Vehicle &operator=(Vehicle &&) = default;      // move assignment
    ~Vehicle() override = default;                 // virtual destructor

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
                          bool &occM3);
    void setOnlyInLane(const bool val);
    void setWheelbase(const double wBase);
    void setMaxSteeringAngle(const double alpha);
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
    bool getCompute_Occ_M1() const;
    bool getCompute_Occ_M2() const;
    bool getCompute_Occ_M3() const;
    double getSpeedingFactor() const;
    bool getOnlyInLane() const;
    double getWheelbase() const;
    double getMaxSteeringAngle() const;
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
     * Therefore a safe distance is calculated with respect to the ego Vehicle
     */
    void M3_safeDistanceOccupancy(Lane *egoLane, timeStruct timeInterval, size_t k, EgoVehicle *egoVehicle,
                                  size_t egoLane_idx, mpolygon_t *occM3_complement, bool overtakingPossible,
                                  ssize_t *time_inFrontOfEgo, double *vehicleBrakeDistance, polygon_type occM1M2,
                                  double vehicleShape_area, Lane *reachableLanes_i);

    // takes into account the maximum velocity
    void M2_laneFollowingOccupancy(Lane *curLane, timeStruct timeInterval, std::vector<size_t> *reachableLanelets_ids,
                                   mpolygon_t *occM2);

    // infers if it is possible to perform an overtaking maneuver
    bool overtakingPossible(bool multiLanes, EgoVehicle *egoVehicle, size_t egoLane_idx, Lane *curLane);

    // infers if the Vehicle can be legally in front of the ego Vehicle (need for M3)
    bool isInFrontOfEgo_Markus(EgoVehicle *egoVehicle, size_t egoLane_idx, Lane *egoLane, polygon_type occM1M2,
                               double vehicleShape_area, double xiSafe_front, size_t k);

    // virtual functions
    virtual void M1_accelerationBasedOccupancy(const timeStruct &timeInterval, mpolygon_t *occM1);
    virtual void M1_accelerationBasedOccupancy_tRadius(const timeStruct timeInterval, mpolygon_t *occM1);
    virtual void M1_fast(const timeStruct &timeInterval, mpolygon_t *occM1);

    /*
     * Overriden functions
     */
    void computeOccupancyCore(const std::vector<VehicularLanelet *> &lanelets, std::vector<Lane *> &lanes,
                              timeStruct &timeInterval, EgoVehicle *egoVehicle, mpolygon_t &unionLanelets) override;
    bool possibleIntersection(polygon_type *egoM1Polygon, timeStruct &timeInterval) override;

    void manageConstraints() override;
    Shape &getGeoShape() override;
    uint8_t updateProperty(const std::string &name, const std::variant<bool, float> &value) override;

  protected:
    // TODO: rename this method, does more than only checking
    // Check if the Obstacle in in Lanelet
    bool checkInLanelet(const std::vector<VehicularLanelet *> &inLanelet,
                        const std::vector<VehicularLanelet *> &lanelets, timeStruct &timeInterval,
                        mpolygon_t &verticesM1);

    // Manage maximum speed of the Obstacle whether the speed is higher than the speed limit
    void manageSpeedingFactor();

    Rectangle geoShape; // Shape type
    double v_s{5};      // switching velocity in m/s (modeling limited engine power)

    bool constr_no_backward{true};    // backward driving is not allowed by default
    bool constr_no_lane_change{true}; // changing and crossing lanes is forbidden unless allowed by traffic regulations
    bool constr_max_speed;            // maximum speed of Obstacle
    bool constr_max_engine;           // modeling maximum engine power
    bool constr_max_acc;              // maximum absolute acceleration

    bool compute_occ_m1{true}; // boolean variables: the respective abstraction is not incorporated if it is disabled
    bool compute_occ_m2{true};
    bool compute_occ_m3{true};

    bool violated_cengine{false}; // for counting number of violations
    bool violated_cvmax_lane{false};
    bool violated_cback{false};
    bool violated_camax_lon{false};

    double long_acceleration{0};       // longitudinal acceleration of the Obstacle in m/s^2
    double long_acceleration_error{0}; // measurement uncertainty regarding longitudinal acceleration
    double wheelbase{1.27};
    double maxSteeringAngle{32.0}; // maximum steering angle
    double speedingFactor{0.2};    // parameter, how many percent above the speed limit the Obstacle's

    // true if the Vehicle is in the road network but no Lanelet has approximately the same orientation
    bool no_initial_lanelet{false};
    bool in_road_network{false};
    bool onlyInLane{false}; // occupancy calculation only for lanes of position

    double a_max_vehicle{8};
    double v_max_vehicle{83.3333};
    double a_max_long_vehicle{8};
    double a_min_long_vehicle{-8};
};

#endif
