#pragma once

#include "../../auxiliaryDefs/Config.h"
#include "../../auxiliaryDefs/Structs.h"
#include "../../geometry/Rectangle.h"
#include "../../geometry/Shape.h"
#include "../lane/Lane.h"
#include "../lanelets/VehicularLanelet.h"
#include <variant>

struct occTypes {
    std::vector<Lane *> forLane;
    std::vector<polygon_type> vertices;
    timeStruct timeInterval;
    double minVelo;
    double maxVelo;
};

// TODO can be virtual
class Obstacle {
  public:
    // constructor
    Obstacle(const bool isStatic = false)
        : occupancyMatrix(std::vector<std::vector<occTypes>>{}), inLanes(std::vector<Lane *>{}),
          reachableLanes(std::vector<size_t>{}) {
        setIsStatic(isStatic);
    }
    Obstacle(const Obstacle &) = default;            // copy constructor
    Obstacle &operator=(const Obstacle &) = default; // copy assignment
    Obstacle(Obstacle &&) = default;                 // move constructor
    Obstacle &operator=(Obstacle &&) = default;      // move assignment
    virtual ~Obstacle() = default;                   // virtual destructor

    /*
     * setter functions
     */
    void setId(const size_t &num);
    void setPosition(const double &x, const double &y);
    void setOrientation(const double &value);
    void setOrientationError(const double &value);
    void addInLane(Lane *l);
    void setOccType(const size_t type);
    void setTimeStamp(const double stamp);
    void setOccupancyMatrix(const std::vector<std::vector<occTypes>> &occMatrix);
    void setOccupancyMatrix(const std::vector<std::vector<occTypes>> &&occMatrix);
    void setNewObst(const bool val);
    void useShapeAsRef(const bool val);
    void setVelocity(const double velo);
    void setAcceleration(const double acc);
    void setAccelerationError(const double acc_error);
    void setVmax(const double vmax);
    void setAmax(const double amax);
    void setAmaxLong(const double amax_long);
    void setAminLong(const double amin_long);
    void setVelocityError(const double v_error);
    void setOffset(const double val);
    void setReachableLanes(std::vector<Lane *> lanes);
    void setViolatedCvmax(const bool val);
    void setViolatedCamax(const bool val);
    void setIsStatic(const bool isStatic);

    /*
     * getter functions
     */
    double getVelocity() const;
    double getAcceleration() const;
    double getAccelerationError() const;
    double getVmax() const;
    double getAmax() const;
    double getAmaxLong() const;
    double getAminLong() const;
    double getVelocityError() const;
    double getOffset() const;
    std::vector<size_t> getReachableLanes();
    bool getViolatedCvmax() const;
    bool getViolatedCamax() const;
    size_t getId() const;
    double getXpos() const;
    double getYpos() const;
    double getOrientation() const;
    double getOrientationError() const;
    const std::vector<Lane *> &getInLane() const;
    const std::vector<VehicularLanelet *> &getInLanelets() const;
    const std::vector<std::vector<occTypes>> &getOccupancyMatrix() const;
    const std::vector<std::vector<occTypes>> *getOccupancyMatrixPtr();
    size_t getOccType() const;
    double getTimeStamp() const;
    bool getNewObst() const;
    bool getUseShape() const;
    const polygon_type getOccupancyPolygonShape();
    bool getIsStatic() const;

    virtual void updateInLane(std::vector<Lane *> &lanes);

    uint8_t updateProperties(const std::map<std::string, std::variant<bool, float>> &UpdateMap);

    /*
     * Virtual methods
     */
    // predicts the occupancy of the Obstacle on the given map for the given time interval
    virtual void computeOccupancyCore(const std::vector<VehicularLanelet *> &lanelets, std::vector<Lane *> &lanes,
                                      timeStruct &timeInterval, class EgoVehicle *egoVehicle,
                                      mpolygon_t &unionLanelets);

    // determine if Obstacle is relevant for the occupancy calculation
    virtual bool possibleIntersection(polygon_type *egoM1Polygon, timeStruct &timeInterval);

    // checks if assumptions for constraints are still valid for the Obstacle
    virtual void manageConstraints();

    // return specific Shape type for sub Obstacle types
    virtual Shape &getGeoShape();

    // Update the Obstacle's properties according to an update map.
    virtual uint8_t updateProperty(const std::string &name, const std::variant<bool, float> &value);

  protected:
    /**
     * @brief      Find lanelets where the Obstacle has approximately the same or 180 degrees moved orientation as the
     Lanelet.
     *
     * @details    This function assumes the Obstacle intersects the lanelets in the lanelets vector.
                       The orientation of the Obstacle is calculated, as is the orientation of the lanelets in the
     lanelets vector. Comparing these orientation with some margin it is determined if the Obstacle is in some lanelets
     with the same orientation or is in some lanelets where the orientation differs by around 180°, i.e. the Obstacle
     moving in the wrong direction (might happen e.g. at overtaking). The
     *
     * @param      lanelets The lanelets where the Obstacle might be in.
     *
     * @param      inLanelet The vector which contains the lanelets where the Obstacle is in.
     *
     * @param      obj The Obstacle for which to determine corresponding lanelets it is in.
     *
     * @return     return type
     */
    bool
    findLaneletsCorrespondingToObstacle(const std::vector<VehicularLanelet *> &lanelets,
                                        std::vector<VehicularLanelet *> &inLanelet); // TODO: make return type clearer

    std::vector<std::vector<occTypes>> occupancyMatrix; // occupancy
    std::vector<Lane *> inLanes;                        // Lane, in which the Obstacle is located in
    std::vector<VehicularLanelet *> inLanelets;         // lanelets, in which the Obstacle is located in
    bool useShape; // if set the whole Shape is used for inferring the current lanes instead of a single center point

    /* defined in subclass */
    double v_max;      // maximum velocity of the Obstacle in m/s
    double a_max;      // maximum absolute acceleration of the Obstacle in m/s^2
    double a_max_long; // maximal longitudinal acceleration
    double a_min_long; // minimal longitudinal acceleration

    // counting number of violations
    bool violated_cvmax{false};
    bool violated_camax{false};

  private:
    double xPosition{0.0};         // x-coordinate of the Obstacle
    double yPosition{0.0};         // y-coordinate of the Obstacle
    double orientation;            // orientation of the Obstacle
    double orientation_error{0.0}; // measurment uncertainty regarding orientation

    double timeStamp{0};
    double velocity{0};           // scalar velocity of the Obstacle in m/s
    double velocity_error{0.0};   // measurement uncertainty regarding velocity
    double acceleration{0};       // absoulte acceleration of the Obstacle in m/s^2
    double acceleration_error{0}; // measurement uncertainty regarding absoulute acceleration
    double offset{0};     // delta_t; used if state of last measurement is preferred instead of the current state
    bool newObst{false};  // true, if the Obstacle appears for the first time
    bool isStatic{false}; // true if Obstacle is static
    Rectangle geoShape;
    std::vector<size_t> reachableLanes; // ids of the reachable lanes
    size_t occType{0};
    size_t id; // unique id

    virtual void updateInLanelets();

    /**
     * @brief      Finds all tracks in which the Obstacle is positioned in.
     *
     * @param      tracks All the tracks to check through.
     *
     * @return     All the tracks the Obstacle is positioned in (determined by Shape or only 2D point).
     */
    template <typename _T_ptr> std::vector<_T_ptr> tracksAtObjPositionOrShape(const std::vector<_T_ptr> &tracks) {
        std::vector<_T_ptr> trackCandidates;
        if (this->getUseShape()) {
            // get lanelets which intersect with Shape of ego Vehicle
            polygon_type polygonShape = this->getOccupancyPolygonShape();
            trackCandidates = findTracksByShape(tracks, polygonShape);
        } else {
            // get lanelets which contain the center of the ego Vehicle
            trackCandidates = findTracksByPosition(tracks, this->getXpos(), this->getYpos());
        }
        return trackCandidates;
    }

    /**
     * @brief      Find all tracks the Obstacle is part of.
     *
     * @details    First find all tracks the Obstacle is positioned in and then check for the tracks which orientiation
     aligns approximately with the orientation of the Obstacle.

     *
     * @param      tracks All the tracks to check through.
     *
     * @return     All the tracks the Obstacle is part of.
     */
    template <typename _T_ptr> std::vector<_T_ptr> getInTracks(const std::vector<_T_ptr> &tracks) {
        std::vector<_T_ptr> tracksAtObjPosition = this->tracksAtObjPositionOrShape(tracks);
        vertice objPos{this->getXpos(), this->getYpos()};
        std::vector<std::optional<double>> tracksOrientation(tracksAtObjPosition.size());
        size_t i;
        std::vector<_T_ptr> inTracks;

        /*
         * assume that a traffic participant is only in a track, if its
         * orientation differs less than +- pi/5 from the track orientation
         */
        const auto validOrientations = Config::getValidTrackOrientations();
        double trackOrientation;

        for (i = 0; i < tracksAtObjPosition.size(); i++) {

            trackOrientation = calcAngleOfVerticesAtPosition(tracksAtObjPosition[i]->getCenterVertices(), objPos);
            tracksOrientation[i] = orientationToTrack(this->getOrientation(), trackOrientation,
                                                      this->getOrientationError(), validOrientations);

            if (tracksOrientation[i] && tracksOrientation[i].value() >= 0) {

                inTracks.push_back(tracksAtObjPosition[i]);
            }
        }

        // consider tracks with opposite direction, if there is no track with appropriate orientation
        if (inTracks.size() == 0) {
            for (i = 0; i < tracksAtObjPosition.size(); i++) {
                if (tracksOrientation[i] && tracksOrientation[i].value() < 0) {
                    inTracks.emplace_back(tracksAtObjPosition[i]);
                }
            }
        }
        return inTracks;
    }
};

//#include "Obstacle.ipp"
