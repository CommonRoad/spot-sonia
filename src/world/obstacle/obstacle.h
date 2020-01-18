
#ifndef HEADER_OBSTACLE_NEW
#define HEADER_OBSTACLE_NEW

#include "../../auxiliaryDefs/structs.h"
#include "../../geometry/shape.h"
#include "../lane/lane.h"
#include "../lanelets/vehicularLanelet.h"
#include "../../geometry/rectangle.h"
#include <variant>

enum class classType { Truck = 1, Car, Motorcycle, Bicycle, Pedestrian, Static }; // ToDo: required?

struct occTypes {
    std::vector<lane *> forLane;
    std::vector<polygon_type> vertices;
    timeStruct timeInterval;
    double minVelo;
    double maxVelo;
};

class obstacle {
  public:
    obstacle() {
        orientation_error = 0.0;
        occType = 0;
        timeStamp = 0;
        occupancyMatrix = std::vector<std::vector<occTypes>>{};
        inLane = std::vector<lane *>{};
        xPosition = 0.0;
        yPosition = 0.0;
        newObst = false;
        velocity = 0;
        velocity_error = 0.0;
        acceleration = 0;
        acceleration_error = 0;
        offset = 0;
        reachableLanes = std::vector<size_t>{};
        violated_cvmax = false;
        violated_camax = false;
        isStatic = false;
    }
    virtual ~obstacle(){};

    /*
     * setter functions
     */
    void setId(const size_t &num);
    void setPosition(const double &x, const double &y);
    void setOrientation(const double &value);
    void setOrientationError(const double &value);
    void addInLane(lane *l);
    void addInLanelet(vehicularLanelet *l);
    void setOccType(const size_t type);
    void setTimeStamp(const double stamp);
    void setOccupancyMatrix(const std::vector<std::vector<occTypes>> &occMatrix);
    void setOccupancyMatrix(const std::vector<std::vector<occTypes>> &&occMatrix);
    void setClassProb(const double prob);
    void setClassType(const classType t);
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
    void setReachableLanes(std::vector<lane *> lanes);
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
    std::vector<lane *> getInLane() const;
    std::vector<vehicularLanelet *> getInLanelets() const;
    const std::vector<std::vector<occTypes>> &getOccupancyMatrix() const;
    const std::vector<std::vector<occTypes>> *getOccupancyMatrixPtr();
    size_t getOccType() const;
    double getTimeStamp() const;
    double getClassProb() const;
    classType getClassType() const;
    virtual std::vector<trajLane> getTrajectory() const;
    bool getNewObst() const;
    const bool getUseShape() const;
    const polygon_type getOccupancyPolygonShape();
    const bool getIsStatic() const;

    virtual void updateInLane(std::vector<lane *> &lanes);
    virtual void updateInLanelets(std::vector<vehicularLanelet *> &lanelets);

    uint8_t updateProperties(const std::map<std::string, std::variant<bool, float>> &UpdateMap);

    /*
     * Virtual methods
     */
    // predicts the occupancy of the obstacle on the given map for the given time interval
    virtual void computeOccupancyCore(std::vector<vehicularLanelet *> &lanelets, std::vector<lane *> &lanes,
                                      timeStruct &timeInterval, obstacle *egoVehicle, mpolygon_t &unionLanelets);

    // determine if obstacle is relevant for the occupancy calculation
    virtual bool possibleIntersection(polygon_type *egoM1Polygon, timeStruct &timeInterval);

    // checks if assumptions for constraints are still valid for the obstacle
    virtual void manageConstraints();

    // return specific shape type for sub obstacle types
    virtual shape &getGeoShape();

    // Update the obstacle's properties according to an update map.
    virtual uint8_t updateProperty(const std::string &name, const std::variant<bool, float> &value);

  protected:
    std::vector<std::vector<occTypes>> occupancyMatrix; // occupancy
    std::vector<lane *> inLane;                         // lane, in which the obstacle is located in
    std::vector<vehicularLanelet *> inLanelets;         // lanelets, in which the obstacle is located in
    bool useShape; // if set the whole shape is used for inferring the current lanes instead of a single center point

    /* defined in subclass */
    double v_max;      // maximum velocity of the obstacle in m/s
    double a_max;      // maximum absolute acceleration of the obstacle in m/s^2
    double a_max_long; // maximal longitudinal acceleration
    double a_min_long; // minimal longitudinal acceleration

    // counting number of violations
    bool violated_cvmax;
    bool violated_camax;

  private:
    size_t id;                // unique id
    double xPosition;         // x-coordinate of the obstacle
    double yPosition;         // y-coordinate of the obstacle
    double orientation;       // orientation of the obstacle
    double orientation_error; // measurment uncertainty regarding orientation

    size_t occType;
    double timeStamp;
    double classProb; // Probability that the object is of the respective class
    classType type;
    bool newObst; // true, if the obstacle appears for the first time

    double velocity;           // scalar velocity of the obstacle in m/s
    double velocity_error;     // measurement uncertainty regarding velocity
    double acceleration;       // absoulte acceleration of the obstacle in m/s^2
    double acceleration_error; // measurement uncertainty regarding absoulute acceleration
    double offset;             // delta_t; used if state of last measurement is preferred instead of the current state
    std::vector<size_t> reachableLanes; // ids of the reachable lanes

    bool isStatic; // true if obstacle is static
    rectangle geoShape;

    //
    /**
     * @brief      Finds all tracks in which the obstacle is positioned in.
     *
     * @param      tracks All the tracks to check through.
     *
     * @return     All the tracks the obstacle is positioned in (determined by shape or only 2D point).
     */
    template <typename _T_ptr> std::vector<_T_ptr> tracksAtObjPositionOrShape(std::vector<_T_ptr> &tracks);

    /**
     * @brief      Find all tracks the obstacle is part of.
     *
     * @details    First find all tracks the obstacle is positioned in and then check for the tracks which orientiation
     aligns approximately with the orientation of the obstacle.

     *
     * @param      tracks All the tracks to check through.
     *
     * @return     All the tracks the obstacle is part of.
     */
    template <typename _T_ptr> std::vector<_T_ptr> getInTracks(std::vector<_T_ptr> &tracks);
};

#include "obstacle.ipp"

#endif
