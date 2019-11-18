#ifndef HEADER_OBSTACLE
#define HEADER_OBSTACLE

#include "../../auxiliaryDefs/structs.h"
#include "../../geometry/shape.h"
#include "../lane/lane.h"
#include "../lanelets/vehicularLanelet.h"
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
    /*
     * constructor
     */
    obstacle();

    /*
     *
     */
    virtual ~obstacle();

    uint8_t updateProperties(const std::map<std::string, std::variant<bool, float>> &UpdateMap);
    virtual uint8_t updateProperty(const std::string &name, const std::variant<bool, float> &value);

    /*
     * setter functions
     */
    void setId(const size_t &num);
    void setPosition(const double &x, const double &y);
    void setOrientation(const double &value);
    void setOrientationError(const double &value);
    void addInLane(lane *l);
    void addInLanelet(vehicularLanelet *l);
    void setShape(std::unique_ptr<shape> gShape);
    void setOccType(const size_t type);
    void setTimeStamp(const double stamp);
    void setOccupancyMatrix(const std::vector<std::vector<occTypes>> &occMatrix);
    void setOccupancyMatrix(const std::vector<std::vector<occTypes>> &&occMatrix);
    void setClassProb(const double prob);
    void setClassType(const classType t);
    void setNewObst(const bool val);
    void useShapeAsRef(const bool val);

    /*
     * getter functions
     */
    size_t getId() const;
    double getXpos() const;
    double getYpos() const;
    double getOrientation() const;
    double getOrientationError() const;
    std::vector<lane *> getInLane() const;
    std::vector<vehicularLanelet *> getInLanelets() const;
    shape *getShape() const;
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

    virtual void updateInLane(std::vector<lane *> &lanes);
    virtual void updateInLanelets(std::vector<vehicularLanelet *> &lanelets);

    // Pure virtual interface functions:
    // predicts the occupancy of the obstacle on the given map for the given time interval
    virtual void computeOccupancyCore(std::vector<vehicularLanelet *> &lanelets, std::vector<lane *> &lanes,
                                      timeStruct &timeInterval, obstacle *egoVehicle, mpolygon_t &unionLanelets) = 0;

    // determine if obstacle is relevant for the occupancy calculation
    virtual bool possibleIntersection(polygon_type *egoM1Polygon, timeStruct &timeInterval) = 0;

    // checks if assumptions for constraints are still valid for the obstacle
    virtual void manageConstraints() = 0;

  protected:
    std::vector<std::vector<occTypes>> occupancyMatrix; // occupancy
    std::vector<lane *> inLane;                         // lane, in which the obstacle is located in
    std::vector<vehicularLanelet *> inLanelets;         // lanelets, in which the obstacle is located in
    bool useShape; // if set the whole shape is used for inferring the current lanes instead of a single center point

  private:
    size_t id;                       // unique id
    double xPosition;                // x-coordinate of the obstacle
    double yPosition;                // y-coordinate of the obstacle
    double orientation;              // orientation of the obstacle
    double orientation_error;        // measurment uncertainty regarding orientation
    std::unique_ptr<shape> geoShape; // geometric shape of the object

    size_t occType;
    double timeStamp;
    double classProb; // Probability that the object is of the respective class
    classType type;
    bool newObst; // true, if the obstacle appears for the first time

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
