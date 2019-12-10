/*
 * representation for dynamic obstacles.
 */

#ifndef HEADER_DYNAMICOBSTACLE
#define HEADER_DYNAMICOBSTACLE

#include "obstacle.h"

class dynamicObstacle : public obstacle {
  public:
    /*
     * constructor
     */
    dynamicObstacle() : obstacle() {
        velocity = 0;
        velocity_error = 0.0;
        acceleration = 0;
        acceleration_error = 0;
        offset = 0;
        reachableLanes = std::vector<size_t>{};
        violated_cvmax = false;
        violated_camax = false;
    }

    /*
     * destructor
     */
    virtual ~dynamicObstacle() {}

    virtual uint8_t updateProperty(const std::string &name, const std::variant<bool, float> &value) override;

    /*
     * setter functions
     */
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

    /*
     * verify the restrictions of all constraints by
     * checking whether their limitation has been violated. If the actual
     * property is higher than the constraint, it gets increased.
     * Note that you can modify these rules according to your specification.
     */
    // Implements forced interface function from parent
    // Todo Level 2 architecture changes
    // Todo Especially this function is overriden by child class (which then calls this base function --> streamline)
    // Todo Pedestrain doesn't implement its own manageConstraints, while vehicle does
    virtual void manageConstraints();

    // Todo Check if this can be done differently (here just: forward pure virtual function to next subclass)
    // Result is, that this class gets pure virtual --> Cannot instantiate an object
    // Pure virtual interface functions:
    // predicts the occupancy of the obstacle on the given map for the given time interval
    virtual void computeOccupancyCore(std::vector<vehicularLanelet *> &lanelets, std::vector<lane *> &lanes,
                                      timeStruct &timeInterval, obstacle *egoVehicle, mpolygon_t &unionLanelets,
                                      const std::vector<obstacle *> &obstacles) = 0;

    // determine if obstacle is relevant for the occupancy calculation
    virtual bool possibleIntersection(polygon_type *egoM1Polygon, timeStruct &timeInterval) = 0;

  protected:
    /* defined in subclass */
    double v_max;      // maximum velocity of the obstacle in m/s
    double a_max;      // maximum absolute acceleration of the obstacle in m/s^2
    double a_max_long; // maximal longitudinal acceleration
    double a_min_long; // minimal longitudinal acceleration

    // counting number of violations
    bool violated_cvmax;
    bool violated_camax;

  private:
    double velocity;           // scalar velocity of the obstacle in m/s
    double velocity_error;     // measurement uncertainty regarding velocity
    double acceleration;       // absoulte acceleration of the obstacle in m/s^2
    double acceleration_error; // measurement uncertainty regarding absoulute acceleration
    double offset;             // delta_t; used if state of last measurement is preferred instead of the current state
    std::vector<size_t> reachableLanes; // ids of the reachable lanes
};

#endif
