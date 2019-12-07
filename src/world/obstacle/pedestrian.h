/*
 * representation for pedestrian obstacles.
 */

#ifndef HEADER_PEDESTRIAN
#define HEADER_PEDESTRIAN

#include "../../geometry/circle.h"
#include "dynamicObstacle.h"

class pedestrian : public dynamicObstacle {
  public:
    /*
     * constructor
     */
    pedestrian() : dynamicObstacle() {
        num_vert = 24;
        computeOccDynamicBased = true;
        computeOccRuleBased = true;
        bstop = true;
        bperp = true;
        bslack = true;
        bprio = true;
        a_max = 0.6;
        a_stop = 0.6;
        v_max = 2;  // 7.2 km/h
        dperp = 2;  // Pre-defined width of perpendicular crossing
        dslack = 1; // distance by how much the vehicular lanelets can be entered
        compute_bSlack = true;
        compute_bStop = true;
        compute_bPerp = true;
        notOnRoad = true;
        alpha_perp = M_PI / 3;
        prev_maxVelo = 0;
        firstOccurence = true;
        O_perp = polygon_type{};
        geoShape = new circle();
    }

    pedestrian(double amax, double astop, double vmax, size_t numVert, bool occDynamicBased, bool occRuleBased,
               double d_slack, bool b_stop, bool b_slack, bool b_perp)
        : dynamicObstacle() {
        num_vert = numVert;
        computeOccDynamicBased = occDynamicBased;
        computeOccRuleBased = occRuleBased;
        bprio = true;
        bslack = b_slack;
        a_max = amax;
        a_stop = astop;
        bstop = b_stop;
        bperp = b_perp;
        dslack = d_slack;      // distance by how much the vehicular lanelets can be entered
        v_max = vmax;          // 7.2 km/h
        dperp = 2;             // Pre-defined width of perpendicular crossing
        compute_bSlack = true; // true;
        compute_bStop = true;  // true;
        compute_bPerp = true;
        notOnRoad = true;
        alpha_perp = M_PI / 3;
        prev_maxVelo = 0;
        firstOccurence = true;
        O_perp = polygon_type{};
        geoShape = new circle();
    }

    virtual ~pedestrian() {}

    uint8_t updateProperty(const std::string &name, const std::variant<bool, float> &value) override;

    /*
     * setter functions
     */
    void setNumVert(const size_t num);
    void setComputeOccDynamicBased(const bool val);
    void setComputeOccRuleBased(const bool val);
    void setbStop(const bool val);
    void setbPerp(const bool val);
    void setbPrio(const bool val);
    void setPRoadBoundary(const vertice vert);
    void setdPerp(const double perp);
    void setbSlack(const bool val);
    void setdSlack(const double val);
    void setAstop(const double val);
    void setCompute_bSlack(const double val);
    void setCompute_bStop(const double val);
    void setCompute_bPerp(const double val);
    void setNotOnRoad(const bool val);
    void setAlpha_perp(const double val);
    void setPrevVelo(const double velo);
    void setOperp(const polygon_type poly);
    // void setGeoShape(shape *geoShape) override;

    /*
     * getter functions
     */
    size_t getNumVert() const;
    bool getComputeOccDynamicBased() const;
    bool getComputeOccRuleBased() const;
    bool getbStop() const;
    bool getbPerp() const;
    vertice getPRoadBoundary() const;
    double getdPerp() const;
    double getAstop() const;
    double getdSlack() const;
    bool getbSlack() const;
    bool getbPrio() const;
    bool getCompute_bSlack() const;
    bool getCompute_bStop() const;
    bool getCompute_bPerp() const;
    bool getNotOnRoad() const;
    double getAlpha_perp() const;
    double getPrevVelo() const;
    polygon_type getOperp() const;
    shape *getGeoShape() override;

    // Implementation of virtual functions (forced by parent class)
    // predicts the occupancy of the obstacle on the given map for the given time interval
    void computeOccupancyCore(std::vector<vehicularLanelet *> &lanelets, std::vector<lane *> &lanes,
                              timeStruct &timeInterval, obstacle *egoVehicle, mpolygon_t &unionLanelets);

    // determines if there is a possible intersection with the ego vehicle for the time horizon
    bool possibleIntersection(polygon_type *egoM1Polygon, timeStruct &timeInterval);

    /*
     * function to compute acceleration-constrained
     * occupancy of pedestrians for the given time interval in the local
     * coordinate system of the pedestrian (i.e. origin at its initial position
     * and x-axis aligned with its velocity vector)
     */
    polygon_type accOccPedestrian(double t, double dt);

  private:
    /* constraints for occupancy prediction*/
    size_t num_vert; // number of vertices for circumscribing polygons
    bool computeOccDynamicBased;
    bool computeOccRuleBased;

    /*
     * bstop
     * true: does not enter vehicular lanelets
     * false: brakes with a_stop when stepping on vehicular lanelet boundary
     */
    bool bstop;

    /*
     * bperp
     * true: does not enter vehicular lanelets
     * false: takes shortest perpendicular crossing
     */
    bool bperp;
    double alpha_perp;
    polygon_type O_perp;

    /*
     * bprio
     * true: enters only crossings with higher priorit
     * false: enters all crossings
     */
    bool bprio;

    /*
     * bslack
     * true: does not enter vehicular lanelet
     * false: enters vehicular lanelets by the margin dslack
     */
    bool bslack;

    vertice pRoadBoundary;
    double dperp;
    double dslack;
    double a_stop;

    // if set to false, rule based constraint will not be taken into account
    bool compute_bSlack;
    bool compute_bStop;
    bool compute_bPerp;

    // if set to false, pedestrian is assumed to be already on the road (overwrites inLanelet.empty())
    bool notOnRoad;

    bool firstOccurence; // is this the first time the pedestrian is detected in the measurements
    double prev_maxVelo; // maximum initial velocity of previous measurement v_0 + \Delta_v

    // shape type
    circle *geoShape;
};

#endif
