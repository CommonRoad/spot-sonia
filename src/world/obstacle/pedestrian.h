/*
 * representation for pedestrian obstacles.
 */

#ifndef HEADER_PEDESTRIAN_NEW
#define HEADER_PEDESTRIAN_NEW
#include "../../auxiliaryDefs/default_obstacle_parameters.h"
#include "../../geometry/circle.h"
#include "obstacle.h"

class pedestrian : public obstacle {
  public:
    /*
     * constructor
     */
    pedestrian() : obstacle() {
        a_max = default_obstacle_parameters::pedestrian_a_max;
        v_max = default_obstacle_parameters::pedestrian_v_max;
        O_perp = polygon_type{};
    }

    pedestrian(double amax, double astop, double vmax, size_t numVert, bool occDynamicBased, bool occRuleBased,
               double d_slack, bool b_stop, bool b_slack, bool b_perp)
        : obstacle() {
        num_vert = numVert;
        computeOccDynamicBased = occDynamicBased;
        computeOccRuleBased = occRuleBased;
        bslack = b_slack;
        a_max = amax;
        a_stop = astop;
        bstop = b_stop;
        bperp = b_perp;
        dslack = d_slack;
        v_max = vmax;
        O_perp = polygon_type{};
    }
    pedestrian(const pedestrian &) = default;            // copy constructor
    pedestrian &operator=(const pedestrian &) = default; // copy assignment
    pedestrian(pedestrian &&) = default;                 // move constructor
    pedestrian &operator=(pedestrian &&) = default;      // move assignment
    ~pedestrian() override = default;                    // virtual destructor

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

    /*
     * function to compute acceleration-constrained
     * occupancy of pedestrians for the given time interval in the local
     * coordinate system of the pedestrian (i.e. origin at its initial position
     * and x-axis aligned with its velocity vector)
     */
    polygon_type accOccPedestrian(double t, double dt);

    /*
     * Overriden methods
     */
    // predicts the occupancy of the obstacle on the given map for the given time interval
    void computeOccupancyCore(std::vector<vehicularLanelet *> &lanelets, std::vector<lane *> &lanes,
                              timeStruct &timeInterval, EgoVehicle *egoVehicle, mpolygon_t &unionLanelets) override;

    // determines if there is a possible intersection with the ego vehicle for the time horizon
    bool possibleIntersection(polygon_type *egoM1Polygon, timeStruct &timeInterval) override;

    // checks if assumptions for constraints are still valid for the obstacle
    void manageConstraints() override;

    // return specific shape type for sub obstacle types
    shape &getGeoShape() override;

    uint8_t updateProperty(const std::string &name, const std::variant<bool, float> &value) override;

  private:
    circle geoShape;     // shape type
    size_t num_vert{24}; // number of vertices for circumscribing polygons
    polygon_type O_perp;
    vertice pRoadBoundary;

    bool computeOccDynamicBased{true};
    bool computeOccRuleBased{true};
    bool compute_bSlack{true}; // if set to false, rule based constraint will not be taken into account
    bool compute_bStop{true};
    bool compute_bPerp{true};

    double alpha_perp{M_PI / 3};
    double dperp{2};
    double dslack{1};
    double a_stop{0.6};
    double prev_maxVelo{0}; // maximum initial velocity of previous measurement v_0 + \Delta_v

    bool bstop{true}; // true: does not enter vehicular lanelets
                      // false: brakes with a_stop when stepping on vehicular lanelet boundary

    bool bperp{true}; // true: does not enter vehicular lanelets
                      // false: takes shortest perpendicular crossing

    bool bprio{true}; // true: enters only crossings with higher priorit
                      // false: enters all crossings

    bool bslack{true}; // true: does not enter vehicular lanelet
                       // false: enters vehicular lanelets by the margin dslack

    // if set to false, pedestrian is assumed to be already on the road (overwrites inLanelet.empty())
    bool notOnRoad{true};
    bool firstOccurence{true}; // is this the first time the pedestrian is detected in the measurements
};

#endif
