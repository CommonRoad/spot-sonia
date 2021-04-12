/*
 * representation for Pedestrian obstacles.
 */

#ifndef HEADER_PEDESTRIAN_NEW
#define HEADER_PEDESTRIAN_NEW
#include "../../geometry/Circle.h"
#include "Obstacle.h"

class Pedestrian : public Obstacle {
  public:
    /*
     * constructor
     */
    Pedestrian() : Obstacle() {
        a_max = a_max_pedestrian;
        v_max = v_max_pedestrian;
        O_perp = polygon_type{};
    }

    Pedestrian(double amax, double astop, double vmax, size_t numVert, bool occDynamicBased, bool occRuleBased,
               double d_slack, bool b_stop, bool b_slack, bool b_perp)
        : Obstacle() {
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
    Pedestrian(const Pedestrian &) = default;            // copy constructor
    Pedestrian &operator=(const Pedestrian &) = default; // copy assignment
    Pedestrian(Pedestrian &&) = default;                 // move constructor
    Pedestrian &operator=(Pedestrian &&) = default;      // move assignment
    ~Pedestrian() override = default;                    // virtual destructor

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
     * coordinate system of the Pedestrian (i.e. origin at its initial position
     * and x-axis aligned with its velocity vector)
     */
    polygon_type accOccPedestrian(double t, double dt);

    /*
     * Overriden methods
     */
    // predicts the occupancy of the Obstacle on the given map for the given time interval
    void computeOccupancyCore(const std::vector<VehicularLanelet *> &lanelets, std::vector<Lane *> &lanes,
                              timeStruct &timeInterval, EgoVehicle *egoVehicle, mpolygon_t &unionLanelets) override;

    // determines if there is a possible intersection with the ego Vehicle for the time horizon
    bool possibleIntersection(polygon_type *egoM1Polygon, timeStruct &timeInterval) override;

    // checks if assumptions for constraints are still valid for the Obstacle
    void manageConstraints() override;

    // return specific Shape type for sub Obstacle types
    Shape &getGeoShape() override;

    uint8_t updateProperty(const std::string &name, const std::variant<bool, float> &value) override;

  private:
    Circle geoShape;     // Shape type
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
    double a_max_pedestrian{0.6};
    double v_max_pedestrian{2.0};

    bool bstop{true}; // true: does not enter vehicular lanelets
                      // false: brakes with a_stop when stepping on vehicular Lanelet boundary

    bool bperp{true}; // true: does not enter vehicular lanelets
                      // false: takes shortest perpendicular crossing

    bool bprio{true}; // true: enters only crossings with higher priorit
                      // false: enters all crossings

    bool bslack{true}; // true: does not enter vehicular Lanelet
                       // false: enters vehicular lanelets by the margin dslack

    // if set to false, Pedestrian is assumed to be already on the road (overwrites inLanelet.empty())
    bool notOnRoad{true};
    bool firstOccurence{true}; // is this the first time the Pedestrian is detected in the measurements
};

#endif
