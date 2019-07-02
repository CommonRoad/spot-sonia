//######################################################################################################################
//DESCRIPTION: Implementation of the class "Scenario"
//######################################################################################################################


#include "Scenario.h"
#include "lanelets/lanelet_operations.h"


// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Constructor of Scenario class
///
///  Gets rvalue references and moves them to
///  Additionally the lanes are created during construction.
///
/// \param[in] Id = Unique scenario-ID (shouldn't be already used by other scenario)
/// \param[in] tempLanelet = rvalue-Reference to container with vehicularLanelets (gets plundered)
/// \param[in] tempDynObstacle = rvalue-Reference to container with dynamicObstacles (gets plundered)
/// \param[in] tempEgoCar = rvalue-Reference to egoVehicle pointer
Scenario::Scenario(std::vector<std::shared_ptr<vehicularLanelet>>&& tempLanelet,
        std::vector<std::shared_ptr<dynamicObstacle>>&& tempDynObstacle,
                   std::shared_ptr<egoVehicle>&& tempEgoCar):
        VehLaneletList(std::move(tempLanelet)), DynObstacleList(std::move(tempDynObstacle)), EgoCar(std::move(tempEgoCar))
{
    PredictionDone = false;
    Scenario::timeInterval.startingTime = 0;
    Scenario::timeInterval.timeStep = 0;
    Scenario::timeInterval.ending = 0;
    Scenario::TimeElapsed = 0;

    //Only for debugging purposes (check if lanelets were created correctly with overloaded ostream)
#if 0
    std::cout << std::endl << "Given lanelets: " << std::endl;
    for(std::size_t i=0; i<VehLaneletList.size(); ++i)
    {
        std::cout << i+1 <<"-th lanelet:" << std::endl;
        std::cout << *(VehLaneletList.at(i)) << std::endl;
    }
#endif

    createLanesFromLanelets(); //Upon creation the lanelets are structured into lanes
#if 0
    for(std::size_t i=0; i<LaneList.size(); ++i)
    {
        std::cout << i+1 <<"-th lane:" << std::endl;
        std::cout << *(LaneList.at(i)) << std::endl;
    }
#endif

}



// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
Scenario::~Scenario()
{
    //Smart pointers handle the destruction
}


// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Uses the information from the lanelets (member variable) to construct the lanes (also member)
///
///  Private member function, that is called by constructor and possibly also later after an update of the lanelets
///
void Scenario::createLanesFromLanelets()
{
    //Get the starting points of the lanes (lanelets that don't have predecessor)
    std::vector <vehicularLanelet*> firstLanelets = Scenario::findLaneStarts();

    for (auto itv = firstLanelets.begin(); itv != firstLanelets.end(); itv++)
    {
        //set the vehicularLanelet properties of the ith first vehicularLanelet into the list
        std::shared_ptr<lane> tempLaneObject = std::make_shared<lane>();
        tempLaneObject->setLeftBorderVertices((*itv)->getLeftBorder());
        tempLaneObject->setRightBorderVertices((*itv)->getRightBorder());
        tempLaneObject->setAssemblingLanelets(std::vector <vehicularLanelet*>{(*itv)});
        //set speed limit for each lane in m/s at each vertice
        std::vector <double> speedLim((*itv)->getLeftBorder().size(), (*itv)->getSpeedLimit());
        tempLaneObject->setSpeedLimit(speedLim);
        tempLaneObject->setCenterVertices((*itv)->getCenter());

        LaneList.emplace_back(std::move(tempLaneObject));
    }

    //The Lanelist contains the curret starting lanelets at this point (start different lanes for sure)
    //Go through current Lanes and add the successors of the last lanelet
    //At a road fork: Copy the current lane and add a new lane at the end of the vector
    //The outer loop gets dynamically enlarged with additional road forks
    bool cycle = false;
    auto size = LaneList.size();
    for (std::vector<std::shared_ptr<lane>>::size_type LaneIndex = 0; LaneIndex < size; ++LaneIndex)
    {
        //The number of successors indicate a road fork
        std::vector <vehicularLanelet*> LastInLane = LaneList.at(LaneIndex)->getAssLanelets().back()->getSuccessors();
        while (!LastInLane.empty() && !cycle)
        {
            for (size_t k = 0; k < LastInLane.size(); k++)
            {
                //One successor (size() = 1) = continue through lanelets
                //Multiple successors (size() > 1) = first successor is the current lane, the others build a new one
                //the new lanes contain all the previous information (is copied)
                if (k == 0)
                {
                    //Check if the lanelet Id is already in the assembly (== cycle)
                    for (size_t i = 0; i < LaneList.at(LaneIndex)->getAssLanelets().size(); i++)
                    {
                        if (LastInLane.at(k)->getId() == LaneList.at(LaneIndex)->getAssLanelets().at(i)->getId())
                        {
                            cycle = true;
                            std::cout << "The cyclic adjacency of vehicularLanelet has been cut after one cycle!" << std::endl;
                            break;
                        }
                    }
                    if (!cycle)
                    {
                        LaneList.at(LaneIndex)->addAssemblingLanelet(LastInLane.at(k));
                        //Move the vertice information to lane instance (note, that the first vertice should be and
                        //is ignored (shares it with previous lanelet)
                        LaneList.at(LaneIndex)->addLeftBorderVertices(std::move(LastInLane.at(k)->getLeftBorder()));
                        LaneList.at(LaneIndex)->addRightBorderVertices(std::move(LastInLane.at(k)->getRightBorder()));
                        LaneList.at(LaneIndex)->addCenterVertices(std::move(LastInLane.at(k)->getCenter()));

                        std::vector <double> speedlim(LastInLane.at(k)->getLeftBorder().size()-1, LastInLane.at(k)->getSpeedLimit());
                        LaneList.at(LaneIndex)->addSpeedLimit(std::move(speedlim));
                    }

                }
                else
                {
                    //Add the new lanes at the end of the list
                    std::shared_ptr<lane> tempLaneObject = std::make_shared<lane>();
                    tempLaneObject->copyLane(*(LaneList.at(LaneIndex).get()));

                    //For the new lanes: Copy previous lane
                    //Already add the specific successor and push back as new lane
                    tempLaneObject->addAssemblingLanelet(LastInLane.at(k));
                    //Move the vertice information to lane instance (note, that the first vertice should be and
                    //is ignored (shares it with previous lanelet)
                    tempLaneObject->addLeftBorderVertices(std::move(LastInLane.at(k)->getLeftBorder()));
                    tempLaneObject->addRightBorderVertices(std::move(LastInLane.at(k)->getRightBorder()));
                    tempLaneObject->addCenterVertices(std::move(LastInLane.at(k)->getCenter()));

                    std::vector <double> speedlim(LastInLane.at(k)->getLeftBorder().size()-1, LastInLane.at(k)->getSpeedLimit());
                    LaneList.at(LaneIndex)->addSpeedLimit(std::move(speedlim));

                    LaneList.emplace_back(std::move(tempLaneObject)); //push back fork
                    ++size; //Added new lane --> Outer loop is increased by one
                }
            }
            LastInLane = LaneList.at(LaneIndex)->getAssLanelets().back()->getSuccessors(); //next successors
            //if no successor --> finished lane (while loop condition met)
            //if one or more successor --> continue lane
        }
        cycle= false;
        //continue building of next lane
    }

}



// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//Todo WriteScenario to XML is moved from SPOT to Scenario class making this function obsolete (for now)
std::vector<std::shared_ptr<vehicularLanelet>>
Scenario::getVehicularLaneletList() {
  return Scenario::VehLaneletList;
}



// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Search the lanelets, that have no predecessors
///
///  The lanelets without predecessors mark beginnings of lanes.
///  This lanelets are thus the starting point for the building of the lanes.
///
std::vector <vehicularLanelet*> Scenario::findLaneStarts() const
{
    std::vector <vehicularLanelet*> noPredLanelets;
    for (size_t i = 0; i < VehLaneletList.size(); i++) {
        if(VehLaneletList.at(i)->getPredecessors().empty()) // lanelet has no predecessor
        {
            noPredLanelets.emplace_back(VehLaneletList.at(i).get());
        }
    }
    return noPredLanelets;
}


// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief This function is called to initiate an occupancy prediction
///
///  All necessary information is fed to Scenario upon constructions or is later updated
///
/// \param[in] StartTime Start time for which the occupancies shall be predicted
/// \param[in] TimeStep Intervall dt in timesteps
/// \param[in] EndTime End time, which is already scaled: TimeStep * NumberOfSteps + StartTime
/// \param[in] NumThreads Number of parallelized loops to improve temporal response
///
/// \returns Number that indicates if run was successful
///          0 = success
///          1 = ScenarioID not found
///          more returnvalues to be defined
/// \note The unit of the time is in TimeSteps (according to Commonroad_Definition)
uint8_t Scenario::doOccupancyPrediction(const float& GiveStartTime, const float& GiveTimeStep, const float& GiveEndTime,
        const int& NumThreads)
{
    //Save parameters for verification (under which conditions was the prediction done
    Scenario::timeInterval.startingTime = GiveStartTime;
    Scenario::timeInterval.timeStep = GiveTimeStep;
    Scenario::timeInterval.ending = GiveEndTime;

    std::cout << "Using Boost "
              << BOOST_VERSION / 100000     << "."  // major version
              << BOOST_VERSION / 100 % 1000 << "."  // minor version
              << BOOST_VERSION % 100                // patch level
              << std::endl;

    auto start = std::chrono::high_resolution_clock::now(); // Record start time

    std::cout << "Number of obstacles: " << DynObstacleList.size() << std::endl;
    std::cout << "Number of lanelets: " << VehLaneletList.size() << std::endl;
    std::cout << "Number of lanes: " << LaneList.size() << std::endl;

    omp_set_num_threads(NumThreads); // set number of threads for all regions which are parallelized with OpenMP

    //Todo: Do this already when creating lanes?
    #pragma omp parallel for schedule(guided)
    for (size_t i = 0; i < LaneList.size(); i++)
    {
        LaneList[i]->calculateShortestPath();
        LaneList[i]->constructOuterPolygon();
        LaneList[i]->calcCenterVerticesDistances();
        LaneList[i]->calcMaxSpeedLimit();
    }


    //todo: Clarify what should be done where: Completeley rework given parameters + make more clear, when pointer values are changed
    // The given pointers should be const std::vector <const std::shared_ptr<const lane>> if they only read
    // (Don't allow subfunctions to change values if not needed --> Use const): Part of level 2 architecture change

    //Todo: Remove conversion
    std::vector<lane*> TempLanelist; //Temporary conversion solution (should later be fixed)
    for (auto &LanePtr : LaneList) {
        TempLanelist.push_back(LanePtr.get()); //Store raw pointers from share_ptrs (should only be a temporary solution)
    }

    std::vector<vehicularLanelet*> TempLaneletlist; //Temporary conversion solution (should later be fixed)
    for (auto &LaneletPtr : VehLaneletList) {
        TempLaneletlist.push_back(LaneletPtr.get()); //Store raw pointers from share_ptrs (should only be a temporary solution)
    }

    std::vector<obstacle*> TempObstacleList;
    for (auto &ObstPtr : DynObstacleList) {
        TempObstacleList.push_back(ObstPtr.get()); //Store raw pointers from share_ptrs (should only be a temporary solution)
    }

    //Update ego vehicle properties
    EgoCar->manageConstraints();
    EgoCar->updateInLane(TempLanelist);
    EgoCar->updateInLanelets(TempLaneletlist);
    EgoCar->calcTrajectory(timeInterval);
    EgoCar->calcM3Bound(TempObstacleList, timeInterval);

    mpolygon_t unionLanelets = unify_lanelets(TempLaneletlist);

    auto finish = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> elapsed = finish - start;
    std::cout << "Elapsed time setup: " << elapsed.count() <<  " s\n";
    start = std::chrono::high_resolution_clock::now();

    //compute the occupancy for all obstacles in the map for the time interval
    //parallelize the prediction of each obstacle
    #pragma omp parallel for schedule(guided)
    for(size_t i = 0; i < DynObstacleList.size(); i++)
    {
        DynObstacleList[i]->manageConstraints();
        DynObstacleList[i]->computeOccupancyCore(TempLaneletlist, TempLanelist, timeInterval, EgoCar.get(), unionLanelets);

        //Todo rewrite underlying functions so that they use std::vector<unique_ptr<const T>> vec
    }

    finish = std::chrono::high_resolution_clock::now();
    elapsed = finish - start;
    std::cout << "Elapsed time: " << elapsed.count() <<  " s\n\n";

    PredictionDone = true;
    TimeElapsed = elapsed.count();
    return 0;
}


// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Read out the occupancyMatrices from the different obstacles
///
///  Stores the occupancy predictions of all the obstacles inside a vector of tuples
///  Tuple consists of obstacle Id and the prediction
///
/// \returns std::vector, that contains tuples of ObstacleIds and their occupancies as occTypes
///          (sorted by lanes and timesteps)
std::vector<std::tuple< size_t, const std::vector<std::vector<occTypes>>* >> Scenario::getOccupcancyMatrices() const
{
    if (PredictionDone) {
        std::vector<std::tuple<size_t, const std::vector<std::vector<occTypes>> * >> tempTupleList;
        for (auto it = DynObstacleList.begin(); it != DynObstacleList.end(); ++it) {
            tempTupleList.emplace_back(std::make_tuple((*it)->getId(), (*it)->getOccupancyMatrixPtr()));
        }
        return tempTupleList; //todo: Check if this can be done more efficiently / If it makes more sense to return other information
    }
    std::cout << "No prediction was done for the selected scenario" << std::endl;
    return {}; //Return empty std::vector

}



//Tests for const pointer to const value interaction
//const std::shared_ptr<const lane> tester = LaneList[0]; //This does work
//const std::shared_ptr<const lane> tester2 = tester;     //This does also work
//std::shared_ptr<lane> tester3 = tester2;          //This obviously doesn't work
//std::shared_ptr<const lane> tester3 = tester2;          //This works
//Note with C++11 the std::vector isn't allowed to hold const or references
//Other note: std::vector<unique_ptr<const T>> vec; is allowed -->Usable for other containers