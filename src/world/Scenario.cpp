//######################################################################################################################
//DESCRIPTION: Implementation of the class "Scenario"
//######################################################################################################################


#include "Scenario.h"
#include "lanelets/lanelet_operations.h"


// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
Scenario::Scenario(std::vector<std::shared_ptr<vehicularLanelet>>&& tempLanelet,
        std::vector<std::shared_ptr<dynamicObstacle>>&& tempDynObstacle,
                   std::shared_ptr<egoVehicle>&& tempEgoCar):
        VehLaneletList(std::move(tempLanelet)), DynObstacleList(std::move(tempDynObstacle)), EgoCar(std::move(tempEgoCar))
{
    std::cout << "Constructor of Scenario" << std::endl; // only for testing
    PredictionDone = false;
    Scenario::timeInterval.startingTime = 0;
    Scenario::timeInterval.timeStep = 0;
    Scenario::timeInterval.ending = 0;
    Scenario::TimeElapsed = 0;

    //Only for debugging purposes (check if lanelets were created correctly
#if 0
    std::cout << std::endl << "Given lanelets: " << std::endl;
    for(std::size_t i=0; i<VehLaneletList.size(); ++i)
    {
        std::cout << i+1 <<"-th lanelet:" << std::endl;
        std::cout << *(VehLaneletList.at(i)) << std::endl;
    }
#endif

    std::cout << "Create Lanes" << std::endl;
    createLanesFromLanelets();
    std::cout << std::endl << "Created lanes: " << LaneList.size() << std::endl;
#if 1
    for(std::size_t i=0; i<LaneList.size(); ++i)
    {
        std::cout << i+1 <<"-th lane:" << std::endl;
        std::cout << *(LaneList.at(i)) << std::endl;
    }
#endif

}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
Scenario::~Scenario()
{
    std::cout << "Destructor of Scenario" << std::endl; // only for testing
}


// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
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

    //std::cout << "Created starting lanes" << std::endl;

    //The Lanelist contains the curret starting lanelets at this point
    //Go through Lanes and add the successors of the last lanelet
    //At a road fork: Copy the current lane and add a new lane at the end of the vector
    //The outer loop gets dynamically enlarged with additional road forks
    bool cycle = false;
    //auto ItLaneList = LaneList.begin();
    auto size = LaneList.size();
    //while(ItLaneList != LaneList.end())
    for (std::vector<std::shared_ptr<lane>>::size_type LaneIndex = 0; LaneIndex < size; ++LaneIndex)
    {
        //std::cout << "Number of lanes: " << LaneList.size() << std::endl;
        //The number of successors indicate a road fork
        //std::vector <vehicularLanelet*> LastInLane = (*ItLaneList)->getAssLanelets().back()->getSuccessors();
        std::vector <vehicularLanelet*> LastInLane = LaneList.at(LaneIndex)->getAssLanelets().back()->getSuccessors();
        while (!LastInLane.empty() && !cycle)
        {
            //std::cout << "Number of successors: " << LastInLane.size() << std::endl;
            for (size_t k = 0; k < LastInLane.size(); k++)
            {
                //One successor (size() = 1) = continue through lanelets
                //Multiple successors (size() > 1) = first successor is the current lane, the others build a new one
                //the new lanes contain all the previous information (is copied)
                if (k == 0)
                {
                    //Check if the lanelet Id is already in the assembly (== cycle)
                    //for (size_t i = 0; i < (*ItLaneList)->getAssLanelets().size(); i++)
                    for (size_t i = 0; i < LaneList.at(LaneIndex)->getAssLanelets().size(); i++)
                    {
                        //if (LastInLane.at(k)->getId() == (*ItLaneList)->getAssLanelets().at(i)->getId())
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
                        //Move the vertice information to lane instance (note, that the first verrtice should be and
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
                    //Move the vertice information to lane instance (note, that the first verrtice should be and
                    //is ignored (shares it with previous lanelet)
                    tempLaneObject->addLeftBorderVertices(std::move(LastInLane.at(k)->getLeftBorder()));
                    tempLaneObject->addRightBorderVertices(std::move(LastInLane.at(k)->getRightBorder()));
                    tempLaneObject->addCenterVertices(std::move(LastInLane.at(k)->getCenter()));

                    std::vector <double> speedlim(LastInLane.at(k)->getLeftBorder().size()-1, LastInLane.at(k)->getSpeedLimit());
                    LaneList.at(LaneIndex)->addSpeedLimit(std::move(speedlim));

                    //std::cout << "Push back fork" << std::endl;
                    LaneList.emplace_back(std::move(tempLaneObject));
                    ++size; //Added new lane
                    //std::cout << "Added new road fork" << std::endl;
                }
            }
            //std::cout << "Next successor: " << std::endl;
            LastInLane = LaneList.at(LaneIndex)->getAssLanelets().back()->getSuccessors();
            //std::cout << "Last in lane size: " << LastInLane.size() << std::endl;
            //std::cout << "Last in lane empty: " << LastInLane.empty() << std::endl;
        }
        cycle= false;
        //std::cout << "Next lane: " << std::endl;
        //ItLaneList++;
    }

}

// ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
std::vector<std::shared_ptr<vehicularLanelet>>
Scenario::getVehicularLaneletList() {
  return Scenario::VehLaneletList;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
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


// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
uint8_t Scenario::doOccupancyPrediction(const float& GiveStartTime, const float& GiveTimeStep, const float& GiveEndTime, const int& NumThreads)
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

    // Record start time
    auto start = std::chrono::high_resolution_clock::now();

    std::cout << "Number of obstacles: " << DynObstacleList.size() << std::endl;
    std::cout << "Number of lanelets: " << VehLaneletList.size() << std::endl;
    std::cout << "Number of lanes: " << LaneList.size() << std::endl;

    omp_set_num_threads(NumThreads); // set number of threads for all regions which are paralellized with OpenMP

    //Todo: Do this already when creating lanes?
    #pragma omp parallel for schedule(guided)
    for (size_t i = 0; i < LaneList.size(); i++)
    {
        LaneList[i]->calculateShortestPath();
        LaneList[i]->constructOuterPolygon();
        LaneList[i]->calcCenterVerticesDistances();
        LaneList[i]->calcMaxSpeedLimit();
    }

    //Tests for const pointer to const value interaction
    //const std::shared_ptr<const lane> tester = LaneList[0]; //This does work
    //const std::shared_ptr<const lane> tester2 = tester;     //This does also work
    //std::shared_ptr<lane> tester3 = tester2;          //This obviously doesn't work
    //std::shared_ptr<const lane> tester3 = tester2;          //This works
    //todo: Clarify what should be done where: Completeley rework given parameters + make more clear, when pointer values are changed
    // The given pointers should be const std::vector <const std::shared_ptr<const lane>> if they only read
    // (Don't allow subfunctions to change values if not needed --> Use const): Part of level 2 architecture change
    //Update ego vehicle properties
    std::cout << "Update egoVehicle: " <<  std::endl;
    EgoCar->manageConstraints();
    //Todo: Remove conversion
    std::vector<lane*> TempLanelist; //Temporary conversion solution (should later be fixed)
    for (auto &LanePtr : LaneList) {
        TempLanelist.push_back(LanePtr.get()); //Store raw pointers from share_ptrs (should only be a temporary solution)
    }
    EgoCar->updateInLane(TempLanelist);

    //Todo: Remove conversion
    std::vector<vehicularLanelet*> TempLaneletlist; //Temporary conversion solution (should later be fixed)
    for (auto &LaneletPtr : VehLaneletList) {
        TempLaneletlist.push_back(LaneletPtr.get()); //Store raw pointers from share_ptrs (should only be a temporary solution)
    }
    EgoCar->updateInLanelets(TempLaneletlist);
    EgoCar->calcTrajectory(timeInterval);


    //Todo: Remove conversion
    std::vector<obstacle*> TempObstacleList;
    for (auto &ObstPtr : DynObstacleList) {
        TempObstacleList.push_back(ObstPtr.get()); //Store raw pointers from share_ptrs (should only be a temporary solution)
    }
    EgoCar->calcM3Bound(TempObstacleList, timeInterval);


    mpolygon_t unionLanelets = unify_lanelets(TempLaneletlist);

    auto finish = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> elapsed = finish - start;
    std::cout << "Elapsed time setup: " << elapsed.count() <<  " s\n\n";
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


// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//Note with C++11 the std::vector isn't allowed to hold const or references
//Other note: std::vector<unique_ptr<const T>> vec; is allowed -->Usable for other containers
std::vector<std::tuple< size_t, const std::vector<std::vector<occTypes>>* >> Scenario::getOccupcancyMatrices() const
//void Scenario::getOccupcancyMatrices() const
{
    std::vector<  std::tuple< size_t, const std::vector<std::vector<occTypes>>* >> tempTupleList;
    for(auto it=DynObstacleList.begin();it!=DynObstacleList.end();++it)
    {
        tempTupleList.emplace_back(std::make_tuple((*it)->getId(), (*it)->getOccupancyMatrixPtr()));

        /*auto test = *((*it)->getOccupancyMatrixPtr());
        std::cout << "Occupancy List in getOccupcancyMatrices:" << std::endl;
        std::cout << "Number of timestep prediction: " << test.size() << std::endl;
        std::cout << "Size at timestep 0: " << (test)[0].size() << std::endl;
        std::cout << "Size at timestep 1: " << (test)[1].size() << std::endl;
        std::cout << "Size at timestep 2: " << (test)[2].size() << std::endl;
        std::cout << "Size at timestep 3: " << (test)[3].size() << std::endl;
        std::cout << "Size at timestep 4: " << (test)[4].size() << std::endl;

        auto tupletest = tempTupleList.back();
        //std::cout << "Tupllist" << std::endl;
        //size_t testID = std::get<0>(tupletest);
        //std::cout << "Tupllist ID:" << testID << std::endl;
        const std::vector<std::vector<occTypes>>* test2 = std::get<1>(tupletest);
        std::cout << "Occupancy List in getOccupcancyMatrices afte assignment:" << std::endl;
        std::cout << "Number of timestep prediction: " << test2->size() << std::endl;
        std::cout << "Size at timestep 0: " << (*test2)[0].size() << std::endl;
        std::cout << "Size at timestep 1: " << (*test2)[1].size() << std::endl;
        std::cout << "Size at timestep 2: " << (*test2)[2].size() << std::endl;
        std::cout << "Size at timestep 3: " << (*test2)[3].size() << std::endl;
        std::cout << "Size at timestep 4: " << (*test2)[4].size() << std::endl; */
    }

    return tempTupleList; //todo: Check if this can be done more efficiently / If it makes more sense to return other information
}