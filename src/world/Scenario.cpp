//######################################################################################################################
//DESCRIPTION: Implementation of the class "Scenario"
//######################################################################################################################


#include "Scenario.h"


// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
Scenario::Scenario(std::vector<std::shared_ptr<vehicularLanelet>>&& tempLanelet,
        std::vector<std::shared_ptr<dynamicObstacle>>&& tempDynObstacle,
                   std::shared_ptr<egoVehicle>&& tempEgoCar):
        VehLaneletList(std::move(tempLanelet)), DynObstacleList(std::move(tempDynObstacle)), EgoCar(std::move(tempEgoCar))
{
    std::cout << "Constructor of Scenario" << std::endl; // only for testing
    PredictionDone = false;
    StartTime = 0;
    TimeStep = 0;
    EndTime = 0;


    //Only for debugging purposes (check if lanelets were created correctly
#if 0
    std::cout << std::endl << "Given lanelets: " << std::endl;
    for(std::size_t i=0; i<VehLaneletList.size(); ++i)
    {
        std::cout << i+1 <<"-th lanelet:" << std::endl;
        std::cout << *(VehLaneletList.at(i)) << std::endl;
    }

    std::cout << "Create Lanes" << std::endl;
    createLanesFromLanelets();
    std::cout << std::endl << "Created lanes: " << LaneList.size() << std::endl;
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

    std::cout << "Created starting lanes" << std::endl;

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
        std::cout << "Number of lanes: " << LaneList.size() << std::endl;
        //The number of successors indicate a road fork
        //std::vector <vehicularLanelet*> LastInLane = (*ItLaneList)->getAssLanelets().back()->getSuccessors();
        std::vector <vehicularLanelet*> LastInLane = LaneList.at(LaneIndex)->getAssLanelets().back()->getSuccessors();
        while (!LastInLane.empty() && !cycle)
        {
            std::cout << "Number of successors: " << LastInLane.size() << std::endl;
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

                    std::cout << "Push back fork" << std::endl;
                    LaneList.emplace_back(std::move(tempLaneObject));
                    ++size; //Added new lane
                    std::cout << "Added new road fork" << std::endl;
                }
            }
            std::cout << "Next successor: " << std::endl;
            LastInLane = LaneList.at(LaneIndex)->getAssLanelets().back()->getSuccessors();
            std::cout << "Last in lane size: " << LastInLane.size() << std::endl;
            std::cout << "Last in lane empty: " << LastInLane.empty() << std::endl;
        }
        cycle= false;
        std::cout << "Next lane: " << std::endl;
        //ItLaneList++;
    }

    //todo write overloaded std:couts to print the class instances (verify correct functionality)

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
        if(VehLaneletList.at(i)->getPredecessors().size() == 0) // lanelet has no predecessor
        {
            noPredLanelets.emplace_back(VehLaneletList.at(i).get());
        }
    }
    return noPredLanelets;
}

