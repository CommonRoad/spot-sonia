//######################################################################################################################
//DESCRIPTION: Implementation of the class "Scenario"
//######################################################################################################################


#include "Scenario.h"


// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
Scenario::Scenario(std::vector<std::shared_ptr<vehicularLanelet>>&& tempLanelet):
        LaneletList(std::move(tempLanelet))
{
    std::cout << "Constructor of Scenario" << std::endl; // only for testing

    std::cout << "Given lanelets: First lanelet = " << LaneletList.at(1)->getId() << std::endl;

    std::cout << "Create Lanes" << std::endl;
    createLanesFromLanelets();
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
Scenario::~Scenario()
{
    std::cout << "Destructor of Scenario" << std::endl; // only for testing
}


// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void Scenario::createLanesFromLanelets()
{
    std::vector <std::shared_ptr <vehicularLanelet>> firstLanelets = findLaneStarts();
    size_t size = firstLanelets.size();
    size_t m;

    for (size_t i = 0; i < size; i++)
    {

        /* the size of laneStruct might have changed after the recursive function
        *  combinevehicularLaneletAndSuccessors(). hence, set the new variable m to write
        *  into the next empty row of the struct
        */

        m = LaneList.size() + 1;

        //set the vehicularLanelet properties of the ith first vehicularLanelet into the list
        std::shared_ptr<lane> tempLaneObject = std::make_shared<lane>();
        tempLaneObject->setLeftBorderVertices(firstLanelets.at(i)->getLeftBorder());
        tempLaneObject->setRightBorderVertices(firstLanelets.at(i)->getRightBorder());
        tempLaneObject->setAssemblingLanelets(std::vector <std::shared_ptr <vehicularLanelet>>{firstLanelets.at(i)});

        std::vector <double> speedLim(firstLanelets.at(i)->getLeftBorder().size(), firstLanelets.at(i)->getSpeedLimit());
        std::cout << "speedLimits" << std::endl;
        std::cout << speedLim.at(0) << std::endl;
        std::cout << speedLim.at(1) << std::endl;

#if 0

        std::vector <double> speedLim(firstLanelets[i-1]->getLeftBorder().size(), firstLanelets[i-1]->getSpeedLimit());
        tempLaneObject.setSpeedLimit(speedLim);
        tempLaneObject.setCenterVertices(firstLanelets[i-1]->getCenter());

        LaneList->emplace_back(tempLaneObject);

        /*
         * copy the first properties in the next field of the laneStruct, if
         * there is a road fork
         */
        for (size_t e = m+1; e <= m+firstLanelets[i-1]->getSuccessors().size()-1; e++)
        {
            lane aNewLane;
            aNewLane.copyLane((*lanes)[m-1]);
            lanes->emplace_back(aNewLane);
        }


        for (size_t k = 1; k <= firstLanelets[i-1]->getSuccessors().size(); k++)
        {

            if (((*lanes)[m+k-2].getAssLanelets().size()
                 > (*lanes)[m-1].getAssLanelets().size()) ||
                ((*lanes)[m+k-2].getAssLanelets().back()->getId() !=
                 (*lanes)[m-1].getAssLanelets()[(*lanes)[m+k-2].getAssLanelets().size()-1]->getId()))
            {
                lane newLane;
                lane* specificLane = &(*lanes)[m-1];
                newLane.setAssemblingLanelets(std::vector<vehicularLanelet*>{specificLane->getAssLanelets().front()});
                newLane.setLeftBorderVertices(specificLane->getAssLanelets().front()->getLeftBorder());
                newLane.setRightBorderVertices(specificLane->getAssLanelets().front()->getRightBorder());
                std::vector <double> lim(specificLane->getAssLanelets().front()->getLeftBorder().size(),
                                         specificLane->getAssLanelets().front()->getSpeedLimit());
                newLane.setSpeedLimit(lim);
                newLane.setCenterVertices(specificLane->getAssLanelets().front()->getCenter());
                lanes->emplace_back(newLane);

                combineLaneletAndSuccessors(lanes, firstLanelets[i-1]->getSuccessors()[k-1], lanes->size());
            }
            else
            {
                combineLaneletAndSuccessors(lanes, firstLanelets[i-1]->getSuccessors()[k-1], m+k-1);
            }
        }
#endif

    }
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
std::vector <std::shared_ptr <vehicularLanelet>> Scenario::findLaneStarts() const
{
    std::vector <std::shared_ptr <vehicularLanelet>> noPredLanelets;
    for (size_t i = 0; i < LaneletList.size(); i++) {
        if(LaneletList.at(i)->getPredecessors().size() == 0) // lanelet has no predecessor
        {
            noPredLanelets.emplace_back(LaneletList.at(i));
        }
    }
    return noPredLanelets;
}

