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

    //Scenario::LaneletList = std::move(tempLanlet);
    //LaneletList = tempLanelet;
    //LaneletList.clear();
    //std::vector< std::shared_ptr<lanelet> >LaneletList = Test;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
Scenario::~Scenario()
{
    std::cout << "Destructor of Scenario" << std::endl; // only for testing
}