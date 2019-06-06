#include "lane_operations.h"
#include "../../geometry/geometricOperations.h"

#include "../lanelets/vehicularLanelet.h"
#include "../lanelets/lanelet_operations.h"

#include <stdexcept>


#pragma omp declare reduction(merge_lanes : std::vector <lane> : omp_out.insert(omp_out.end(), omp_in.begin(), omp_in.end()))

//Add for later (see todo in PythonInterface.cpp)
// namespace LaneOp {
//todo Move this into class Scenario as private member function (lanes should be created from stored lanelets in that class during construction or after update)
//todo Or is this function also used in another context (and thus should be available from outside)
void createLanesFromLanelets(std::vector <lane>* lanes, std::vector <vehicularLanelet>* vehicularLanelets)
{
	std::vector <vehicularLanelet*> firstLanelets = noPredecessorLanelets(vehicularLanelets);
	size_t size = firstLanelets.size();
	size_t m;

	for (size_t i = 1; i <= size; i++)
	{

		/* the size of laneStruct might have changed after the recursive function
	    *  combinevehicularLaneletAndSuccessors(). hence, set the new variable m to write
	    *  into the next empty row of the struct
	    */

		m = lanes->size() + 1;

		//set the vehicularLanelet properties of the ith first vehicularLanelet into the list
		lane laneObject;
		laneObject.setLeftBorderVertices(firstLanelets[i-1]->getLeftBorder());
		laneObject.setRightBorderVertices(firstLanelets[i-1]->getRightBorder());
		laneObject.setAssemblingLanelets(std::vector<vehicularLanelet*>{firstLanelets[i-1]});
		std::vector <double> speedLim(firstLanelets[i-1]->getLeftBorder().size(), firstLanelets[i-1]->getSpeedLimit());
		laneObject.setSpeedLimit(speedLim);
		laneObject.setCenterVertices(firstLanelets[i-1]->getCenter());

		lanes->emplace_back(laneObject);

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

	}
}

#if 0
void createLanesFromLanelets(std::vector <lane>* finalLanes, std::vector <vehicularLanelet>* vehicularLanelets)
{
	const std::vector <vehicularLanelet*> firstLanelets = noPredecessorLanelets(vehicularLanelets);
	const size_t size = firstLanelets.size();

	size_t i; // outer itaerator


	std::vector <lane> lanes;

	//#pragma omp parallel for schedule(dynamic,1) private(i) reduction(merge_lanes : lanes)
	for (i = 1; i <= size; i++)
	{

		/* the size of laneStruct might have changed after the recursive function
	    *  combinevehicularLaneletAndSuccessors(). hence, set the new variable m to write
	    *  into the next empty row of the struct
	    */size_t m;

		m = lanes.size() + 1;

		//set the vehicularLanelet properties of the ith first vehicularLanelet into the list
		lane laneObject;
		laneObject.setLeftBorderVertices(firstLanelets[i-1]->getLeftBorder());
		laneObject.setRightBorderVertices(firstLanelets[i-1]->getRightBorder());
		laneObject.addAssemblingLanelet(firstLanelets[i-1]);
		std::vector <double> speedLim(firstLanelets[i-1]->getLeftBorder().size(), firstLanelets[i-1]->getSpeedLimit());
		laneObject.setSpeedLimit(speedLim);
		laneObject.setCenterVertices(firstLanelets[i-1]->getCenter());

		lanes.push_back(laneObject);

		/*
		 * copy the first properties in the next field of the laneStruct, if
		 * there is a road fork
		 */
		for (size_t e = m+1; e <= m+firstLanelets[i-1]->getSuccessors().size()-1; e++)
		{
				lane aNewLane;
				aNewLane.copyLane(lanes[m-1]);
				lanes.push_back(aNewLane);
		}


		for (size_t k = 1; k <= firstLanelets[i-1]->getSuccessors().size(); k++)
		{

			if ((lanes[m+k-2].getAssLanelets().size()
					> lanes[m-1].getAssLanelets().size()) ||
					(lanes[m+k-2].getAssLanelets().back()->getId() !=
					lanes[m-1].getAssLanelets()[lanes[m+k-2].getAssLanelets().size()-1]->getId()))
			{
				lane newLane;
				lane* specificLane = &lanes[m-1];
				newLane.addAssemblingLanelet(specificLane->getAssLanelets().front());
				newLane.setLeftBorderVertices(specificLane->getAssLanelets().front()->getLeftBorder());
				newLane.setRightBorderVertices(specificLane->getAssLanelets().front()->getRightBorder());
				std::vector <double> lim(specificLane->getAssLanelets().front()->getLeftBorder().size(),
						specificLane->getAssLanelets().front()->getSpeedLimit());
				newLane.setSpeedLimit(lim);
				newLane.setCenterVertices(specificLane->getAssLanelets().front()->getCenter());
				lanes.push_back(newLane);

				combineLaneletAndSuccessors(&lanes, firstLanelets[i-1]->getSuccessors()[k-1], lanes.size());
			}
			else
			{
				combineLaneletAndSuccessors(&lanes, firstLanelets[i-1]->getSuccessors()[k-1], m+k-1);
			}
		}

	}

	*finalLanes = std::move(lanes);
}
#endif

void createLanesFromLanelets_old(std::vector <lane>* lanes, std::vector <vehicularLanelet>* vehicularLanelets)
{
	std::vector <vehicularLanelet*> firstLanelets = noPredecessorLanelets(vehicularLanelets);
	size_t size = firstLanelets.size();
	size_t m;

	for (size_t i = 1; i <= size; i++)
	{

		/* the size of laneStruct might have changed after the recursive function
	    *  combinevehicularLaneletAndSuccessors(). hence, set the new variable m to write
	    *  into the next empty row of the struct
	    */
		if (i != 1)
		{
			m = lanes->size() + 1;
		}
		else
		{
			m = i;
		}

		//set the vehicularLanelet properties of the ith first vehicularLanelet into the list
		lane laneObject;
		laneObject.setLeftBorderVertices(firstLanelets[i-1]->getLeftBorder());
		laneObject.setRightBorderVertices(firstLanelets[i-1]->getRightBorder());
		laneObject.addAssemblingLanelet(firstLanelets[i-1]);
		std::vector <double> speedLim(firstLanelets[i-1]->getLeftBorder().size(), firstLanelets[i-1]->getSpeedLimit());
		laneObject.setSpeedLimit(speedLim);
		laneObject.setCenterVertices(firstLanelets[i-1]->getCenter());

		lanes->push_back(laneObject);

		/*
		 * copy the first properties in the next field of the laneStruct, if
		 * there is a road fork
		 */
		for (size_t e = m+1; e <= m+firstLanelets[i-1]->getSuccessors().size()-1; e++)
		{
				lane aNewLane;
				aNewLane.copyLane((*lanes)[m-1]);
				lanes->push_back(aNewLane);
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
				newLane.addAssemblingLanelet(specificLane->getAssLanelets().front());
				newLane.setLeftBorderVertices(specificLane->getAssLanelets().front()->getLeftBorder());
				newLane.setRightBorderVertices(specificLane->getAssLanelets().front()->getRightBorder());
				std::vector <double> lim(specificLane->getAssLanelets().front()->getLeftBorder().size(),
						specificLane->getAssLanelets().front()->getSpeedLimit());
				newLane.setSpeedLimit(lim);
				newLane.setCenterVertices(specificLane->getAssLanelets().front()->getCenter());
				lanes->push_back(newLane);

				combineLaneletAndSuccessors_old(lanes, firstLanelets[i-1]->getSuccessors()[k-1], lanes->size());
			}
			else
			{
				combineLaneletAndSuccessors_old(lanes, firstLanelets[i-1]->getSuccessors()[k-1], m+k-1);
			}
		}

	}
	size_t numLanes = lanes->size();
	/*
	 * add left and right adjacent lane for all lanes
	 * (if all vehicularLanelets are adjacent with the same lane,
	 * the lane is adjacent to the lane)
	 */
	for (size_t i = 0; i < numLanes; i++)
	{
		// adjacent left
		if ((*lanes)[i].getAssLanelets()[0]->getAdjacentLeft().size() != 0)
		{
			bool leftFlag;
			std::vector <lane*> leftLanes;
			// find the left lane
			if((*lanes)[i].getAssLanelets().front()->getAdjacentLeft().size() != 0)
			{
				leftLanes = findLaneByLanelet(lanes, (*lanes)[i].getAssLanelets().front()->getAdjacentLeft()[0]->getId());
			}
			for (size_t j = 0; j < leftLanes.size(); j++)
			{
				// check whether all vehicularLanelets of this ith lane have only left adjacent
				// vehicularLanelets which belong to the left lane
				leftFlag = true;
				for (size_t k = 1; k < (*lanes)[i].getAssLanelets().size(); k++)
				{
					// check whether the vehicularLanelet has a left adjecent vehicularLanelet
					if ((*lanes)[i].getAssLanelets()[k]->getAdjacentLeft().size() == 0)
					{
						leftFlag = false;
						break;
					}
					else
					{
						std::vector <lane*> vectorLanes = findLaneByLanelet(lanes, (*lanes)[i].getAssLanelets()[k]->getAdjacentLeft()[0]->getId());
						for (size_t l = 0; l < vectorLanes.size(); l++)
						{
							leftFlag = false;
							if (leftLanes[j] == vectorLanes[l])
							{
								leftFlag = true;
								break;
							}
						}
					}
				}
				if (leftFlag)
				{
					(*lanes)[i].setAdjacentLeft(leftLanes[j], (*lanes)[i].getAssLanelets().front()->getAdjacentLeftDir());
					break;
				}
			}
		}

		// adjacentRight
		if ((*lanes)[i].getAssLanelets()[0]->getAdjacentRight().size() != 0)
		{
			bool rightFlag;
			std::vector <lane*> rightLanes;
			// find the right lane
			if((*lanes)[i].getAssLanelets().front()->getAdjacentRight().size())
			{
				rightLanes = findLaneByLanelet(lanes, (*lanes)[i].getAssLanelets().front()->getAdjacentRight()[0]->getId());
			}
			for (size_t j = 0; j < rightLanes.size(); j++)
			{
				// check whether all vehicularLanelets of this ith lane have only right adjacent
				// vehicularLanelets which belong to the right lane
				rightFlag = true;
				for (size_t k = 1; k < (*lanes)[i].getAssLanelets().size(); k++)
				{
					// check whether the vehicularLanelet has a right adjecent vehicularLanelet
					if ((*lanes)[i].getAssLanelets()[k]->getAdjacentRight().size() == 0)
					{
						rightFlag = false;
						break;
					}
					else
					{
						std::vector <lane*> vectorLanes = findLaneByLanelet(lanes, (*lanes)[i].getAssLanelets()[k]->getAdjacentRight()[0]->getId());
						for (size_t l = 0; l < vectorLanes.size(); l++)
						{
							rightFlag = false;
							if (rightLanes[j] == vectorLanes[l])
							{
								rightFlag = true;
								break;
							}
						}
					}
				}
				if (rightFlag)
				{
					(*lanes)[i].setAdjacentRight(rightLanes[j], (*lanes)[i].getAssLanelets().front()->getAdjacentRightDir());
					break;
				}
			}
		}

	}
}

void combineLaneletAndSuccessors(std::vector <lane>* laneList, vehicularLanelet* curLanelet, const size_t k)
{

	if (curLanelet == 0) { return; }
	// check for cyclic adjacencies
	lane* specificLane = &(*laneList)[k-1];
	for (size_t i = 0; i < specificLane->getAssLanelets().size(); i++) {

		if(specificLane->getAssLanelets()[i]->getId() == curLanelet->getId())
		{
			std::cout << "The cyclic adjacency of vehicularLanelet has been cut after one cycle!" << std::endl;
			return;
		}
	}

	std::vector <vertice> temp = specificLane->getLeftBorderVertices();
	for (size_t i = 1; i < curLanelet->getLeftBorder().size(); i++)
	{
		temp.push_back(curLanelet->getLeftBorder()[i]);
	}
	specificLane->setLeftBorderVertices(temp);

	temp = specificLane->getRightBorderVertices();
	for (size_t i = 1; i < curLanelet->getRightBorder().size(); i++)
	{
		temp.push_back(curLanelet->getRightBorder()[i]);
	}
	//temp.insert(temp.end(), curvehicularLanelet->getRightBorder().begin(), curvehicularLanelet->getRightBorder().end());
	specificLane->setRightBorderVertices(temp);
	specificLane->addAssemblingLanelet(curLanelet);

	std::vector <double> tempSpeed = specificLane->getSpeedLimit();
	double compSpeed = tempSpeed.back();
	tempSpeed.pop_back();

	if (compSpeed > curLanelet->getSpeedLimit())
	{
		tempSpeed.push_back(compSpeed);
	}
	else
	{
		tempSpeed.push_back(curLanelet->getSpeedLimit());
	}

	std::vector <double> curVector(curLanelet->getLeftBorder().size()-1, curLanelet->getSpeedLimit());
	tempSpeed.insert(tempSpeed.end(), curVector.begin(), curVector.end());
	specificLane->setSpeedLimit(tempSpeed);
	for (size_t m = 1; m < curLanelet->getCenter().size(); m++)
	{
		specificLane->addCenterVertice(curLanelet->getCenter()[m]);
	}

	// for all successor vehicularLanelets, copy this lane in the next rows of the struct
	for (int  e = k+1; e <= (int)curLanelet->getSuccessors().size()-1+(int)k; e++)
	{
		if ((int)(*laneList).size() < e)
		{
			lane aNewLane;
			aNewLane.copyLane((*laneList)[k-1]);
			(*laneList).push_back(aNewLane);

		}
		else
		{
			(*laneList)[e-1].copyLane((*laneList)[k-1]);
		}

	}

	for (int n = 1; n <= (int)curLanelet->getSuccessors().size(); n++)
	{
		lane* specLane1 = &(*laneList)[k-1];
		lane* specLane2 = &(*laneList)[n+k-2];

		if ((specLane2->getAssLanelets().size()
			> specLane1->getAssLanelets().size())
			||
			(specLane2->getAssLanelets().back()->getId() !=
			specLane1->getAssLanelets()[specLane2->getAssLanelets().size()-1]->getId())
			)

		{

			lane aLane;
			lane* specificLane = &(*laneList)[k-1];

			std::vector<vehicularLanelet*> tempAssLanelets = aLane.getAssLanelets();
			tempAssLanelets.emplace_back(specificLane->getAssLanelets().front());
			aLane.setAssemblingLanelets(tempAssLanelets);

			aLane.setLeftBorderVertices(specificLane->getAssLanelets().front()->getLeftBorder());
			aLane.setRightBorderVertices(specificLane->getAssLanelets().front()->getRightBorder());
			std::vector <double> lim(specificLane->getAssLanelets().front()->getLeftBorder().size(),
						specificLane->getAssLanelets().front()->getSpeedLimit());
			aLane.setSpeedLimit(lim);
			aLane.setCenterVertices(specificLane->getAssLanelets().front()->getCenter());
			(*laneList).push_back(aLane);
			size_t p = 1;

			while((*laneList).back().getAssLanelets().back()->getId() != curLanelet->getId())
			{
				(*laneList).back().addAssemblingLanelet((*laneList)[k-1].getAssLanelets()[p]);
				std::vector <vertice> temp = (*laneList).back().getLeftBorderVertices();
				for (size_t i = 1; i < (*laneList)[k-1].getAssLanelets()[p]->getLeftBorder().size(); i++)
				{
					temp.push_back((*laneList)[k-1].getAssLanelets()[p]->getLeftBorder()[i]);
				}
				(*laneList).back().setLeftBorderVertices(temp);
				temp = (*laneList).back().getRightBorderVertices();
				for (size_t i = 1; i < (*laneList)[k-1].getAssLanelets()[p]->getRightBorder().size(); i++)
				{
					temp.push_back((*laneList)[k-1].getAssLanelets()[p]->getRightBorder()[i]);
				}
				(*laneList).back().setRightBorderVertices(temp);
				std::vector <double> tempSp = (*laneList).back().getSpeedLimit();
				double speed = tempSp.back();
				tempSp.pop_back();
				if (speed > (*laneList)[k-1].getAssLanelets()[p]->getSpeedLimit())
				{
					tempSp.push_back(speed);
				}
				else
				{
					tempSp.push_back((*laneList)[k-1].getAssLanelets()[p]->getSpeedLimit());
				}
				std::vector <double> currVector((*laneList)[k-1].getAssLanelets()[p]->getLeftBorder().size()-1, (*laneList)[k-1].getAssLanelets()[p]->getSpeedLimit());
				tempSp.insert(tempSp.end(), currVector.begin(), currVector.end());
				(*laneList).back().setSpeedLimit(tempSp);
				for (size_t m = 1; m < (*laneList)[k-1].getAssLanelets()[p]->getCenter().size(); m++)
				{
					(*laneList).back().addCenterVertice((*laneList)[k-1].getAssLanelets()[p]->getCenter()[m]);
				}
				p++;
			}
			combineLaneletAndSuccessors(laneList, curLanelet->getSuccessors()[n-1], (*laneList).size());
		}
		else
		{
			combineLaneletAndSuccessors(laneList, curLanelet->getSuccessors()[n-1], k+n-1);
		}
	}


}


void combineLaneletAndSuccessors_old(std::vector <lane>* laneList, vehicularLanelet* curLanelet, const size_t k)
{

	if (curLanelet == 0) { return; }

	size_t i, m;
	int  e, n;

	// check for cyclic adjacencies
	lane* specificLane = &(*laneList)[k-1];
	for (i = 0; i < specificLane->getAssLanelets().size(); i++) {

		if(specificLane->getAssLanelets()[i]->getId() == curLanelet->getId())
		{
			std::cout << "The cyclic adjacency of vehicularLanelet has been cut after one cycle!" << std::endl;
			return;
		}
	}

	std::vector <vertice> temp = specificLane->getLeftBorderVertices();
	for (i = 1; i < curLanelet->getLeftBorder().size(); i++)
	{
		temp.push_back(curLanelet->getLeftBorder()[i]);
	}
	specificLane->setLeftBorderVertices(temp);

	temp = specificLane->getRightBorderVertices();
	for (i = 1; i < curLanelet->getRightBorder().size(); i++)
	{
		temp.push_back(curLanelet->getRightBorder()[i]);
	}

	specificLane->setRightBorderVertices(temp);
	specificLane->addAssemblingLanelet(curLanelet);

	std::vector <double> tempSpeed = specificLane->getSpeedLimit();
	double compSpeed = tempSpeed.back();
	tempSpeed.pop_back();

	if (compSpeed > curLanelet->getSpeedLimit())
	{
		tempSpeed.push_back(compSpeed);
	}
	else
	{
		tempSpeed.push_back(curLanelet->getSpeedLimit());
	}

	std::vector <double> curVector(curLanelet->getLeftBorder().size()-1, curLanelet->getSpeedLimit());
	tempSpeed.insert(tempSpeed.end(), curVector.begin(), curVector.end());
	specificLane->setSpeedLimit(tempSpeed);
	for (m = 1; m < curLanelet->getCenter().size(); m++)
	{
		specificLane->addCenterVertice(curLanelet->getCenter()[m]);
	}

	// for all successor vehicularLanelets, copy this lane in the next rows of the struct
	for (e = k+1; e <= (int)curLanelet->getSuccessors().size()-1+(int)k; e++)
	{
		if ((int)(*laneList).size() < e)
		{
			lane aNewLane;
			aNewLane.copyLane((*laneList)[k-1]);
			(*laneList).emplace_back(aNewLane);

		}
		else
		{
			(*laneList)[e-1].copyLane((*laneList)[k-1]);
		}

	}

	for (n = 1; n <= (int)curLanelet->getSuccessors().size(); n++)
	{
		lane* specLane1 = &(*laneList)[k-1];
		lane* specLane2 = &(*laneList)[n+k-2];

		if ((specLane2->getAssLanelets().size()
			> specLane1->getAssLanelets().size())
			||
			(specLane2->getAssLanelets().back()->getId() !=
			specLane1->getAssLanelets()[specLane2->getAssLanelets().size()-1]->getId())
			)

		{

			lane aLane;
			lane* specificLane = &(*laneList)[k-1];
			aLane.addAssemblingLanelet(specificLane->getAssLanelets().front());
			aLane.setLeftBorderVertices(specificLane->getAssLanelets().front()->getLeftBorder());
			aLane.setRightBorderVertices(specificLane->getAssLanelets().front()->getRightBorder());
			std::vector <double> lim(specificLane->getAssLanelets().front()->getLeftBorder().size(),
						specificLane->getAssLanelets().front()->getSpeedLimit());
			aLane.setSpeedLimit(lim);
			aLane.setCenterVertices(specificLane->getAssLanelets().front()->getCenter());
			(*laneList).push_back(aLane);
			size_t p = 1;

			while((*laneList).back().getAssLanelets().back()->getId() != curLanelet->getId())
			{
				(*laneList).back().addAssemblingLanelet((*laneList)[k-1].getAssLanelets()[p]);
				std::vector <vertice> temp = (*laneList).back().getLeftBorderVertices();
				for (i = 1; i < (*laneList)[k-1].getAssLanelets()[p]->getLeftBorder().size(); i++)
				{
					temp.push_back((*laneList)[k-1].getAssLanelets()[p]->getLeftBorder()[i]);
				}
				(*laneList).back().setLeftBorderVertices(temp);
				temp = (*laneList).back().getRightBorderVertices();
				for (i = 1; i < (*laneList)[k-1].getAssLanelets()[p]->getRightBorder().size(); i++)
				{
					temp.push_back((*laneList)[k-1].getAssLanelets()[p]->getRightBorder()[i]);
				}
				(*laneList).back().setRightBorderVertices(temp);
				std::vector <double> tempSp = (*laneList).back().getSpeedLimit();
				double speed = tempSp.back();
				tempSp.pop_back();
				if (speed > (*laneList)[k-1].getAssLanelets()[p]->getSpeedLimit())
				{
					tempSp.push_back(speed);
				}
				else
				{
					tempSp.push_back((*laneList)[k-1].getAssLanelets()[p]->getSpeedLimit());
				}
				std::vector <double> currVector((*laneList)[k-1].getAssLanelets()[p]->getLeftBorder().size()-1, (*laneList)[k-1].getAssLanelets()[p]->getSpeedLimit());
				tempSp.insert(tempSp.end(), currVector.begin(), currVector.end());
				(*laneList).back().setSpeedLimit(tempSp);
				for (m = 1; m < (*laneList)[k-1].getAssLanelets()[p]->getCenter().size(); m++)
				{
					(*laneList).back().addCenterVertice((*laneList)[k-1].getAssLanelets()[p]->getCenter()[m]);
				}
				p++;
			}
			combineLaneletAndSuccessors_old(laneList, curLanelet->getSuccessors()[n-1], (*laneList).size());
		}
		else
		{
			combineLaneletAndSuccessors_old(laneList, curLanelet->getSuccessors()[n-1], k+n-1);
		}
	}


}


std::vector <lane*> findLaneByLanelet(std::vector <lane>* laneList, size_t vehicularLaneletId)
{
	std::vector <lane*> newLanes;
	for (size_t i = 0; i < (*laneList).size(); i++)
	{
		for (size_t j = 0; j < (*laneList)[i].getAssLanelets().size(); j++)
		{
			if((*laneList)[i].getAssLanelets()[j]->getId() == vehicularLaneletId)
			{
				newLanes.emplace_back(&(*laneList)[i]);
			}
		}
	}
	return newLanes;
}


void insertLaneFromLanelet(vehicularLanelet* laneletPtr, std::vector <lane>* laneList, std::vector <lane*>* reachableLanes)
{

	size_t vehicularLaneletId = laneletPtr->getId();

	// find all lanes which are constructed based on the current lanelet
	std::vector <lane*> newLanes;
	for (size_t i = 0; i < (*laneList).size(); i++)
	{
		for (size_t j = 0; j < (*laneList)[i].getAssLanelets().size(); j++)
		{
			if((*laneList)[i].getAssLanelets()[j]->getId() == vehicularLaneletId)
			{
				newLanes.emplace_back(&(*laneList)[i]);
			}
		}
	}

	// determine if any lane of newLanes is already in the set of reachable lanes
	for(size_t i = 0; i < newLanes.size(); i++)
	{
		for(size_t j = 0; j < reachableLanes->size(); j++)
		{
			if(newLanes[i] == (*reachableLanes)[j])
			{
				return;
			}
		}
	}


	// add lane if no lane of the lanelet is already in the set of reachable lanelets
	if(newLanes.size() > 0)
	{
		reachableLanes->emplace_back(newLanes[0]);
	}
}

std::vector <lane*> findLaneByPosition(std::vector <lane>* lanes, double xPos, double yPos)
{

	std::vector <lane*> cutedLanes;
	#pragma omp parallel for schedule(guided)
	for (size_t i = 0; i < (*lanes).size(); i++)
	{
		polygon_type polygonPos;

		boost::geometry::append(polygonPos, point_type {xPos, yPos});

		if(boost::geometry::intersects(polygonPos, (*lanes)[i].getOuterPolygon()))
		{
			#pragma omp critical
			cutedLanes.push_back(&((*lanes)[i]));
		}
	}
	return cutedLanes;
}

std::vector <lane*> findLaneByShape(std::vector <lane>* lanes, polygon_type* shape_poly)
{
	std::vector <lane*> cutedLanes;
	#pragma omp parallel for schedule(guided)
	for (size_t i = 0; i < (*lanes).size(); i++)
	{

		if(boost::geometry::intersects(*shape_poly, (*lanes)[i].getOuterPolygon()))
		{
			#pragma omp critical
			cutedLanes.push_back(&((*lanes)[i]));
		}
	}
	return cutedLanes;
}

lane* flipLane(lane* tempPointer)
{
	lane* temp = new lane;
	std::vector<vehicularLanelet*> assLanelets = tempPointer->getAssLanelets();
	std::reverse(assLanelets.begin(), assLanelets.end());
	temp->setAssemblingLanelets(assLanelets);
	std::vector <vertice> rightBorderVertices = tempPointer->getLeftBorderVertices();
	std::vector <vertice> leftBorderVertices = tempPointer->getRightBorderVertices();
	std::reverse(rightBorderVertices.begin(), rightBorderVertices.end());
	std::reverse(leftBorderVertices.begin(), leftBorderVertices.end());
	temp->setLeftBorderVertices(leftBorderVertices);
	temp->setRightBorderVertices(rightBorderVertices);
	temp->calculateShortestPath();
	std::vector <double> speedLimit = tempPointer->getSpeedLimit();
	std::reverse(speedLimit.begin(), speedLimit.end());
	temp->setSpeedLimit(speedLimit);

	return temp;
}

std::vector <lane*> findReachableLanes(std::vector <lane>* lanes, bool constraint5, std::vector <vehicularLanelet*> vehicularLanelets, size_t inLaneSize, std::string side)
{
	std::vector <lane*> reachableByLanelets;
	std::vector <lane*> leftLane, rightLane;

	// find all vehicularLanelets which are left or right adjacent to the vehicularLanelet(s)
	for (size_t i = 0; i < vehicularLanelets.size(); i++)
	{
		// search left
		if (((inLaneSize == 1 && side == "") || side == "left") && vehicularLanelets[i]->getAdjacentLeft().size() != 0 &&
				(vehicularLanelets[i]->getAdjacentLeftDir() == "same" ||
				(vehicularLanelets[i]->getAdjacentLeftDir() == "opposite" && !constraint5)))
		{
			if (vehicularLanelets[i]->getId() == vehicularLanelets[i]->getAdjacentLeft()[0]->getId())
			{
				std::cout << "left adjacent vehicularLanelet is also searchLanelet" << std::endl;
				// warning
			}
			std::vector <lane*> adjacentLeftLane = findLaneByLanelet(lanes, vehicularLanelets[i]->getAdjacentLeft()[0]->getId());
			if (adjacentLeftLane.size() >= 2 && i == vehicularLanelets.size() - 1)
			{
				// try to detect and remove merged lanes
				lane* temp = adjacentLeftLane[0];
				adjacentLeftLane.clear();
				adjacentLeftLane.push_back(temp);
			}
			// recursively continue the search
			std::vector <lane*> furtherAdjacentLeftLanes;
			if (vehicularLanelets[i]->getAdjacentLeft().size() != 0 && vehicularLanelets[i]->getAdjacentLeftDir() == "same")
			{
				furtherAdjacentLeftLanes = findReachableLanes(lanes, constraint5, adjacentLeftLane[0]->getAssLanelets(), 1, "left");
			}
			// add only new adjacent lanes
			for (size_t x = 0; x < adjacentLeftLane.size(); x++)
			{

				bool inserted = false;
				if (leftLane.empty())
				{
					leftLane.push_back(adjacentLeftLane[x]);
				}
				else
				{
					for (size_t y = 0; y < leftLane.size(); y++)
					{
						if (leftLane[y]->getId() == adjacentLeftLane[x]->getId())
						{
							inserted = true;
						}
					}
					if (!inserted)
					{
						leftLane.push_back(adjacentLeftLane[x]);
					}
				}
			}
			for (size_t x = 0; x < furtherAdjacentLeftLanes.size(); x++)
			{
				bool inserted = false;
				for (size_t y = 0; y < leftLane.size(); y++)
				{
					if (leftLane[y]->getId() == furtherAdjacentLeftLanes[x]->getId())
					{
						inserted = true;
					}
					}
				if (!inserted)
				{
					leftLane.push_back(furtherAdjacentLeftLanes[x]);
				}
			}
		}
		// search right
		if (((inLaneSize == 1 && side == "") || side == "right") && vehicularLanelets[i]->getAdjacentRight().size() != 0 &&
				(vehicularLanelets[i]->getAdjacentRightDir() == "same" ||
				(vehicularLanelets[i]->getAdjacentRightDir() == "opposite" && !constraint5)))
		{
			if (vehicularLanelets[i]->getId() == vehicularLanelets[i]->getAdjacentRight()[0]->getId())
			{
					std::cout << "right adjacent vehicularLanelet is also searchLanet" << std::endl;
			}
			std::vector <lane*> adjacentRightLane = findLaneByLanelet(lanes, vehicularLanelets[i]->getAdjacentRight()[0]->getId());
			if (adjacentRightLane.size() >= 2 && i == vehicularLanelets.size() - 1)
			{
				// try to detect and remove merged lanes
				lane* temp = adjacentRightLane[0];
				adjacentRightLane.clear();
				adjacentRightLane.push_back(temp);
			}
			// recursively continue the search
			std::vector <lane*> furtherAdjacentRightLanes;
			if (vehicularLanelets[i]->getAdjacentRight().size() != 0 && vehicularLanelets[i]->getAdjacentRightDir() == "same")
			{
				furtherAdjacentRightLanes = findReachableLanes(lanes, constraint5, adjacentRightLane[0]->getAssLanelets(), 1, "right");
			}
			// add only new adjacent lanes
			for (size_t x = 0; x < adjacentRightLane.size(); x++)
			{
				bool inserted = false;
				if (rightLane.empty())
				{
					rightLane.push_back(adjacentRightLane[x]);
				}
				else
				{
					for (size_t y = 0; y < rightLane.size(); y++)
					{
						if (rightLane[y]->getId() == adjacentRightLane[x]->getId())
						{
							inserted = true;
						}
					}
					if (!inserted)
					{
						rightLane.push_back(adjacentRightLane[x]);
					}
				}
			}
			for (size_t x = 0; x < furtherAdjacentRightLanes.size(); x++)
			{
				bool inserted = false;
				for (size_t y = 0; y < rightLane.size(); y++)
				{
					if (rightLane[y]->getId() == furtherAdjacentRightLanes[x]->getId())
					{
						inserted = true;
					}
					}
				if (!inserted)
				{
					rightLane.push_back(furtherAdjacentRightLanes[x]);
				}
			}
		}
	}
	reachableByLanelets = leftLane;
	for (size_t x = 0; x < rightLane.size(); x++)
	{
		bool inserted = false;
		for (size_t y = 0; y < reachableByLanelets.size(); y++)
		{
			if (reachableByLanelets[y]->getId() == rightLane[x]->getId())
			{
				inserted = true;
			}
			}
		if (!inserted)
		{
			reachableByLanelets.push_back(rightLane[x]);
		}
	}
	return reachableByLanelets;
}

std::vector <lane*> findReachableLanes_new(std::vector <lane>* lanes, bool constraint5, std::vector <vehicularLanelet*> vehicularLanelets,
		std::vector <size_t>* reachableLanelets_ids, int flag, std::string side)
{

	std::vector <lane*> reachableByLanelets;
	std::vector <lane*> leftLane, rightLane;
	// find all vehicularLanelets which are left or right adjacent to the vehicularLanelet(s)
	for (size_t i = 0; i < vehicularLanelets.size(); i++)
	{
		(*reachableLanelets_ids).push_back(vehicularLanelets[i]->getId());
		// search left
		if ((side == "" || side == "left") && vehicularLanelets[i]->getAdjacentLeft().size() != 0 &&
				(vehicularLanelets[i]->getAdjacentLeftDir() == "same" ||
				(vehicularLanelets[i]->getAdjacentLeftDir() == "opposite" && !constraint5)))
		{
			if (vehicularLanelets[i]->getId() == vehicularLanelets[i]->getAdjacentLeft()[0]->getId())
			{
				std::cout << "left adjacent vehicularLanelet is also searchLanelet" << std::endl;
				// warning
			}
			if(!constraint5 && vehicularLanelets[i]->getAdjacentLeftDir() == "opposite")
			{
				flag *= -1;
			}
			vehicularLanelet* laneletPointer = vehicularLanelets[i]->getAdjacentLeft()[0];

			std::vector <lane*> adjacentLeftLane = findLaneByLanelet(lanes, laneletPointer->getId());
			if (adjacentLeftLane.size() >= 2 && i == vehicularLanelets.size() - 1)
			{
				// try to detect and remove merged lanes
				lane* temp = adjacentLeftLane[0];
				adjacentLeftLane.clear();
				adjacentLeftLane.push_back(temp);
			}
			else if(adjacentLeftLane.size() >= 2 && laneletPointer->getSuccessors().size() == 1)
			{
				vehicularLanelet* temp = laneletPointer->getSuccessors()[0];
				while(temp->getSuccessors().size() == 1)
				{
					temp = temp->getSuccessors()[0];
				}
				if(temp->getSuccessors().size() < 2)
				{
					// try to detect and remove merged lanes
					lane* tempLane = adjacentLeftLane[0];
					adjacentLeftLane.clear();
					adjacentLeftLane.push_back(tempLane);
				}
			}
			// recursively continue the search
			std::vector <lane*> furtherAdjacentLeftLanes;
			if (vehicularLanelets[i]->getAdjacentLeftDir() == "same")
			{
				size_t r;
				std::vector<vehicularLanelet*> newSearchLanelets;
				for(r = 0; r < adjacentLeftLane[0]->getAssLanelets().size(); r++)
				{
					if (adjacentLeftLane[0]->getAssLanelets()[r]->getId() == laneletPointer->getId())
					{
						for(size_t t = r; t < adjacentLeftLane[0]->getAssLanelets().size(); t++)
						{
							if(std::find((*reachableLanelets_ids).begin(), (*reachableLanelets_ids).end(),
									adjacentLeftLane[0]->getAssLanelets()[t]->getId()) == (*reachableLanelets_ids).end())
							{
								newSearchLanelets.push_back(adjacentLeftLane[0]->getAssLanelets()[t]);
							}
						}
						break;
					}
				}
				if(newSearchLanelets.size() > 0)
				{
					furtherAdjacentLeftLanes = findReachableLanes_new(lanes, constraint5, newSearchLanelets, reachableLanelets_ids, flag, "left");
				}
			}
			for (size_t x = 0; x < adjacentLeftLane.size(); x++)
			{
					leftLane.push_back(adjacentLeftLane[x]);
			}
			for (size_t x = 0; x < furtherAdjacentLeftLanes.size(); x++)
			{
					leftLane.push_back(furtherAdjacentLeftLanes[x]);
			}
		}
		// search right
		if ((side == "" || side == "right") && vehicularLanelets[i]->getAdjacentRight().size() != 0 &&
				(vehicularLanelets[i]->getAdjacentRightDir() == "same" ||
				(vehicularLanelets[i]->getAdjacentRightDir() == "opposite" && !constraint5)))
		{
			if (vehicularLanelets[i]->getId() == vehicularLanelets[i]->getAdjacentRight()[0]->getId())
			{
					std::cout << "right adjacent vehicularLanelet is also searchLanet" << std::endl;
			}
			if(!constraint5 && vehicularLanelets[i]->getAdjacentRightDir() == "opposite")
			{
				flag *= -1;
			}
			vehicularLanelet* laneletPointer = vehicularLanelets[i]->getAdjacentRight()[0];
			std::vector <lane*> adjacentRightLane = findLaneByLanelet(lanes, laneletPointer->getId());
			if (adjacentRightLane.size() >= 2 && i == vehicularLanelets.size() - 1)
			{
				// try to detect and remove merged lanes
				lane* temp = adjacentRightLane[0];
				adjacentRightLane.clear();
				adjacentRightLane.push_back(temp);
			}
			else if(adjacentRightLane.size() >= 2 && laneletPointer->getSuccessors().size() == 1)
			{
				vehicularLanelet* temp =  laneletPointer->getSuccessors()[0];
				while(temp->getSuccessors().size() == 1)
				{
					temp = temp->getSuccessors()[0];
				}
				if(temp->getSuccessors().size() < 2)
				{
					// try to detect and remove merged lanes
					lane* tempLane = adjacentRightLane[0];
					adjacentRightLane.clear();
					adjacentRightLane.push_back(tempLane);
				}
			}
			// recursively continue the search
			std::vector <lane*> furtherAdjacentRightLanes;
			if (vehicularLanelets[i]->getAdjacentRightDir() == "same")
			{
				size_t r;
				std::vector<vehicularLanelet*> newSearchLanelets;
				for(r = 0; r < adjacentRightLane[0]->getAssLanelets().size(); r++)
				{
					if (adjacentRightLane[0]->getAssLanelets()[r]->getId() == laneletPointer->getId())
					{
						for(size_t t = r; t < adjacentRightLane[0]->getAssLanelets().size(); t++)
						{
							if(std::find((*reachableLanelets_ids).begin(), (*reachableLanelets_ids).end(),
									adjacentRightLane[0]->getAssLanelets()[t]->getId()) == (*reachableLanelets_ids).end())
							{
								newSearchLanelets.push_back(adjacentRightLane[0]->getAssLanelets()[t]);
							}
						}
						break;
					}
				}
				if(newSearchLanelets.size() > 0)
				{
					furtherAdjacentRightLanes = findReachableLanes_new(lanes, constraint5, newSearchLanelets, reachableLanelets_ids, flag, "right");
				}
			}
			for (size_t x = 0; x < adjacentRightLane.size(); x++)
			{
				rightLane.push_back(adjacentRightLane[x]);
			}
			for (size_t x = 0; x < furtherAdjacentRightLanes.size(); x++)
			{
				rightLane.push_back(furtherAdjacentRightLanes[x]);
			}
		}
	}
	reachableByLanelets = leftLane;
	for (size_t x = 0; x < rightLane.size(); x++)
	{
		reachableByLanelets.push_back(rightLane[x]);
	}
	return reachableByLanelets;
}


shortestPath findShortestPath(border leftBorder, border rightBorder)
{
	// start at the first vertice of the lane borders
	size_t iFirst = 0;

	shortestPath result;
	border innerBound, outerBound;

	// find inner lane bound
	if (leftBorder.curvature[iFirst] > 0) // (Definition 8)
	{
		// left bound is the inner lane bound
		innerBound = leftBorder;
		innerBound.side = 1; // flag for left
		outerBound = rightBorder;
		outerBound.side = 0; // flag for right
	}
	else
	{
		// right bound is the inner lane bound
		innerBound = rightBorder;
		innerBound.side = 0; // flag for right
		outerBound = leftBorder;
		outerBound.side = 1; // flag for left
	}

	// shortest path starts at the first vertice of the inner bound
	result.xi.push_back(0);
	result.indexBorder.push_back(iFirst);
	result.side.push_back(innerBound.side);
	result.curvature.push_back(innerBound.curvature[iFirst]);
	// 2) recursively follow all inner bounds
	result = followBound(iFirst, result, innerBound, outerBound);

	return result;
}

shortestPath followBound(size_t iStart, shortestPath shortestPath, border innerBound, border outerBound)
{
	size_t i = iStart;
	size_t j;
	while (i < innerBound.distances.size()-1)
	{
		/*
		 * check if at the next vertice the inner bound should change,
		 * i.e. curvature < 0 --> right OR curvature > 0 --> left
		 */

		if ((((innerBound.side && innerBound.curvature[i+1] < 0) || (innerBound.side == 0 && innerBound.curvature[i+1] > 0)) && (std::abs(innerBound.curvature[i+1]) > std::abs(outerBound.curvature[i+1]))) ||
				(((outerBound.side && outerBound.curvature[i+1] > 0) || (outerBound.side == 0 && outerBound.curvature[i+1] < 0)) && (std::abs(outerBound.curvature[i+1]) > std::abs(innerBound.curvature[i+1]))))
				{
					vertice piminus1 = innerBound.vertices[getNextIndex(innerBound.vertices, i, "backward", innerBound.distances)];
					vertice piplus1 = innerBound.vertices[getNextIndex(innerBound.vertices, i, "forward", innerBound.distances)];

					//  construct tangent at vertice i of inner bound (h')
					vertice hPrime;
					hPrime.x = piplus1.x - piminus1.x;
					hPrime.y = piplus1.y - piminus1.y;

					// construct normal vector to tangent at vertice i of inner bound (g)
					vertice g;
					g.x = -hPrime.y;
					g.y = hPrime.x;

					//std::cout << "i: " << i << std::endl;
					//std::cout << innerBound.vertices[i].x << std::endl;
					// construct hCross = gamma + alpha*g
					vertice gamma = innerBound.vertices[i];
					vertice hCrossStart = gamma;
					vertice hCrossEnd;
					hCrossEnd.x = gamma.x + 1*g.x;
					hCrossEnd.y = gamma.y + 1*g.y;

					/*
					 * find point mu_j on outer bound, such that mu_j is the first
					 * vertice in front of hCross in driving direction
					 * (mu_j is an approximation of mu on the lane grid)
					 */
					vertice mu_j;
					for (size_t k = iStart; k < outerBound.vertices.size(); k++)
					{
						j = k;
						mu_j = outerBound.vertices[j];
						// due to the specific orientation of hCross, mu_j is always on
						// the right of hCross to be in front in driving direction
						if (!(isLeft(hCrossStart, hCrossEnd, mu_j)))
						{
							break;
						}
					}
				/*
				 * calculate the distance from mu to mu_j along outer bound
				 * (by intersecting hCross and hPrimeOuterBound)
				 * (vector equation: mu_j + beta*hPrimeOuterBound)
				 */
				//std::cout << "j: " << j << std::endl;
				vertice hPrimeOuterBound;
				if (j > 0)
				{
					vertice mu_jminus1 = outerBound.vertices[getNextIndex(outerBound.vertices, j, "backward", outerBound.distances)];
					double norm = std::pow((std::pow((mu_jminus1.x - mu_j.x), 2) + std::pow((mu_jminus1.y - mu_j.y), 2)), 0.5);
					hPrimeOuterBound.x = (mu_jminus1.x - mu_j.x) / norm;
					hPrimeOuterBound.y = (mu_jminus1.y - mu_j.y) / norm;
				}
				else
				{
					vertice mu_jplus1 = outerBound.vertices[getNextIndex(outerBound.vertices, j, "forward", outerBound.distances)];
					double norm = std::pow((std::pow((mu_jplus1.x - mu_j.x), 2) + std::pow((mu_jplus1.y - mu_j.y), 2)), 0.5);
					hPrimeOuterBound.x = (mu_jplus1.x - mu_j.x) / norm;
					hPrimeOuterBound.y = (mu_jplus1.y - mu_j.y) / norm;
				}
				double beta  = calcVectorIntersectionPoint(gamma, g, mu_j, hPrimeOuterBound);

				// update shortestPath:
				size_t iStartNew;
				if (j > i) // the new inner bound (j) is ahead of the old one (i)
				{
					//std::cout << "beta: " << beta << std::endl;
					// add distance beta to path variable xi
					shortestPath.xi.push_back(shortestPath.xi.back() + beta);
					// the current index is j
					iStartNew = j;
				}
				else // % j <= i
				{
					// the new inner bound (j) is behind of the old one (i), so it
					// must follow up, as we have already checked for inflection
					// points until i+1 --> follow up on the outer bound to i+1:
					// add distance beta (i.e. distance mu to mu_j) and the distances
					// from mu_j until (i+1) to path variable xi
					double sum = 0;
					for (size_t z = j + 1; z <= i + 1; z++)
					{
						sum += outerBound.distances[z];
					}
					//std::cout << "beta: " << beta << std::endl;
					//std::cout << "sum: " << sum << std::endl;
					shortestPath.xi.push_back(shortestPath.xi.back() + beta + sum);
					// the current index is i+1
					iStartNew = i+1;
				}
				// the current index of the border is the new starting index
				shortestPath.indexBorder.push_back(iStartNew);
				// after the inflection point, the outer bound is the new inner bound
				shortestPath.side.push_back(outerBound.side);
				// set the curvature
				shortestPath.curvature.push_back(outerBound.curvature[iStartNew]);

				// DEBUG: check if outer bound should really become the new inner bound
				if (shortestPath.side.back()) // -> left
				{
					size_t temp;
					if (outerBound.curvature[i+1] > 0)
					{
						temp = 1;
					}
					else
					{
						temp = -1;
					}
					if (temp < 0 && (std::abs(outerBound.curvature[i+1]) > std::abs(innerBound.curvature[i+1])))
					{
						// warning
					}
				}
				else // ~shortestPath.side(end) -> right
				{
					size_t temp;
					if (outerBound.curvature[i+1] > 0)
					{
						temp = 1;
					}
					else
					{
						temp = -1;
					}
					if (temp > 0 && (std::abs(outerBound.curvature[i+1]) > std::abs(innerBound.curvature[i+1])))
					{
						// warning
					}
				}
				/*
				 * 5) follow the new inner bound from vertice iStartNew with
				 * switched inner and outer lane bound(recursively call followBound() until the end of the inner bound is reached)
				 */
				shortestPath = followBound(iStartNew, shortestPath, outerBound, innerBound);
				// do not continue on the former inner bound, as an inflection point
				// has been reached and the new inner bound has been followed
				break;
			}
		else // between the vertices i and (i+1) is no inflection point
		{
			//take one step along the current inner bound but omit vertices
			// which are identical (which can be the case for inner bounds)
			j = getNextIndex(innerBound.vertices, i, "forward", innerBound.distances);

			double sum = 0;
			for (size_t a = i+1; a <= j; a++)
			{
				sum += innerBound.distances[a];
			}
			//adding the distance between the ith and jth vertice to path variable xi
			shortestPath.xi.push_back(shortestPath.xi.back() + sum);
			// the current index is j
			shortestPath.indexBorder.push_back(j);
			// the side is the inner bound
			shortestPath.side.push_back(innerBound.side);
			// set the curvature
			shortestPath.curvature.push_back(innerBound.curvature[j]);

			// DEBUG: check if inner bound is really inner bound
			if (shortestPath.side.back()) // -> left
			{
				if (innerBound.curvature[i+1] < 0 && std::abs(innerBound.curvature[i+1]) > std::abs(outerBound.curvature[i+1]))
				{
					// warning
				}
			}
			else // ~shortestPath.side(end) -> right
			{
				if (innerBound.curvature[i+1] > 0 && std::abs(innerBound.curvature[i+1]) > std::abs(outerBound.curvature[i+1]))
				{

				}
			}

		// continue following the bound at j
		i = j;
		}
	}
	return shortestPath;
}

void determineRelevantLanes(std::vector <lane>* lanes, polygon_type* egoM1, std::vector<lane>* relevantLanes)
{
	std::vector <lane> temp;

	//#pragma omp parallel for schedule(guided) reduction(merge_lanes : temp)
	for(size_t i = 0; i < lanes->size(); i++)
	{
		if(boost::geometry::intersects((*lanes)[i].getOuterPolygon(), *egoM1))
		{
			temp.emplace_back((*lanes)[i]);
		}
	}

	*relevantLanes = std::move(temp);
}

bool mergingLanes(const lane* firstLane, const lane* secondLane)
{
	if(firstLane->getAssLanelets()[0]->getId() != secondLane->getAssLanelets()[0]->getId() &&
			firstLane->getAssLanelets().back()->getId() == secondLane->getAssLanelets().back()->getId())
	{
		return true;
	}
	return false;
}

bool roadFork(const lane* firstLane, const lane* secondLane)
{
	if(firstLane->getAssLanelets()[0]->getId() == secondLane->getAssLanelets()[0]->getId() &&
			firstLane->getAssLanelets().back()->getId() != secondLane->getAssLanelets().back()->getId())
	{
		return true;
	}
	return false;
}
