#pragma once

#include "../../auxiliaryDefs/structs.h"
#include "../../auxiliaryDefs/config.h"
#include "obstacle.h"

template <typename _T_ptr> std::vector<_T_ptr> obstacle::tracksAtObjPositionOrShape(std::vector<_T_ptr> &tracks) {
    std::vector<_T_ptr> trackCandidates;
    if (this->getUseShape()) {
        // get lanelets which intersect with shape of ego vehicle
        polygon_type polygonShape = this->getOccupancyPolygonShape();
        trackCandidates = findTracksByShape(tracks, &polygonShape);
        // std::cout << "found " << laneletCandidates.size() << " lanelets of ego vehicle by shape" << std::endl;
    } else {
        // get lanelets which contain the center of the ego vehicle
        trackCandidates = findTracksByPosition(tracks, this->getXpos(), this->getYpos());
        // std::cout << "found " << laneletCandidates.size() << " lanelets of ego vehicle by center pos" <<
        // std::endl;
    }
    return trackCandidates;
}

template <typename _T_ptr> std::vector<_T_ptr> obstacle::getInTracks(std::vector<_T_ptr> &tracks) {
    std::vector<_T_ptr> tracksAtObjPosition = this->tracksAtObjPositionOrShape(tracks);
    vertice objPos{this->getXpos(), this->getYpos()};
    std::vector<std::optional<double>> laneletsOrientation(tracksAtObjPosition.size());
    size_t i;
    std::vector<_T_ptr> inTracks;

    /*
     * assume that a traffic participant is only in a lanelet, if its
     * orientation differs less than +- pi/5 from the lanelet orientation
     */
	auto validOrientations = config::getValidTrackOrientations();
	double laneletOrientation;
    for (i = 0; i < tracksAtObjPosition.size(); i++) {
        laneletOrientation = calcAngleOfVerticesAtPosition(tracksAtObjPosition[i]->getCenterVertices(), objPos);

		laneletsOrientation[i] = orientationToTrack(this->getOrientation(), laneletOrientation, this->getOrientationError(), validOrientations);

		if (laneletsOrientation[i] && laneletsOrientation[i].value() >=0) {

            inTracks.push_back(tracksAtObjPosition[i]);
			
		}
        // if (M_PI - std::abs(std::abs(this->getOrientation() - laneletsOrientation[i]) - M_PI) < M_PI / 5) {
            // inTracks.push_back(tracksAtObjPosition[i]);
        // }
    }

    // consider lanelets with opposite direction, if there is no lane with appropriate orientation
    if (this->getInLanelets().size() == 0) {
        for (i = 0; i < tracksAtObjPosition.size(); i++) {
            // if (M_PI - std::abs(std::abs(this->getOrientation() - laneletsOrientation[i]) - M_PI) > 4 * M_PI / 5) {

		if (laneletsOrientation[i] && laneletsOrientation[i].value() <0) {
                inTracks.emplace_back(tracksAtObjPosition[i]);
            }
        }
    }
    return inTracks;
}
