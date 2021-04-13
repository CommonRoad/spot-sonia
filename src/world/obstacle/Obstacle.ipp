//#pragma once
//
//#include "../../auxiliaryDefs/Config.h"
//#include "../../auxiliaryDefs/Structs.h"
//#include "Obstacle.h"
//
//template <typename _T_ptr> std::vector<_T_ptr> Obstacle::tracksAtObjPositionOrShape(const std::vector<_T_ptr> &tracks) {
//    std::vector<_T_ptr> trackCandidates;
//    if (this->getUseShape()) {
//        // get lanelets which intersect with Shape of ego Vehicle
//        polygon_type polygonShape = this->getOccupancyPolygonShape();
//        trackCandidates = findTracksByShape(tracks, polygonShape);
//    } else {
//        // get lanelets which contain the center of the ego Vehicle
//        trackCandidates = findTracksByPosition(tracks, this->getXpos(), this->getYpos());
//    }
//    return trackCandidates;
//}
//
//template <typename _T_ptr> std::vector<_T_ptr> Obstacle::getInTracks(const std::vector<_T_ptr> &tracks) {
//    std::vector<_T_ptr> tracksAtObjPosition = this->tracksAtObjPositionOrShape(tracks);
//    vertice objPos{this->getXpos(), this->getYpos()};
//    std::vector<std::optional<double>> tracksOrientation(tracksAtObjPosition.size());
//    size_t i;
//    std::vector<_T_ptr> inTracks;
//
//    /*
//     * assume that a traffic participant is only in a track, if its
//     * orientation differs less than +- pi/5 from the track orientation
//     */
//    const auto validOrientations = Config::getValidTrackOrientations();
//    double trackOrientation;
//
//    for (i = 0; i < tracksAtObjPosition.size(); i++) {
//
//        trackOrientation = calcAngleOfVerticesAtPosition(tracksAtObjPosition[i]->getCenterVertices(), objPos);
//        tracksOrientation[i] = orientationToTrack(this->getOrientation(), trackOrientation, this->getOrientationError(),
//                                                  validOrientations);
//
//        if (tracksOrientation[i] && tracksOrientation[i].value() >= 0) {
//
//            inTracks.push_back(tracksAtObjPosition[i]);
//        }
//    }
//
//    // consider tracks with opposite direction, if there is no track with appropriate orientation
//    if (inTracks.size() == 0) {
//        for (i = 0; i < tracksAtObjPosition.size(); i++) {
//            if (tracksOrientation[i] && tracksOrientation[i].value() < 0) {
//                inTracks.emplace_back(tracksAtObjPosition[i]);
//            }
//        }
//    }
//    return inTracks;
//}
