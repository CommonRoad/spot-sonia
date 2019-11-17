#pragma once

template <typename _T_ptr> std::vector<_T_ptr> egoVehicle::tracksAtObjPositionOrShape(std::vector<_T_ptr> &tracks) {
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
