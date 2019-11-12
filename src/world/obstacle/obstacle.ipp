#pragma once

template <typename _T_ptr> std::vector<_T_ptr> obstacle::tracksAtObjPosition(std::vector<_T_ptr> &tracks) {
    return findTracksByPosition(tracks, this->getXpos(), this->getYpos());
}

template <typename _T_ptr>
std::vector<_T_ptr> obstacle::getInTracksFromTracksAtObjPosition(std::vector<_T_ptr> &tracksAtObjPosition) {
    // std::vector<T *> tracksAtObjPosition = this->tracksAtObjPosition(tracks);
    vertice objPos{this->getXpos(), this->getYpos()};
    std::vector<double> laneletsOrientation(tracksAtObjPosition.size());
    size_t i;
    std::vector<_T_ptr> inTracks;

    /*
     * assume that a traffic participant is only in a lanelet, if its
     * orientation differs less than +- pi/5 from the lanelet orientation
     */
    for (i = 0; i < tracksAtObjPosition.size(); i++) {
        laneletsOrientation[i] = calcAngleOfVerticesAtPosition(tracksAtObjPosition[i]->getCenterVertices(), objPos);

        if (M_PI - std::abs(std::abs(this->getOrientation() - laneletsOrientation[i]) - M_PI) < M_PI / 5) {
            inTracks.push_back(tracksAtObjPosition[i]);
        }
    }

    // consider lanelets with opposite direction, if there is no lane with appropriate orientation
    if (this->getInLanelets().size() == 0) {
        for (i = 0; i < tracksAtObjPosition.size(); i++) {
            if (M_PI - std::abs(std::abs(this->getOrientation() - laneletsOrientation[i]) - M_PI) > 4 * M_PI / 5) {
                inTracks.emplace_back(tracksAtObjPosition[i]);
            }
        }
    }
    return inTracks;
}
