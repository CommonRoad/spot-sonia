#pragma once

#include "../auxiliaryDefs/structs.h"

template <typename T> std::vector<T *> findTracksByShape(std::vector<T *> &tracks, polygon_type *polygonShape) {

    std::vector<T *> inTrack;

    // std::copy_if(std::begin(tracks), std::end(tracks), std::back_inserter(inTrack),
    //			 [polygonShape](auto val) { return bg::intersects(*polygonShape, val->getOuterPolygon()); });

#pragma omp parallel for schedule(guided)
    for (size_t i = 0; i < tracks.size(); i++) {

        if (bg::intersects(*polygonShape, tracks[i]->getOuterPolygon())) {
#pragma omp critical
            inTrack.push_back(tracks[i]);
        }
    }

    return inTrack;
}
template <typename T> std::vector<T *> findTracksByPosition(std::vector<T *> &tracks, double xPos, double yPos) {

    std::vector<T *> cuttedTracks;
    polygon_type polygonPos;
    bg::append(polygonPos, point_type{xPos, yPos});

    return findTracksByShape(tracks, &polygonPos);
    // solution using std functions but can not be easily parallelized
    // std::copy_if(tracks.begin(), tracks.end(), std::back_inserter(cuttedTracks),
    //			 [polygonPos](auto val) { return bg::intersects(polygonPos, val->getOuterPolygon()); });
}
