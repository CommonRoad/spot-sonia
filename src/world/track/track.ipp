#pragma once

#include "../../auxiliaryDefs/structs.h"
#include "boost/geometry.hpp"

namespace bg = boost::geometry;

const size_t PARTIALLY_CONTAINED = 1;
const size_t COMPLETELY_CONTAINED = 2;

template <typename _T_ptr>
std::vector<_T_ptr> findTracksByShape(const std::vector<_T_ptr> &tracks, const polygon_type &polygonShape) {

    std::vector<_T_ptr> inTrack;

#pragma omp parallel for schedule(guided)
    for (size_t i = 0; i < tracks.size(); i++) {

        if (tracks[i]->checkIntersection(polygonShape, PARTIALLY_CONTAINED)) {
#pragma omp critical
            inTrack.push_back(tracks[i]);
        }
    }

    return inTrack;
}

template <typename _T_ptr>
std::vector<_T_ptr> findTracksByPosition(const std::vector<_T_ptr> &tracks, double xPos, double yPos) {

    std::vector<_T_ptr> cuttedTracks;
    polygon_type polygonPos;
    bg::append(polygonPos, point_type{xPos, yPos});

    return findTracksByShape(tracks, polygonPos);
}

template <typename _T_ptr> _T_ptr findTrackById(std::vector<_T_ptr> tracks, size_t id) {
    auto it = std::find_if(std::begin(tracks), std::end(tracks), [id](auto val) { return val->getId() == id; });
    if (it == std::end(tracks)) {
        return nullptr;
    }
    return *it;
}
