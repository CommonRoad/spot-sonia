#include "laneLaneletsInterface.h"

std::vector<laneLaneletsInterface *> findInTrackByShape(std::vector<laneLaneletsInterface *> &tracks,
														polygon_type *polygonShape) {
	std::vector<laneLaneletsInterface *> inTrack;

	std::copy_if(std::begin(tracks), std::end(tracks), std::back_inserter(inTrack),
				 [polygonShape](auto val) { return bg::intersects(*polygonShape, val->getOuterPolygon()); });

	return inTrack;
}

std::vector<laneLaneletsInterface *> findTrackByPosition(std::vector<laneLaneletsInterface *> &tracks, double xPos,
														 double yPos) {

	std::vector<laneLaneletsInterface *> cuttedTracks;
	polygon_type polygonPos;
	boost::geometry::append(polygonPos, point_type{xPos, yPos});

	std::copy_if(tracks.begin(), tracks.end(), std::back_inserter(cuttedTracks),
				 [polygonPos](auto val) { return bg::intersects(polygonPos, val->getOuterPolygon()); });
	return cuttedTracks;
}
