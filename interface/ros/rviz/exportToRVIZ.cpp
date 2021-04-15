#include "exportToRVIZ.h"
#include <jsk_recognition_msgs/BoundingBox.h>
#include <tf/transform_datatypes.h>

void exportRVIZ_lanelets(visualization_msgs::MarkerArray *markerArray,
                         std::vector<std::shared_ptr<VehicularLanelet>> *lanelets) {

    geometry_msgs::Point32 point;
    point.z = 0.0; // Lanelet network and obstacles are just two dimensional
    int j;
    int i;

    for (size_t i = 0; i < lanelets->size(); i++) {
        visualization_msgs::Marker marker;
        marker.ns = "aLanelet";
        marker.id = (*lanelets)[i]->getId();
        marker.type = visualization_msgs::Marker::LINE_STRIP;
        marker.action = visualization_msgs::Marker::ADD;
        marker.lifetime = ros::Duration();
        marker.header.frame_id = "/my_frame";
        marker.header.stamp = ros::Time::now();
        marker.scale.x = 0.08;
        // Set the color -- be sure to set alpha to something non-zero!
        marker.color.r = 0.5f;
        marker.color.g = 0.5f;
        marker.color.b = 1.0f;
        marker.color.a = 1.0;

        const std::vector<vertice> &leftBoundary = (*lanelets)[i]->getLeftBorderVertices();
        const std::vector<vertice> &rightBoundary = (*lanelets)[i]->getRightBorderVertices();

        for (size_t idx_3 = 0; idx_3 < leftBoundary.size(); idx_3++) {
            geometry_msgs::Point tmp_p;

            tmp_p.x = leftBoundary[idx_3].x;
            tmp_p.y = leftBoundary[idx_3].y;
            marker.points.push_back(tmp_p);
        }

        for (int idx_4 = rightBoundary.size() - 1; idx_4 >= 0; idx_4--) {
            geometry_msgs::Point tmp_p;

            tmp_p.x = rightBoundary[idx_4].x;
            tmp_p.y = rightBoundary[idx_4].y;
            marker.points.push_back(tmp_p);
        }

        geometry_msgs::Point end_p;
        end_p.x = leftBoundary[0].x;
        end_p.y = leftBoundary[0].y;
        marker.points.push_back(end_p);
        markerArray->markers.push_back(marker);
    }
}

void exportRVIZ_obstacles(jsk_recognition_msgs::BoundingBoxArray *obstacles_initial,
                          visualization_msgs::MarkerArray *marker_array,
                          std::vector<std::shared_ptr<Obstacle>> *obstacles,
                          std::vector<std::tuple<size_t, const std::vector<std::vector<occTypes>> *>> *occupancies,
                          visualization_msgs::MarkerArray *occupancy_array) {

    obstacles_initial->header.stamp = ros::Time::now();
    obstacles_initial->header.frame_id = "/my_frame";

    geometry_msgs::Point32 point;
    point.z = 0.0; // Lanelet network and obstacles are just two dimensional
    int j;
    int i;
    int marker_id = 0;

    std::cout << "Starting occ loop" << std::endl;
    for (auto &occ : *occupancies) {
        // we assume that obstacles and occupancies are not necessarily in the same order
        std::shared_ptr<Obstacle> obstacle;
        for (auto &obst : *obstacles) {
            if (obst->getId() == std::get<0>(occ)) {
                obstacle = obst;
                break;
            }
        }
        visualization_msgs::Marker marker;
        marker.header.frame_id = "/my_frame";
        marker.header.stamp = ros::Time::now();
        marker.id = std::get<0>(occ);
        marker.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
        marker.text = std::to_string(marker.id);
        marker.pose.position.x = obstacle->getXpos();
        marker.pose.position.y = obstacle->getYpos();
        marker.pose.position.z = 1;
        marker.pose.orientation.x = 0.0;
        marker.pose.orientation.y = 0.0;
        marker.pose.orientation.z = 0.0;
        marker.pose.orientation.w = 1.0;
        marker.scale.x = 1.0;
        marker.scale.y = 1.0;
        marker.scale.z = 1.0;
        // Set the color -- be sure to set alpha to something non-zero!
        marker.color.r = 0.0f;
        marker.color.g = 1.0f;
        marker.color.b = 0.0f;
        marker.color.a = 1.0;

        marker_array->markers.push_back(marker);

        Shape *obstacleShape = &(obstacle->getGeoShape());
        if (obstacleShape->getType() == "rectangle") {
            jsk_recognition_msgs::BoundingBox poly_initialPos;
            geometry_msgs::Pose obj_pose;

            poly_initialPos.header.frame_id = "/my_frame";
            poly_initialPos.header.stamp = ros::Time::now();
            std::vector<vertice> p, q;
            vertice q1;
            q1.x = obstacle->getXpos();
            q1.y = obstacle->getYpos();

            tf::Quaternion obj_quat = tf::createQuaternionFromRPY(0.0, 0.0, obstacle->getOrientation());
            tf::quaternionTFToMsg(obj_quat, obj_pose.orientation);
            obj_pose.position.x = q1.x;
            obj_pose.position.y = q1.y;
            obj_pose.position.z = 0.65;

            poly_initialPos.pose = obj_pose;
            poly_initialPos.dimensions.x = obstacleShape->getLength();
            poly_initialPos.dimensions.y = obstacleShape->getWidth();
            poly_initialPos.dimensions.z = 1.3;

            obstacles_initial->boxes.push_back(poly_initialPos);
            obstacleShape = 0;
        }

        std::vector<std::vector<occTypes>> occMatrix = *std::get<1>(occ);
        for (size_t idx_1 = 0; idx_1 < occMatrix.size(); idx_1++) {
            for (size_t idx_2 = 0; idx_2 < occMatrix[idx_1].size(); idx_2++) {
                for (size_t idx_3 = 0; idx_3 < occMatrix[idx_1][idx_2].vertices.size(); idx_3++) {
                    visualization_msgs::Marker marker;
                    marker.ns = "occ";
                    marker_id++;
                    marker.id = marker_id;
                    marker.type = visualization_msgs::Marker::LINE_STRIP;
                    marker.action = visualization_msgs::Marker::ADD;
                    marker.lifetime = ros::Duration();
                    marker.header.frame_id = "/my_frame";
                    marker.header.stamp = ros::Time::now();
                    marker.scale.x = 0.08;
                    // Set the color -- be sure to set alpha to something non-zero!
                    marker.color.r = 0.0f;
                    marker.color.g = 1.0f;
                    marker.color.b = 0.0f;
                    marker.color.a = 1.0 * std::pow(0.9, idx_1);

                    for (size_t idx_4 = 0; idx_4 < occMatrix[idx_1][idx_2].vertices[idx_3].outer().size(); idx_4++) {
                        geometry_msgs::Point tmp_p;
                        tmp_p.x = occMatrix[idx_1][idx_2].vertices[idx_3].outer()[idx_4].x();
                        tmp_p.y = occMatrix[idx_1][idx_2].vertices[idx_3].outer()[idx_4].y();
                        marker.points.push_back(tmp_p);
                    }

                    if (!occMatrix[idx_1][idx_2].vertices[idx_3].outer().empty()) {
                        geometry_msgs::Point tmp_p;

                        tmp_p.x = occMatrix[idx_1][idx_2].vertices[idx_3].outer()[0].x();
                        tmp_p.y = occMatrix[idx_1][idx_2].vertices[idx_3].outer()[0].y();
                        marker.points.push_back(tmp_p);
                    }

                    occupancy_array->markers.push_back(marker);
                }
            }
        }
    }
}
