#include "../../../src/geometry/GeometricOperations.h"
#include "../../../src/geometry/Rectangle.h"
#include "../../../src/world/lanelets/VehicularLanelet.h"
#include "../ros.h"
#include <geometry_msgs/PolygonStamped.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

#include <jsk_recognition_msgs/BoundingBoxArray.h>

// export lanelets as ROS msg. The ROS msg can be used in RVIZ for visualization
void exportRVIZ_lanelets(visualization_msgs::MarkerArray *lanelets_array,
                         std::vector<std::shared_ptr<VehicularLanelet>> *lanelets);

// export obstacles and calculated occupancies as ROS msg. The ROS msg can be used in RVIZ for visualization
void exportRVIZ_obstacles(jsk_recognition_msgs::BoundingBoxArray *obstacles_initial,
                          visualization_msgs::MarkerArray *marker_array,
                          std::vector<std::shared_ptr<Obstacle>> *obstacles,
                          std::vector<std::tuple<size_t, const std::vector<std::vector<occTypes>> *>> *occupancies,
                          visualization_msgs::MarkerArray *occupancy_array);
