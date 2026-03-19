#include <visualization_msgs/MarkerArray.h>
#include "radar_structs.h"

void buildMarkers(const std::vector<RadarPoint>& points,
                  visualization_msgs::MarkerArray& array,
                  const std::string& frame)
{
    array.markers.clear();
    int id = 0;

    for (const auto& p : points) {
        if (!p.det_valid) continue;

        visualization_msgs::Marker m;
        m.header.frame_id = frame;
        m.header.stamp = ros::Time::now();
        m.ns = "radar_points";
        m.id = id++;
        m.type = visualization_msgs::Marker::SPHERE;
        m.action = visualization_msgs::Marker::ADD;

        m.pose.position.x = p.x;
        m.pose.position.y = p.y;
        m.pose.position.z = p.z;

        m.scale.x = 0.3;
        m.scale.y = 0.3;
        m.scale.z = 0.3;

        m.color.r = 1.0;
        m.color.a = 1.0;

        array.markers.push_back(m);
    }
}

