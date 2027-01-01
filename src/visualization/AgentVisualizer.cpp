#include <dynamic_gap/visualization/AgentVisualizer.h>
#include <dynamic_gap/utils/PedestrianVisibility.h>

namespace dynamic_gap
{   

AgentVisualizer::AgentVisualizer(ros::NodeHandle& nh, const DynamicGapConfig& cfg)
{
    pedHistoryPublisher = nh.advertise<visualization_msgs::MarkerArray>("pedestrian_histories", 10);

    pedColors = std_msgs::ColorRGBA();
    pedColors.r = 0.50f;
    pedColors.g = 0.50f;
    pedColors.b = 0.50f;
    pedColors.a = 1.0f;

    egoRobotMarkerPublisher = nh.advertise<visualization_msgs::Marker>("ego_robot_marker", 10);

    egoRobotColor = std_msgs::ColorRGBA();
    egoRobotColor.r = 0.0f;
    egoRobotColor.g = 0.0f;
    egoRobotColor.b = 0.0f;
    egoRobotColor.a = 1.0f;

    // display only: the planner and the recorded data always use every pedestrian
    ros::param::param<bool>("/viz_visible_peds_only", visiblePedsOnly_, false);
    if (visiblePedsOnly_)
        ROS_INFO_STREAM("AgentVisualizer: drawing only the parts of pedestrians the laser scan sees (/viz_visible_peds_only)");
}

void AgentVisualizer::drawPedestrianHistories(const std::map<std::string, geometry_msgs::Pose> & currentTrueAgentPoses,
                                            const std::map<std::string, geometry_msgs::Vector3Stamped> & currentTrueAgentVels,
                                            const std::string & robot_frame,
                                            const boost::shared_ptr<sensor_msgs::LaserScan const> & scan)
{
    // ROS_INFO_STREAM_NAMED("AgentVisualizer", "[drawPedestrianHistories]");

    pedHistoryPublisher.publish(pedestrianHistoryMarkers(currentTrueAgentPoses, currentTrueAgentVels, robot_frame, scan));
}

visualization_msgs::MarkerArray AgentVisualizer::pedestrianHistoryMarkers(const std::map<std::string, geometry_msgs::Pose> & currentTrueAgentPoses,
                                                                          const std::map<std::string, geometry_msgs::Vector3Stamped> & currentTrueAgentVels,
                                                                          const std::string & robot_frame,
                                                                          const boost::shared_ptr<sensor_msgs::LaserScan const> & scan) const
{
    visualization_msgs::MarkerArray pedHistoryMarkerArray;

    // RViz holds stamped markers back until the transform of that time arrives, at most 100 of them, so the
    // new markers would come after the clearing one or not at all (flicker). Stamp 0 is drawn at once
    const ros::Time stamp = visiblePedsOnly_ ? ros::Time(0) : ros::Time::now();
    std::vector<VisiblePedestrianPart> visibleParts; // in the order of currentTrueAgentPoses
    if (visiblePedsOnly_)
    {
        // the set of drawn pedestrians changes from message to message: clear the old markers
        // first, or a pedestrian that became hidden would keep its disc on screen
        visualization_msgs::Marker clearMarker;
        clearMarker.header.frame_id = robot_frame;
        clearMarker.header.stamp = stamp;
        clearMarker.ns = "pedestrian_histories";
        clearMarker.action = visualization_msgs::Marker::DELETEALL;
        pedHistoryMarkerArray.markers.push_back(clearMarker);

        if (!scan)
            return pedHistoryMarkerArray;

        std::vector<geometry_msgs::Point> centers;
        for (const auto & agent : currentTrueAgentPoses)
            centers.push_back(agent.second.position);
        visibleParts = visiblePedestrianParts(centers, *scan);
    }

    size_t agentIdx = 0;
    int numHistories = 5;
    for (const auto & agent : currentTrueAgentPoses)
    {
        const std::string & agentID = agent.first;
        const geometry_msgs::Pose & agentPose = agent.second;

        const VisiblePedestrianPart * part = visiblePedsOnly_ ? &visibleParts.at(agentIdx++) : nullptr;
        if (part && !part->visible())
            continue;

        // ROS_INFO_STREAM_NAMED("AgentVisualizer", "Agent ID: " << agentID);  
        // ROS_INFO_STREAM_NAMED("AgentVisualizer", "Agent Pose: " << agentPose.position.x << ", " << agentPose.position.y << ", " << agentPose.position.z);
        // ROS_INFO_STREAM_NAMED("AgentVisualizer", "Agent Orientation: " << agentPose.orientation.x << ", " << agentPose.orientation.y << ", " << agentPose.orientation.z << ", " << agentPose.orientation.w);

        visualization_msgs::Marker pedHistoryMarker;
        pedHistoryMarker.header.frame_id = robot_frame;
        pedHistoryMarker.header.stamp = stamp;
        pedHistoryMarker.ns = "pedestrian_histories";
        pedHistoryMarker.id = pedHistoryMarkerArray.markers.size();
        pedHistoryMarker.type = visualization_msgs::Marker::CYLINDER;
        pedHistoryMarker.action = visualization_msgs::Marker::ADD;
        pedHistoryMarker.pose = agentPose;
        pedHistoryMarker.scale.x = 0.45;
        pedHistoryMarker.scale.y = 0.45;
        pedHistoryMarker.scale.z = 0.00001; // Height of the cylinder
        pedHistoryMarker.color = pedColors;

        if (part && !part->whole)
        {
            // partly hidden: the seen part instead of the disc (and of its copies along the velocity).
            // The disc is drawn smaller than the body in the scan, so the part is shrunk with it
            const double drawnScale = 0.5 * pedHistoryMarker.scale.x / kScanPedestrianRadius;
            pedHistoryMarker.type = visualization_msgs::Marker::TRIANGLE_LIST;
            pedHistoryMarker.pose.orientation = geometry_msgs::Quaternion(); // the part is in robot axes
            pedHistoryMarker.pose.orientation.w = 1.0;
            pedHistoryMarker.scale.x = drawnScale;
            pedHistoryMarker.scale.y = drawnScale;
            pedHistoryMarker.scale.z = 1.0;
            pedHistoryMarker.points = part->triangles;
        }

        // Set the lifetime of the marker
        // pedHistoryMarker.lifetime = ros::Duration(0.1); // 0.1 seconds

        // ROS_INFO_STREAM_NAMED("AgentVisualizer", "Pedestrian Marker: ");
        // ROS_INFO_STREAM_NAMED("AgentVisualizer", "        " << pedHistoryMarker);

        // Add the marker to the array
        pedHistoryMarkerArray.markers.push_back(pedHistoryMarker);

        for (int i = 0; i < numHistories; i++)
        {
            geometry_msgs::Vector3Stamped agentVel = currentTrueAgentVels.at(agentID);

            pedHistoryMarker.id = pedHistoryMarkerArray.markers.size();

            pedHistoryMarker.pose.position.x += agentVel.vector.x;
            pedHistoryMarker.pose.position.y += agentVel.vector.y;
            pedHistoryMarker.color.a -= (1.0f / numHistories);

            // Add the marker to the array
            pedHistoryMarkerArray.markers.push_back(pedHistoryMarker);
        }

    }

    return pedHistoryMarkerArray;
}


void AgentVisualizer::drawEgoRobot(const geometry_msgs::PoseStamped & poseStamped)
{
    clearMarkerPublisher(egoRobotMarkerPublisher);

    visualization_msgs::Marker marker;

    marker.header = poseStamped.header;
    marker.ns = "egorobot";
    marker.type = visualization_msgs::Marker::CYLINDER;
    marker.action = visualization_msgs::Marker::ADD;

    marker.pose = poseStamped.pose;      

    marker.scale.x = 0.45;
    marker.scale.y = 0.45;     
    marker.scale.z = 0.00000001;
    
    marker.id = 0;

    marker.color = egoRobotColor;

    egoRobotMarkerPublisher.publish(marker);
}

}