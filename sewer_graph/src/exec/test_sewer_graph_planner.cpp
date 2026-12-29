#include "sewer_graph/sewer_graph.h"

#include <ros/ros.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <sensor_msgs/NavSatFix.h>

#include <cmath>
#include <string>
#include <vector>

int main(int argc, char **argv) {
  ros::init(argc, argv, "test_sewer_graph_planner");
  ros::NodeHandle node;
  ros::NodeHandle private_node("~");

  std::string graph_file;
  std::string frame_id;
  int start_vertex = 0;
  int goal_vertex = 719;
  if (!private_node.getParam("graph_file", graph_file) || graph_file.empty()) {
    ROS_FATAL("The graph_file parameter is required");
    return 1;
  }
  private_node.param("start_vertex", start_vertex, start_vertex);
  private_node.param("goal_vertex", goal_vertex, goal_vertex);
  private_node.param<std::string>("global_frame_id", frame_id, "map");

  sewer_graph::SewerGraph graph(graph_file);
  if (graph.nVertices() == 0) {
    ROS_FATAL("No vertices could be loaded from graph file: %s", graph_file.c_str());
    return 1;
  }

  const std::vector<int> route = graph.getBestRoute(start_vertex, goal_vertex);
  if (route.empty()) {
    ROS_FATAL("No route found from vertex %d to vertex %d", start_vertex, goal_vertex);
    return 1;
  }

  visualization_msgs::Marker route_marker;
  route_marker.header.frame_id = frame_id;
  route_marker.ns = "best_route";
  route_marker.action = visualization_msgs::Marker::ADD;
  route_marker.pose.orientation.w = 1.0;
  route_marker.id = 0;
  route_marker.type = visualization_msgs::Marker::LINE_STRIP;
  route_marker.scale.x = 1.5;
  route_marker.color.r = 0.0;
  route_marker.color.g = 1.0;
  route_marker.color.b = 0.0;
  route_marker.color.a = 1.0;

  const auto make_endpoint_marker = [&frame_id](
      const sewer_graph::SewerVertex& vertex, int id, float red, float green, float blue) {
    visualization_msgs::Marker marker;
    marker.header.frame_id = frame_id;
    marker.ns = "best_route";
    marker.action = visualization_msgs::Marker::ADD;
    marker.pose.position.x = vertex.x;
    marker.pose.position.y = vertex.y;
    marker.pose.position.z = 0.1;
    marker.pose.orientation.w = 1.0;
    marker.id = id;
    marker.type = visualization_msgs::Marker::CYLINDER;
    marker.scale.x = 4.0;
    marker.scale.y = 4.0;
    marker.scale.z = 0.2;
    marker.color.r = red;
    marker.color.g = green;
    marker.color.b = blue;
    marker.color.a = 1.0;
    return marker;
  };
  visualization_msgs::Marker start_marker =
      make_endpoint_marker(graph.getVertexContent(start_vertex), 1, 0.0, 0.0, 1.0);
  visualization_msgs::Marker goal_marker =
      make_endpoint_marker(graph.getVertexContent(goal_vertex), 2, 1.0, 0.0, 0.0);

  double route_length = 0.0;
  for (std::vector<int>::const_iterator it = route.begin(); it != route.end(); ++it) {
    const sewer_graph::SewerVertex vertex = graph.getVertexContent(*it);
    geometry_msgs::Point point;
    point.x = vertex.x;
    point.y = vertex.y;
    point.z = 0.0;
    route_marker.points.push_back(point);

    if (it != route.begin()) {
      const sewer_graph::SewerVertex previous = graph.getVertexContent(*(it - 1));
      route_length += std::hypot(vertex.x - previous.x, vertex.y - previous.y);
    }
  }

  visualization_msgs::MarkerArray node_labels;
  for (int vertex_id = 0; vertex_id < graph.nVertices(); ++vertex_id) {
    const sewer_graph::SewerVertex vertex = graph.getVertexContent(vertex_id);
    visualization_msgs::Marker label;
    label.header.frame_id = frame_id;
    label.ns = "graph_node_ids";
    label.action = visualization_msgs::Marker::ADD;
    label.pose.position.x = vertex.x;
    label.pose.position.y = vertex.y;
    label.pose.position.z = 2.0;
    label.pose.orientation.w = 1.0;
    label.id = vertex_id;
    label.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
    label.scale.z = 2.0;
    label.color.r = 1.0;
    label.color.g = 1.0;
    label.color.b = 0.0;
    label.color.a = 1.0;
    label.text = std::to_string(vertex_id);
    node_labels.markers.push_back(label);
  }

  ROS_INFO("Route from %d to %d has %zu vertices and length %.2f m",
           start_vertex, goal_vertex, route.size(), route_length);

  ros::Publisher graph_marker_pub =
      node.advertise<visualization_msgs::Marker>("visualization_marker", 10);
  ros::Publisher route_marker_pub =
      node.advertise<visualization_msgs::Marker>("plan_marker", 10);
  ros::Publisher node_label_pub =
      node.advertise<visualization_msgs::MarkerArray>("graph_node_labels", 10);
  ros::Publisher gps_pub =
      node.advertise<sensor_msgs::NavSatFix>("/gps/fix", 2, true);

  ros::Rate rate(1.0);
  while (ros::ok()) {
    const ros::Time stamp = ros::Time::now();
    std::vector<visualization_msgs::Marker> graph_markers = graph.getMarkers(frame_id);
    for (std::vector<visualization_msgs::Marker>::iterator it = graph_markers.begin();
         it != graph_markers.end(); ++it) {
      graph_marker_pub.publish(*it);
    }
    route_marker.header.stamp = stamp;
    start_marker.header.stamp = stamp;
    goal_marker.header.stamp = stamp;
    for (std::vector<visualization_msgs::Marker>::iterator it = node_labels.markers.begin();
         it != node_labels.markers.end(); ++it) {
      it->header.stamp = stamp;
    }
    route_marker_pub.publish(route_marker);
    route_marker_pub.publish(start_marker);
    route_marker_pub.publish(goal_marker);
    node_label_pub.publish(node_labels);
    gps_pub.publish(graph.getReferencePosition());
    ros::spinOnce();
    rate.sleep();
  }
  return 0;
}
