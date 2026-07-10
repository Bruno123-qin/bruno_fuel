#ifndef SAMPLE_WAYPOINTS_H
#define SAMPLE_WAYPOINTS_H

#include <ros/ros.h>
#include <tf/tf.h>
#include <nav_msgs/Path.h>

inline double nominalHeightToWorld(double base_z, double nominal_h) {
  // The original templates were authored around a nominal spawn altitude of 1.0m.
  return base_z + nominal_h - 1.0;
}

nav_msgs::Path point(double base_x = 0.0, double base_y = 0.0, double base_z = 1.0) {
  // Circle parameters
  nav_msgs::Path waypoints;
  geometry_msgs::PoseStamped pt;
  pt.pose.orientation = tf::createQuaternionMsgFromYaw(0.0);

  double h = 1.0;
  double scale = 7.0;

  pt.pose.position.y = base_y + scale * 0.0;
  pt.pose.position.x = base_x + scale * 2.0;
  pt.pose.position.z = nominalHeightToWorld(base_z, h);
  waypoints.poses.push_back(pt);

  pt.pose.position.y = base_y + scale * 0.0;
  pt.pose.position.x = base_x + scale * 4.0;
  pt.pose.position.z = nominalHeightToWorld(base_z, h);
  waypoints.poses.push_back(pt);

  pt.pose.position.y = base_y + scale * 0.25;
  pt.pose.position.x = base_x + scale * 5.0;
  pt.pose.position.z = nominalHeightToWorld(base_z, h);
  waypoints.poses.push_back(pt);

  pt.pose.position.y = base_y + scale * 0.5;
  pt.pose.position.x = base_x + scale * 5.3;
  pt.pose.position.z = nominalHeightToWorld(base_z, h);
  waypoints.poses.push_back(pt);

  pt.pose.position.y = base_y + scale * 0.75;
  pt.pose.position.x = base_x + scale * 5.0;
  pt.pose.position.z = nominalHeightToWorld(base_z, h);
  waypoints.poses.push_back(pt);

  pt.pose.position.y = base_y + scale * 1.0;
  pt.pose.position.x = base_x + scale * 4.0;
  pt.pose.position.z = nominalHeightToWorld(base_z, h);
  waypoints.poses.push_back(pt);

  pt.pose.position.y = base_y + scale * 1.0;
  pt.pose.position.x = base_x + scale * 2.0;
  pt.pose.position.z = nominalHeightToWorld(base_z, h);
  waypoints.poses.push_back(pt);

  pt.pose.position.y = base_y + scale * 1.0;
  pt.pose.position.x = base_x + scale * 0.0;
  pt.pose.position.z = nominalHeightToWorld(base_z, h);
  waypoints.poses.push_back(pt);
  // Return
  return waypoints;
}

// Circle trajectory
nav_msgs::Path circle(double base_x = 0.0, double base_y = 0.0, double base_z = 1.0) {
  double h = 1.0;
  double scale = 5.0;
  nav_msgs::Path waypoints;
  geometry_msgs::PoseStamped pt;
  pt.pose.orientation = tf::createQuaternionMsgFromYaw(0.0);

  pt.pose.position.y = base_y - 1.2 * scale;
  pt.pose.position.x = base_x + 2.5 * scale;
  pt.pose.position.z = nominalHeightToWorld(base_z, h);
  waypoints.poses.push_back(pt);

  pt.pose.position.y = base_y - 2.4 * scale;
  pt.pose.position.x = base_x + 5.0 * scale;
  pt.pose.position.z = nominalHeightToWorld(base_z, h);
  waypoints.poses.push_back(pt);
  pt.pose.position.y = base_y + 0.0 * scale;
  pt.pose.position.x = base_x + 5.0 * scale;
  pt.pose.position.z = nominalHeightToWorld(base_z, h);
  waypoints.poses.push_back(pt);

  pt.pose.position.y = base_y - 1.2 * scale;
  pt.pose.position.x = base_x + 2.5 * scale;
  pt.pose.position.z = nominalHeightToWorld(base_z, h);
  waypoints.poses.push_back(pt);

  pt.pose.position.y = base_y - 2.4 * scale;
  pt.pose.position.x = base_x + 0. * scale;
  pt.pose.position.z = nominalHeightToWorld(base_z, h);
  waypoints.poses.push_back(pt);
  pt.pose.position.y = base_y + 0.0 * scale;
  pt.pose.position.x = base_x + 0.0 * scale;
  pt.pose.position.z = nominalHeightToWorld(base_z, h);
  waypoints.poses.push_back(pt);

  pt.pose.position.y = base_y - 1.2 * scale;
  pt.pose.position.x = base_x + 2.5 * scale;
  pt.pose.position.z = nominalHeightToWorld(base_z, h);
  waypoints.poses.push_back(pt);

  pt.pose.position.y = base_y - 2.4 * scale;
  pt.pose.position.x = base_x + 5.0 * scale;
  pt.pose.position.z = nominalHeightToWorld(base_z, h);
  waypoints.poses.push_back(pt);
  pt.pose.position.y = base_y + 0.0 * scale;
  pt.pose.position.x = base_x + 5.0 * scale;
  pt.pose.position.z = nominalHeightToWorld(base_z, h);
  waypoints.poses.push_back(pt);

  pt.pose.position.y = base_y - 1.2 * scale;
  pt.pose.position.x = base_x + 2.5 * scale;
  pt.pose.position.z = nominalHeightToWorld(base_z, h);
  waypoints.poses.push_back(pt);

  pt.pose.position.y = base_y - 2.4 * scale;
  pt.pose.position.x = base_x + 0. * scale;
  pt.pose.position.z = nominalHeightToWorld(base_z, h);
  waypoints.poses.push_back(pt);
  pt.pose.position.y = base_y + 0.0 * scale;
  pt.pose.position.x = base_x + 0.0 * scale;
  pt.pose.position.z = nominalHeightToWorld(base_z, h);
  waypoints.poses.push_back(pt);

  // Return
  return waypoints;
}

// Figure 8 trajectory
nav_msgs::Path eight(double base_x = 0.0, double base_y = 0.0, double base_z = 1.0) {
  // Circle parameters
  double offset_x = 0.0;
  double offset_y = 0.0;
  double r = 10.0;
  double h = 2.0;
  nav_msgs::Path waypoints;
  geometry_msgs::PoseStamped pt;
  pt.pose.orientation = tf::createQuaternionMsgFromYaw(0.0);

  for (int i = 0; i < 1; ++i) {
    // First loop
    pt.pose.position.x = base_x + r + offset_x;
    pt.pose.position.y = base_y - r + offset_y;
    pt.pose.position.z = nominalHeightToWorld(base_z, h / 2);
    waypoints.poses.push_back(pt);
    pt.pose.position.x = base_x + r * 2 + offset_x * 2;
    pt.pose.position.y = base_y + 0;
    pt.pose.position.z = nominalHeightToWorld(base_z, h);
    waypoints.poses.push_back(pt);
    pt.pose.position.x = base_x + r * 3 + offset_x * 3;
    pt.pose.position.y = base_y + r;
    pt.pose.position.z = nominalHeightToWorld(base_z, h / 2);
    waypoints.poses.push_back(pt);
    pt.pose.position.x = base_x + r * 4 + offset_x * 4;
    pt.pose.position.y = base_y + 0;
    pt.pose.position.z = nominalHeightToWorld(base_z, h);
    waypoints.poses.push_back(pt);
    pt.pose.position.x = base_x + r * 3 + offset_x * 3;
    pt.pose.position.y = base_y - r;
    pt.pose.position.z = nominalHeightToWorld(base_z, h / 2);
    waypoints.poses.push_back(pt);
    pt.pose.position.x = base_x + r * 2 + offset_x * 2;
    pt.pose.position.y = base_y + 0;
    pt.pose.position.z = nominalHeightToWorld(base_z, h);
    waypoints.poses.push_back(pt);
    pt.pose.position.x = base_x + r + offset_x * 2;
    pt.pose.position.y = base_y + r;
    pt.pose.position.z = nominalHeightToWorld(base_z, h / 2);
    waypoints.poses.push_back(pt);
    pt.pose.position.x = base_x + 0 + offset_x;
    pt.pose.position.y = base_y + 0;
    pt.pose.position.z = nominalHeightToWorld(base_z, h);
    waypoints.poses.push_back(pt);
    // Second loop
    pt.pose.position.x = base_x + r + offset_x;
    pt.pose.position.y = base_y - r;
    pt.pose.position.z = nominalHeightToWorld(base_z, h / 2 * 3);
    waypoints.poses.push_back(pt);
    pt.pose.position.x = base_x + r * 2 + offset_x * 2;
    pt.pose.position.y = base_y + 0;
    pt.pose.position.z = nominalHeightToWorld(base_z, h);
    waypoints.poses.push_back(pt);
    pt.pose.position.x = base_x + r * 3 + offset_x * 3;
    pt.pose.position.y = base_y + r;
    pt.pose.position.z = nominalHeightToWorld(base_z, h / 2 * 3);
    waypoints.poses.push_back(pt);
    pt.pose.position.x = base_x + r * 4 + offset_x * 4;
    pt.pose.position.y = base_y + 0;
    pt.pose.position.z = nominalHeightToWorld(base_z, h);
    waypoints.poses.push_back(pt);
    pt.pose.position.x = base_x + r * 3 + offset_x * 3;
    pt.pose.position.y = base_y - r;
    pt.pose.position.z = nominalHeightToWorld(base_z, h / 2 * 3);
    waypoints.poses.push_back(pt);
    pt.pose.position.x = base_x + r * 2 + offset_x * 2;
    pt.pose.position.y = base_y + 0;
    pt.pose.position.z = nominalHeightToWorld(base_z, h);
    waypoints.poses.push_back(pt);
    pt.pose.position.x = base_x + r + offset_x;
    pt.pose.position.y = base_y + r + offset_y;
    pt.pose.position.z = nominalHeightToWorld(base_z, h / 2 * 3);
    waypoints.poses.push_back(pt);
    pt.pose.position.x = base_x + 0;
    pt.pose.position.y = base_y + 0;
    pt.pose.position.z = nominalHeightToWorld(base_z, h);
    waypoints.poses.push_back(pt);
  }
  return waypoints;
}
#endif
