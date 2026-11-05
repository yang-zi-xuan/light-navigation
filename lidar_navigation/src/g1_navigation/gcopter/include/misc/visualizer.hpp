#ifndef VISUALIZER_HPP
#define VISUALIZER_HPP

#include "gcopter/trajectory.hpp"
#include "gcopter/traj_representation.hpp"

#include <iostream>
#include <memory>
#include <chrono>
#include <cmath>
#include <algorithm>
#include <iomanip>
#include <sstream>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

// Visualizer for the planner
class Visualizer
{
  private:
    rclcpp::Node::SharedPtr node;

    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr routePub;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr wayPointsPub;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr trajectoryPub;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr crossHoleTrajectoryPub;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr meshPub;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr edgePub;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr spherePub;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr currentPositionPub;

    double visualizeHeight = 0.3;

  public:
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr speedPub;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr thrPub;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr tiltPub;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr bdrPub;

  public:
    Visualizer(rclcpp::Node::SharedPtr nh_) : node(nh_)
    {
        // 低频显示类: reliable + transient_local (RViz late-joiner 需要看到)
        rclcpp::QoS qos_latched = rclcpp::QoS(rclcpp::KeepLast(10));
        qos_latched.reliable();
        qos_latched.transient_local();

        // 高频实时数据: best_effort + volatile
        rclcpp::QoS qos_realtime = rclcpp::QoS(rclcpp::KeepLast(1));
        qos_realtime.best_effort();
        qos_realtime.durability_volatile();

        // 低频规划结果 - 使用 latched QoS
        routePub = node->create_publisher<visualization_msgs::msg::Marker>("/visualizer/route",
                                                                           qos_latched);
        wayPointsPub = node->create_publisher<visualization_msgs::msg::Marker>(
            "/visualizer/waypoints", qos_latched);
        trajectoryPub = node->create_publisher<visualization_msgs::msg::Marker>(
            "/visualizer/trajectory", qos_latched);
        crossHoleTrajectoryPub = node->create_publisher<visualization_msgs::msg::Marker>(
            "/visualizer/cross_hole_trajectory", qos_latched);
        spherePub = node->create_publisher<visualization_msgs::msg::Marker>("/visualizer/spheres",
                                                                            qos_latched);
        currentPositionPub = node->create_publisher<visualization_msgs::msg::Marker>(
            "/visualizer/current_position", qos_latched);

        // 高频调试数据 - 使用 realtime QoS
        meshPub = node->create_publisher<visualization_msgs::msg::Marker>("/visualizer/mesh",
                                                                          qos_realtime);
        edgePub = node->create_publisher<visualization_msgs::msg::Marker>("/visualizer/edge",
                                                                          qos_realtime);
        speedPub =
            node->create_publisher<std_msgs::msg::Float64>("/visualizer/speed", qos_realtime);
        thrPub = node->create_publisher<std_msgs::msg::Float64>("/visualizer/total_thrust",
                                                                qos_realtime);
        tiltPub =
            node->create_publisher<std_msgs::msg::Float64>("/visualizer/tilt_angle", qos_realtime);
        bdrPub =
            node->create_publisher<std_msgs::msg::Float64>("/visualizer/body_rate", qos_realtime);
    }

    // 可视化 trajectory（轨迹和航点）
    template <int D>
    inline void visualizeTrajectory(const Trajectory<D, 2> &traj,
                                    const MincoTraj_Params &traj_params)
    {
        visualization_msgs::msg::Marker trajMarker;
        trajMarker.header.stamp = node->now();
        trajMarker.header.frame_id = "map";
        trajMarker.ns = "trajectory";
        trajMarker.id = 0;
        trajMarker.type = visualization_msgs::msg::Marker::LINE_LIST;
        trajMarker.action = visualization_msgs::msg::Marker::ADD;
        trajMarker.color.r = 0.00;
        trajMarker.color.g = 0.50;
        trajMarker.color.b = 1.00;
        trajMarker.color.a = 1.00;
        trajMarker.scale.x = 0.10;

        if (traj.getPieceNum() > 0)
        {
            double T = 0.01;
            Eigen::Vector2d lastX = traj.getPos(0.0);
            for (double t = T; t < traj.getTotalDuration(); t += T)
            {
                geometry_msgs::msg::Point point;
                Eigen::Vector2d X = traj.getPos(t);
                point.x = lastX(0);
                point.y = lastX(1);
                point.z = visualizeHeight;
                trajMarker.points.push_back(point);
                point.x = X(0);
                point.y = X(1);
                point.z = visualizeHeight;
                trajMarker.points.push_back(point);
                lastX = X;
            }
            trajectoryPub->publish(trajMarker);
        }

        visualization_msgs::msg::Marker wayPointsMarker_Empty;
        wayPointsMarker_Empty.header.stamp = node->now();
        wayPointsMarker_Empty.header.frame_id = "map";
        wayPointsMarker_Empty.ns = "waypoints";
        wayPointsMarker_Empty.id = 0;
        wayPointsMarker_Empty.type = visualization_msgs::msg::Marker::SPHERE_LIST;
        wayPointsMarker_Empty.action = visualization_msgs::msg::Marker::ADD;
        wayPointsMarker_Empty.color.r = 1.00;
        wayPointsMarker_Empty.color.g = 0.00;
        wayPointsMarker_Empty.color.b = 0.00;
        wayPointsMarker_Empty.color.a = 1.00;
        wayPointsMarker_Empty.scale.x = 0.35;
        wayPointsMarker_Empty.scale.y = 0.35;
        wayPointsMarker_Empty.scale.z = 0.10;

        visualization_msgs::msg::Marker wayPointsMarker_Narrow;
        wayPointsMarker_Narrow.header.stamp = node->now();
        wayPointsMarker_Narrow.header.frame_id = "map";
        wayPointsMarker_Narrow.ns = "waypoints";
        wayPointsMarker_Narrow.id = 1;
        wayPointsMarker_Narrow.type = visualization_msgs::msg::Marker::SPHERE_LIST;
        wayPointsMarker_Narrow.action = visualization_msgs::msg::Marker::ADD;
        wayPointsMarker_Narrow.color.r = 0.00;
        wayPointsMarker_Narrow.color.g = 0.00;
        wayPointsMarker_Narrow.color.b = 1.00;
        wayPointsMarker_Narrow.color.a = 1.00;
        wayPointsMarker_Narrow.scale.x = 0.35;
        wayPointsMarker_Narrow.scale.y = 0.35;
        wayPointsMarker_Narrow.scale.z = 0.35;

        geometry_msgs::msg::Point point;
        point.x = traj_params.headPVA(0, 0);
        point.y = traj_params.headPVA(1, 0);
        point.z = visualizeHeight + 0.1;
        wayPointsMarker_Empty.points.push_back(point);
        point.x = traj_params.tailPVA(0, 0);
        point.y = traj_params.tailPVA(1, 0);
        point.z = visualizeHeight + 0.2;
        wayPointsMarker_Empty.points.push_back(point);
        for (int i = 0; i < traj_params.points.cols(); i++)
        {
            if (traj_params.is_point_spacious(i) == true)
            {
                // std::cout<<"Empty: "<<point.x<<" "<<point.y<<" "<<point.z<<std::endl;
                point.x = traj_params.points(0, i);
                point.y = traj_params.points(1, i);
                point.z = visualizeHeight + 0.1;
                wayPointsMarker_Empty.points.push_back(point);
            }
            else
            {
                // std::cout<<"Non-empty: "<<point.x<<" "<<point.y<<" "<<point.z<<std::endl;

                point.x = traj_params.points(0, i);
                point.y = traj_params.points(1, i);
                point.z = visualizeHeight + 0.2;
                wayPointsMarker_Narrow.points.push_back(point);
            }
        }
        wayPointsPub->publish(wayPointsMarker_Empty);
        wayPointsPub->publish(wayPointsMarker_Narrow);
    }

    template <int D>
    inline void
    visualizeCrossHoleTrajectory(const Trajectory<D, 2> &traj,
                                 const std::vector<MincoTraj_Params::CrossHoleInterval> &intervals)
    {
        visualization_msgs::msg::Marker marker;
        marker.header.stamp = node->now();
        marker.header.frame_id = "map";
        marker.ns = "cross_hole_deform_trajectory";
        marker.id = 0;
        marker.type = visualization_msgs::msg::Marker::LINE_LIST;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose.orientation.w = 1.0;
        marker.color.r = 1.00;
        marker.color.g = 0.55;
        marker.color.b = 0.00;
        marker.color.a = 1.00;
        marker.scale.x = 0.10;

        if (traj.getPieceNum() <= 0 || intervals.empty())
        {
            marker.action = visualization_msgs::msg::Marker::DELETE;
            crossHoleTrajectoryPub->publish(marker);
            return;
        }

        const double total_duration = traj.getTotalDuration();
        const double sample_dt = 0.01;
        for (const auto &interval : intervals)
        {
            const double start =
                std::max(0.0, std::min(interval.active_start_time, total_duration));
            const double end = std::max(start, std::min(interval.active_end_time, total_duration));
            if (end - start <= 1e-6)
            {
                continue;
            }

            double last_t = start;
            Eigen::Vector2d last = traj.getPos(last_t);
            for (double t = start + sample_dt; t < end; t += sample_dt)
            {
                Eigen::Vector2d current = traj.getPos(t);
                geometry_msgs::msg::Point point;
                point.x = last.x();
                point.y = last.y();
                point.z = visualizeHeight + 0.10;
                marker.points.push_back(point);
                point.x = current.x();
                point.y = current.y();
                point.z = visualizeHeight + 0.10;
                marker.points.push_back(point);
                last = current;
                last_t = t;
            }

            if (end > last_t + 1e-6)
            {
                Eigen::Vector2d current = traj.getPos(end);
                geometry_msgs::msg::Point point;
                point.x = last.x();
                point.y = last.y();
                point.z = visualizeHeight + 0.10;
                marker.points.push_back(point);
                point.x = current.x();
                point.y = current.y();
                point.z = visualizeHeight + 0.10;
                marker.points.push_back(point);
            }
        }

        if (marker.points.empty())
        {
            marker.action = visualization_msgs::msg::Marker::DELETE;
        }
        crossHoleTrajectoryPub->publish(marker);
    }

    // Visualize traj pre
    template <int D> inline void visualizeTrajectory_Pre(const Trajectory<D, 2> &traj)
    {
        visualization_msgs::msg::Marker trajMarker;
        trajMarker.header.stamp = node->now();
        trajMarker.header.frame_id = "map";
        trajMarker.ns = "trajectory_pre";
        trajMarker.id = 0;
        trajMarker.type = visualization_msgs::msg::Marker::LINE_LIST;
        trajMarker.action = visualization_msgs::msg::Marker::ADD;
        trajMarker.color.r = 0.60;
        trajMarker.color.g = 0.20;
        trajMarker.color.b = 1.00;
        trajMarker.color.a = 1.00;
        trajMarker.scale.x = 0.10;

        if (traj.getPieceNum() > 0)
        {
            double T = 0.01;
            Eigen::Vector2d lastX = traj.getPos(0.0);
            for (double t = T; t < traj.getTotalDuration(); t += T)
            {
                geometry_msgs::msg::Point point;
                Eigen::Vector2d X = traj.getPos(t);
                point.x = lastX(0);
                point.y = lastX(1);
                point.z = visualizeHeight;
                trajMarker.points.push_back(point);
                point.x = X(0);
                point.y = X(1);
                point.z = visualizeHeight;
                trajMarker.points.push_back(point);
                lastX = X;
            }
            trajectoryPub->publish(trajMarker);
        }
    }

    // 独立可视化 route（路径）
    inline void visualizeRoute(const std::vector<Eigen::Vector2d> &route)
    {
        if (route.empty())
            return;

        visualization_msgs::msg::Marker routeMarker;
        routeMarker.id = 0;
        routeMarker.type = visualization_msgs::msg::Marker::LINE_LIST;
        routeMarker.header.stamp = node->now();
        routeMarker.header.frame_id = "map";
        routeMarker.ns = "route";
        routeMarker.action = visualization_msgs::msg::Marker::ADD;
        routeMarker.color.r = 1.00;
        routeMarker.color.g = 0.00;
        routeMarker.color.b = 0.00;
        routeMarker.color.a = 1.00;
        routeMarker.scale.x = 0.10;

        bool first = true;
        Eigen::Vector2d last;
        for (const auto &pt : route)
        {
            if (first)
            {
                first = false;
                last = pt;
                continue;
            }
            geometry_msgs::msg::Point point;
            point.x = last(0);
            point.y = last(1);
            point.z = visualizeHeight;
            routeMarker.points.push_back(point);
            point.x = pt(0);
            point.y = pt(1);
            point.z = visualizeHeight;
            routeMarker.points.push_back(point);
            last = pt;
        }
        routePub->publish(routeMarker);
    }

    inline void visualizeStartGoal(const Eigen::Vector2d &center, const double &radius,
                                   const int sg)
    {
        visualization_msgs::msg::Marker sphereMarkers, sphereDeleter;

        sphereMarkers.id = sg;
        sphereMarkers.type = visualization_msgs::msg::Marker::SPHERE_LIST;
        sphereMarkers.header.stamp = node->now();
        sphereMarkers.header.frame_id = "map";
        sphereMarkers.pose.orientation.w = 1.00;
        sphereMarkers.action = visualization_msgs::msg::Marker::ADD;
        sphereMarkers.ns = "StartGoal";

        sphereMarkers.color.r = 1.00;
        sphereMarkers.color.g = 0.00;
        sphereMarkers.color.b = 0.00;
        sphereMarkers.color.a = 1.00;
        sphereMarkers.scale.x = radius * 2.0;
        sphereMarkers.scale.y = radius * 2.0;
        sphereMarkers.scale.z = radius * 2.0;

        sphereDeleter = sphereMarkers;
        sphereDeleter.action = visualization_msgs::msg::Marker::DELETEALL;

        geometry_msgs::msg::Point point;
        point.x = center(0);
        point.y = center(1);
        point.z = visualizeHeight;
        sphereMarkers.points.push_back(point);

        if (sg == 0)
        {
            spherePub->publish(sphereDeleter);
            rclcpp::sleep_for(std::chrono::nanoseconds(1));
            sphereMarkers.header.stamp = node->now();
        }
        spherePub->publish(sphereMarkers);
    }

    // 当前坐标位置点：比起点/终点大，最高重叠优先级
    inline void visualizeCurrentPosition(const Eigen::Vector2d &center)
    {
        visualization_msgs::msg::Marker marker;
        marker.header.stamp = node->now();
        marker.header.frame_id = "map";
        marker.ns = "CurrentPosition";
        marker.id = 0;
        marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose.orientation.w = 1.00;
        marker.color.r = 1.00;
        marker.color.g = 0.00;
        marker.color.b = 0.00;
        marker.color.a = 1.00;
        // 起点/终点 radius=0.25 -> scale=0.5；当前点用 radius=0.5 -> scale=1.0，更大
        const double radius = 0.2;
        marker.scale.x = radius * 2.0;
        marker.scale.y = radius * 2.0;
        marker.scale.z = radius * 2.0;

        geometry_msgs::msg::Point point;
        point.x = center(0);
        point.y = center(1);
        point.z = visualizeHeight;
        marker.points.push_back(point);

        currentPositionPub->publish(marker);
    }
};

#endif
