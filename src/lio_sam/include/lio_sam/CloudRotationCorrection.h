#pragma once

#include "lio_sam/PointTypes.h"
#include "lio_sam/MathUtils.h"

#include <algorithm>
#include <deque>
#include <iterator>
#include <vector>

#include <Eigen/Geometry>
#include <pcl/point_cloud.h>

#include "rclcpp/rclcpp.hpp"
#include <sensor_msgs/msg/imu.hpp>
#include "tf2_eigen/tf2_eigen.hpp"

struct CloudRotationCorrection
{
    // rotation in LIDAR frame
    struct ImuRotationKnot
    {
        double time;
        Eigen::Vector3d w{Eigen::Vector3d::Zero()};
        Eigen::Matrix3d R{Eigen::Matrix3d::Identity()}; // R_t0_ti, rotation relative to time at start of lidar cloud scan
    };
    // refers to start/end of cloud scan in absolute time
    double t0, t1;
    std::vector<ImuRotationKnot> rot_knots_;
    std::deque<sensor_msgs::msg::Imu::SharedPtr> imu_frames_;
    Eigen::Matrix3d R_LI;

    // wrap this around a lock mutex when processing!
    void initialize(double t_start,
                    double t_end,
                    const Eigen::Isometry3d& T_LI,
                    std::deque<sensor_msgs::msg::Imu::SharedPtr>& imu_buffer)
    {
        rot_knots_.clear();
        rot_knots_.reserve(imu_buffer.size());
        // initialize
        t0 = t_start;
        t1 = t_end;
        R_LI = T_LI.rotation(); // grabbing rotation from extrinsic
        auto start_it = std::upper_bound(
            imu_buffer.begin(), imu_buffer.end(), t0,
            [](double time, const sensor_msgs::msg::Imu::SharedPtr& msg)
            {
                return time < rclcpp::Time(msg->header.stamp).seconds();
            }
        );
        auto end_it = std::lower_bound(
            imu_buffer.begin(), imu_buffer.end(), t1,
            [](const sensor_msgs::msg::Imu::SharedPtr& msg, double time)
            {
                return rclcpp::Time(msg->header.stamp).seconds() < time;
            }
        );
        if (start_it != imu_buffer.begin()) start_it = std::prev(start_it);
        if (end_it != imu_buffer.end()) end_it = std::next(end_it);
        imu_frames_.assign(start_it, end_it);
        
    }

    // vector is assumed to be time ordered since there is a rejection of out of order time sampled imu frames
    // CONSIDER adding the imu sample msg directly instead
    void add(double t_I, const Eigen::Vector3d& w_I)
    {
        // transform w_imu imu frame into w_L lidar frame
        Eigen::Vector3d w_L = R_LI * w_I;
        ImuRotationKnot irk{t0, w_L, Eigen::Matrix3d::Identity()};
        if (!rot_knots_.empty())
        {
            // create R value from current w_L
            double dt = t_I - rot_knots_.back().time;
            Eigen::Matrix3d R_prev = rot_knots_.back().R;
            
            irk.R = R_prev * utils::expSO3(w_L * dt);
            irk.time = t_I;
        }
        rot_knots_.push_back(irk);
    }
    void generateCorrectionFrames()
    {
        for (const sensor_msgs::msg::Imu::SharedPtr& msg: imu_frames_)
        {
            Eigen::Vector3d w_I;
            tf2::fromMsg(msg->angular_velocity, w_I);
            double time = rclcpp::Time(msg->header.stamp).seconds();
            add(time, w_I);
        }
    }
    void correctCloudPoints(pcl::PointCloud<PointXYZIRT>& cloud)
    {
        // NOTE: point.time is actually delta time
        for (PointXYZIRT& point: cloud)
        {
            Eigen::Vector3d p = point.getVector3fMap().cast<double>();
            // search Rotational Knots to see what time bin this point belongs to
            auto it = std::upper_bound(
                rot_knots_.begin(), rot_knots_.end(), t0 + point.time,
                [](double cloud_time, const ImuRotationKnot& knot)
                {
                    return cloud_time < knot.time;
                }
            );
            if (it == rot_knots_.end()) it = std::prev(it);
            if (it == rot_knots_.begin())
            {
                RCLCPP_WARN(rclcpp::get_logger("cloud_processor"), 
                           "Cloud point at (%f, %f, %f) at time %f, does not belong to a ImuRotationKnot correction frame",
                            point.x, point.y, point.z, t0 + point.time);
                continue;
            }

            // This is the starting rotation 
            Eigen::Matrix3d R_i = std::prev(it)->R;
            // Acting angular velocity 
            Eigen::Vector3d w = it->w;
            double dt = t0 + point.time - std::prev(it)->time;
            // R_new = R_i * exp(w * dt)
            point.getVector3fMap() = (R_i * utils::expSO3(w * dt) * p).cast<float>();
        }

    }
};
