// Unit tests for the rotation-only deskew (CloudRotationCorrection.h).
// Run: ./build/lio_sam/test_cloud_rotation_correction
//
// With a constant angular velocity w, the rotation from sweep start to time t is exactly
// Exp(w * t), so every corrected point has a known answer.

#include "lio_sam/CloudRotationCorrection.h"

#include <cstdint>

#include <gtest/gtest.h>

namespace
{
constexpr double kStart = 100.0;   // sweep start (s)
constexpr double kSweep = 0.1;     // sweep length (s)
constexpr double kTol = 1e-4;      // points are floats at 10 m, so about 1e-6 m plus margin

// 100 Hz IMU from 5 ms before the sweep to 25 ms after it, so t0 falls between two samples.
std::deque<sensor_msgs::msg::Imu::SharedPtr> constantGyro(const Eigen::Vector3d& w)
{
    std::deque<sensor_msgs::msg::Imu::SharedPtr> buffer;
    for (std::int64_t i = 0; i < 14; ++i)
    {
        auto msg = std::make_shared<sensor_msgs::msg::Imu>();
        msg->header.stamp = rclcpp::Time(std::int64_t{100'000'000'000} - 5'000'000 + i * 10'000'000);
        msg->angular_velocity.x = w.x();
        msg->angular_velocity.y = w.y();
        msg->angular_velocity.z = w.z();
        buffer.push_back(msg);
    }
    return buffer;
}

// Deskews one point measured at `time` seconds into the sweep.
Eigen::Vector3d deskew(const Eigen::Vector3d& w_I, const Eigen::Isometry3d& T_LI,
                       const Eigen::Vector3d& p, double time)
{
    auto buffer = constantGyro(w_I);
    CloudRotationCorrection crc;
    crc.initialize(kStart, kStart + kSweep, T_LI, buffer);
    crc.generateCorrectionFrames();

    PointXYZIRT point{};
    point.getVector3fMap() = p.cast<float>();
    point.time = static_cast<float>(time);
    pcl::PointCloud<PointXYZIRT> cloud;
    cloud.push_back(point);
    crc.correctCloudPoints(cloud);
    return cloud[0].getVector3fMap().cast<double>();
}
}  // namespace

TEST(CloudRotationCorrection, ConstantYawRotatesByRateTimesTime)
{
    const Eigen::Vector3d p(10.0, 0.0, 1.0);
    // Start, inside the first bin, on a knot, mid-sweep, end of sweep.
    for (double t : {0.0, 0.002, 0.005, 0.043, 0.1})
    {
        const Eigen::Vector3d expected = Eigen::AngleAxisd(t, Eigen::Vector3d::UnitZ()) * p;
        const Eigen::Vector3d got = deskew(Eigen::Vector3d::UnitZ(), Eigen::Isometry3d::Identity(), p, t);
        EXPECT_LT((got - expected).norm(), kTol) << "t = " << t;
    }
}

// A large extrinsic (90 deg) makes a forgotten IMU -> lidar rotation obvious; the real one is 0.86 deg.
TEST(CloudRotationCorrection, GyroIsRotatedIntoLidarFrame)
{
    Eigen::Isometry3d T_LI = Eigen::Isometry3d::Identity();
    T_LI.linear() = Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitX()).toRotationMatrix();
    const Eigen::Vector3d p(10.0, 2.0, 1.0);
    const Eigen::Vector3d w_I(0.0, 0.0, 1.0);

    const Eigen::Vector3d w_L = T_LI.linear() * w_I;  // (0, -1, 0)
    const Eigen::Vector3d expected = Eigen::AngleAxisd(0.08, w_L) * p;
    EXPECT_LT((deskew(w_I, T_LI, p, 0.08) - expected).norm(), kTol);
}

// Past the last knot (0.105 s) the last angular velocity is extrapolated, not skipped.
TEST(CloudRotationCorrection, PointPastLastKnotIsExtrapolated)
{
    const Eigen::Vector3d p(10.0, 0.0, 0.0);
    const Eigen::Vector3d expected = Eigen::AngleAxisd(0.107, Eigen::Vector3d::UnitZ()) * p;
    const Eigen::Vector3d got = deskew(Eigen::Vector3d::UnitZ(), Eigen::Isometry3d::Identity(), p, 0.107);
    EXPECT_LT((got - expected).norm(), kTol);
}
