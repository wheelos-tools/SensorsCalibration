#pragma once

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

// constexpr float deg2rad = M_PI / 180.0f;

struct LaserCorrection {
  float rot_correction = 0.f;
  float vert_correction = 0.f;
  float dist_correction = 0.f;
  bool two_pt_correction_available = false;
  float dist_correction_x = 0.f;
  float dist_correction_y = 0.f;
  float vert_offset_correction = 0.f;
  float horiz_offset_correction = 0.f;
  int max_intensity = 255;
  int min_intensity = 0;
  float focal_distance = 0.f;
  float focal_slope = 0.f;

  /* cached values calculated when the calibration file is read */
  float cos_rot_correction = 1.0f;  ///< cosine of rot_correction
  float sin_rot_correction = 0.f;   ///< sine of rot_correction
  float cos_vert_correction = 0.f;  ///< cosine of vert_correction
  float sin_vert_correction = 1.0f; ///< sine of vert_correction

  int laser_ring = 0; ///< ring number for this laser
};

struct LidarPointXYZIRT {
  PCL_ADD_POINT4D;
  float intensity;
  uint16_t ring;
  double timestamp;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
} EIGEN_ALIGN16;

POINT_CLOUD_REGISTER_POINT_STRUCT(
    LidarPointXYZIRT,
    (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)(
        uint16_t, ring, ring)(double, timestamp, timestamp))

struct ApolloPointXYZIT {
  PCL_ADD_POINT4D;
  uint32_t intensity;
  double timestamp;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
} EIGEN_ALIGN16;
POINT_CLOUD_REGISTER_POINT_STRUCT(ApolloPointXYZIT,
                                  (float, x, x)(float, y, y)(float, z, z)(
                                      uint32_t, intensity,
                                      intensity)(double, timestamp, timestamp))

inline void convert_pointcloud(const pcl::PointCloud<ApolloPointXYZIT> &src,
                               pcl::PointCloud<LidarPointXYZIRT> &dst) {
  dst.clear();
  for (const auto &pt : src.points) {
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
      continue; // Skip invalid points
    }
    LidarPointXYZIRT new_pt;
    new_pt.x = pt.x;
    new_pt.y = pt.y;
    new_pt.z = pt.z;
    new_pt.intensity = static_cast<float>(pt.intensity);
    // calc ring
    double horizontal_distance = std::sqrt(pt.x * pt.x + pt.y * pt.y);
    float angle = 0.0f;
    if (horizontal_distance > 1e-6) {
      angle = std::atan2(pt.z, horizontal_distance) * 180.0f / M_PI;
    } else {
      angle = pt.z > 0 ? 90.0f : -90.0f; // Handle vertical points
    }
    // std::vector<float> ring_angles = {
    //     -16.0f, -14.0f, -12.0f, -10.0f, -8.0f, -6.0f, -4.0f, -2.0f,
    //     0.0f,   2.0f,   4.0f,   6.0f,   8.0f,  10.0f, 12.0f, 14.0f};
    std::vector<float> ring_angles = {
    14.0f, 12.0f, 10.0f, 8.0f, 6.0f, 4.0f, 2.0f, 0.0f,
    -2.0f, -4.0f, -6.0f, -8.0f, -10.0f, -12.0f, -14.0f, -16.0f
    };
    uint16_t ring = 0;
    float min_diff = std::numeric_limits<float>::max();
    for (size_t i = 0; i < ring_angles.size(); ++i) {
      float diff = std::abs(angle - ring_angles[i]);
      if (diff < min_diff) {
        min_diff = diff;
        ring = static_cast<uint16_t>(i);
      }
    }
    new_pt.ring = ring;
    new_pt.timestamp = pt.timestamp;

    dst.push_back(new_pt);
  }
  dst.width = dst.points.size();
  dst.height = 1;      // Assuming unorganized point cloud
  dst.is_dense = true; // Assuming no NaN values
}

inline void convert_pointcloud(const pcl::PointCloud<ApolloPointXYZIT> &src,
                               pcl::PointCloud<pcl::PointXYZI> &dst) {
  dst.clear();
  for (const auto &pt : src.points) {
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
      continue; // Skip invalid points
    }
    pcl::PointXYZI new_pt;
    new_pt.x = pt.x;
    new_pt.y = pt.y;
    new_pt.z = pt.z;
    new_pt.intensity = static_cast<float>(pt.intensity);
    dst.push_back(new_pt);
  }
  dst.width = dst.points.size();
  dst.height = 1;      // Assuming unorganized point cloud
  dst.is_dense = true; // Assuming no NaN values
}
