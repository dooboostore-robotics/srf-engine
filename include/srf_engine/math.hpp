#pragma once

#include <cmath>  // users get std::sqrt/atan2 through this header

#include "srf_engine/msgs.hpp"

// tf2와 같은 규약: Transform은 "자식 좌표계의 점을 부모 좌표계로 옮기는" 변환이다.
// 쿼터니언은 (x, y, z, w), 오른손 법칙, w가 스칼라 부분이다.
namespace srf_engine::math {

constexpr double kPi = 3.14159265358979323846;
inline constexpr msgs::Transform kIdentity{};

msgs::Quaternion normalize(const msgs::Quaternion& q);
msgs::Quaternion conjugate(const msgs::Quaternion& q);
msgs::Quaternion multiply(const msgs::Quaternion& a, const msgs::Quaternion& b);
msgs::Vector3 rotate(const msgs::Quaternion& q, const msgs::Vector3& v);
msgs::Quaternion from_axis_angle(const msgs::Vector3& axis, double angle);
msgs::Quaternion from_rpy(double roll, double pitch, double yaw);
msgs::Transform compose(const msgs::Transform& outer, const msgs::Transform& inner);
msgs::Transform inverse(const msgs::Transform& t);
msgs::Vector3 apply(const msgs::Transform& t, const msgs::Vector3& point);
msgs::Point apply(const msgs::Transform& t, const msgs::Point& point);
msgs::Quaternion slerp(const msgs::Quaternion& a_in, const msgs::Quaternion& b_in, double ratio);
msgs::Transform interpolate(const msgs::Transform& a, const msgs::Transform& b, double ratio);

struct Rpy {
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
};

Rpy to_rpy(const msgs::Quaternion& q_in);
msgs::Quaternion from_yaw(double yaw);
double yaw_of(const msgs::Quaternion& q);

}  // namespace srf_engine::math
