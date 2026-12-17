#pragma once

// PointCloud2 ↔ 점 · 색 배열 (x · y · z float32 + rgb — RealSense · ROS 와 같은 꼴). 순수 계산.
#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "srf_engine/msgs.hpp"

namespace srf_engine {

// x · y · z (FLOAT32) 가 없거나 big endian · 데이터가 모자라면 false. rgb 가 없으면 회색
bool read_cloud(const msgs::PointCloud2& cloud, std::vector<std::array<float, 3>>& points,
                std::vector<std::array<std::uint8_t, 3>>& colors);

// 정리 안 된 클라우드 (height 1, point_step 16)
msgs::PointCloud2 make_cloud(const std::vector<std::array<float, 3>>& points, const std::vector<std::array<std::uint8_t, 3>>& colors,
                                         const std::string& frame_id, double stamp);

// PLY (binary little endian: x · y · z float, red · green · blue uchar) 로 적는다 — MeshLab · CloudCompare 가 바로 연다.
// 임시 파일에 쓰고 이름을 바꾼다 (쓰다 꺼져도 앞 파일이 남는다). 클라우드를 못 읽거나 파일을 못 쓰면 false
bool write_ply(const std::string& path, const msgs::PointCloud2& cloud);
// write_ply 가 적은 꼴 (binary little endian, x · y · z float + red · green · blue uchar, 이 순서) 만 읽는다. 못 열거나 꼴이 다르거나 점이 모자라면 false
bool read_ply(const std::string& path, std::vector<std::array<float, 3>>& points, std::vector<std::array<std::uint8_t, 3>>& colors);

}  // namespace srf_engine
