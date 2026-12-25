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

// 점마다 그 점을 본 센서 자리 (vp_x · vp_y · vp_z FLOAT32, 클라우드 좌표 — PCL PointWithViewpoint): 카메라 여럿을 합친 구름 (point_cloud_merge) 이 싣는다.
//   그 필드가 없으면 false (쓰는 쪽은 클라우드 원점을 센서 자리로 본다)
bool read_viewpoints(const msgs::PointCloud2& cloud, std::vector<std::array<float, 3>>& viewpoints);
// 점마다 vp_x · vp_y · vp_z 를 뒤에 붙인다 (point_step +12). viewpoints 는 점 수와 같아야 한다 (아니면 std::invalid_argument)
void add_viewpoints(msgs::PointCloud2& cloud, const std::vector<std::array<float, 3>>& viewpoints);

// surface.ply 에 점과 함께 담는 면
struct PlyMesh {
  std::vector<std::array<std::uint32_t, 3>> triangles;  // 꼭짓점 = 점 번호 셋씩
  std::size_t filled = 0;                               // triangles 끝의 이만큼은 본 면이 아니라 구멍을 채운 것 (추측)
  std::string fill = {};                                // 무엇으로 채웠나 ("none" · 지름 m · "full"). 비었으면 모른다
};

// PLY (binary little endian: x · y · z float, red · green · blue uchar) 로 적는다 — MeshLab · CloudCompare 가 바로 연다.
// 임시 파일에 쓰고 이름을 바꾼다 (쓰다 꺼져도 앞 파일이 남는다). 클라우드를 못 읽거나 파일을 못 쓰면 false
//   mesh 를 주면 면도 담는다 (element face · vertex_indices). 채운 면이 있으면 점 · 면마다 uchar filled (1 = 채웠다; 점은 채운 면만 쓰는 꼭짓점).
//   mesh.fill 은 머리의 "comment srf_fill_holes 값"
//   mesh_vertices: cloud 끝의 이만큼은 면의 꼭짓점일 뿐 3D 지도의 점이 아니다 (머리의 "comment srf_points N" = 앞 N 개가 점)
bool write_ply(const std::string& path, const msgs::PointCloud2& cloud, const PlyMesh& mesh = {}, std::size_t mesh_vertices = 0);
// write_ply 가 적은 꼴만 읽는다. 못 열거나 꼴이 다르거나 점이 모자라면 false.
//   mesh 를 안 주면 3D 지도의 점만 (costmap · 위치 추정에 가는 것): 면의 꼭짓점일 뿐인 것과 채운 것은 뺀다. 주면 꼭짓점 전부와 면 — 없는 점을 가리키는 면이 있으면 false
bool read_ply(const std::string& path, std::vector<std::array<float, 3>>& points, std::vector<std::array<std::uint8_t, 3>>& colors, PlyMesh* mesh = nullptr);
// 머리만 읽는다 (없는 · 못 읽는 파일이면 면 0)
struct PlyFaces {
  std::size_t count = 0;
  bool filled = false;  // 채운 면이 있다
  std::string fill;     // 무엇으로 채웠나. 비었으면 안 적혀 있다
  bool operator==(const PlyFaces&) const = default;
};
PlyFaces read_ply_faces(const std::string& path);
bool ply_has_faces(const std::string& path);

}  // namespace srf_engine
