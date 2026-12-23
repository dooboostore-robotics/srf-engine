#pragma once

// nvblox_msgs 의 Mesh (isaac_ros_nvblox/nvblox_msgs, 이름 · 칸은 원본대로): 색 있는 면을 블록마다. 바뀐 블록만 보낸다.
//   받는 법: 온 블록은 그 번호의 옛 블록을 통째로 바꾼다. 꼭짓점이 없는 블록은 지운다. clear 면 갖고 있던 것을 다 버리고 받는다.
#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "srf_engine/msgs.hpp"

namespace srf_engine::msgs::nvblox_msgs {

struct Index3D {
  std::int32_t x = 0, y = 0, z = 0;
};

struct MeshBlock {  // 안의 배열은 길이가 같거나 비어 있다
  std::vector<Point32> vertices;  // header.frame_id 좌표 (블록 안 좌표가 아니다)
  std::vector<Point32> normals;   // 비면 받는 쪽이 삼각형에서 구한다
  // 0 ~ 1. a (원본은 늘 1) 는 어디서 온 면인지: 1.0 본 면 · 0.5 채운 면 · 0.9 불러온 면 · 0.4 불러온 지도의 채운 면
  std::vector<ColorRGBA> colors;
  std::vector<std::int32_t> triangles;  // 이 블록의 꼭짓점 번호, 셋씩. 앞면은 반시계
};

struct Mesh {
  Header header;
  float block_size_m = 0.0F;
  std::vector<Index3D> block_indices;  // 번호 × block_size_m = 블록의 낮은 모서리
  std::vector<MeshBlock> blocks;       // block_indices 와 같은 차례
  bool clear = false;
  std::uint32_t seq = 0;  // 원본에 없는 칸: 메시지마다 1 씩 는다. 건너뛰었으면 잃은 것이 있으니 전체를 다시 받는다 (0 = 안 쓴다)
};

// 삼각형 메시를 블록으로 나눈다: 삼각형은 무게중심의 블록에, 블록 사이에서 같이 쓰는 꼭짓점은 양쪽에. clear 를 켠 전체 한 장이 나온다.
//   triangles 끝의 filled 개는 채운 면: 꼭짓점을 따로 두어 (본 면과 같이 쓰지 않게) colors 의 a 로 가른다. loaded: 불러온 지도의 면.
//   loaded 의 채운 면은 a 에 그 조각 (모서리로 이어진 채운 삼각형들) 의 지름도 싣는다: 2/255 (1 cm) – 101/255 를 로그로, 0.4 = 거의 10 m 부터. 받은 쪽이 "이 지름까지만" 그린다.
//   어림이다: 맞붙은 구멍들은 하나로 잰다
//   normals · colors 는 비울 수 있다 (colors 가 비면 채운 면도 가르지 못한다). 없는 꼭짓점을 가리키는 삼각형이 있거나 길이가 안 맞으면 std::invalid_argument
Mesh make_mesh(const std::vector<std::array<float, 3>>& vertices, const std::vector<std::array<float, 3>>& normals, const std::vector<std::array<std::uint8_t, 3>>& colors,
               const std::vector<std::array<std::uint32_t, 3>>& triangles, std::size_t filled, float block_size_m, const std::string& frame_id, double stamp, bool loaded = false);
// 전체 한 장을 줄여 쓴 크기가 max_bytes 안팎인 여러 장으로 (한 프레임의 상한 32 MiB, 다른 토픽이 밀리지 않게). clear 는 첫 장만, seq 는 내는 쪽이 매긴다. 빈 메시면 그대로 한 장
std::vector<Mesh> split_mesh(Mesh whole, std::size_t max_bytes);

}  // namespace srf_engine::msgs::nvblox_msgs

SRF_MESSAGE_NAME(srf_engine::msgs::nvblox_msgs::Mesh, "nvblox_msgs/Mesh")
