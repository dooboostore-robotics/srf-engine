#pragma once

// 우리 메시지 가운데 면 · 거리장 · 소리. (msgs.hpp 의 srf_msgs/… 와 같은 꾸러미. 칸의 이름은 isaac_ros_nvblox 의 것에서 왔지만 뜻이 다른 칸이 있어 서로 통하지 않는다)
// Mesh: 색 있는 면을 블록마다. 바뀐 블록만 보낸다.
//   받는 법: 온 블록은 그 번호의 옛 블록을 통째로 바꾼다. 꼭짓점이 없는 블록은 지운다. clear 면 갖고 있던 것을 다 버리고 받는다.
#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "srf_engine/msgs.hpp"

namespace srf_engine::msgs::srf_msgs {

struct Index3D {
  std::int32_t x = 0, y = 0, z = 0;
};

struct MeshBlock {  // 안의 배열은 길이가 같거나 비어 있다
  std::vector<Point32> vertices;  // header.frame_id 좌표 (블록 안 좌표가 아니다)
  std::vector<Point32> normals;   // 비면 받는 쪽이 삼각형에서 구한다
  // 0 ~ 1. a 는 어디서 온 면인지: 1.0 본 면 · 0.5 채운 면 · 0.9 불러온 면 · 0.4 불러온 지도의 채운 면
  std::vector<ColorRGBA> colors;
  std::vector<std::int32_t> triangles;  // 이 블록의 꼭짓점 번호, 셋씩. 앞면은 반시계
};

struct Mesh {
  Header header;
  float block_size_m = 0.0F;
  std::vector<Index3D> block_indices;  // 번호 × block_size_m = 블록의 낮은 모서리
  std::vector<MeshBlock> blocks;       // block_indices 와 같은 차례
  bool clear = false;
  std::uint32_t seq = 0;  // 메시지마다 1 씩 는다. 건너뛰었으면 잃은 것이 있으니 내는 노드의 get_mesh 로 전체를 다시 받는다 — 그 답의 seq 까지가 답에 들어 있다 (0 = 안 쓴다)
};

// Audio: 소리 한 토막. 칸의 이름은 audio_common_msgs (AudioInfo · AudioDataStamped) 의 것이고, 토막마다 스스로 읽을 수 있게 하나로 묶었다 (Image 의 encoding 처럼).
struct Audio {
  Header header;  // stamp = 첫 표본을 잰 시각
  std::uint8_t channels = 1;
  std::uint32_t sample_rate = 0;       // Hz
  std::string sample_format = "S16LE";  // 압축하지 않은 PCM: 부호 있는 16 비트, 작은 끝부터, 채널이 번갈아
  std::vector<std::uint8_t> data;
};

// srv/EsdfAndGradients: 상자 안 칸마다 가장 가까운 물체까지의 거리 (m, 물체 속은 음수).
//   shortcut: 한 프로세스 안에서만 부른다 (네트워크 코덱이 없다), 지도와 계획기를 다른 컴퓨터에 두게 되면 register_rpc_codec
struct EsdfAndGradientsRequest {
  bool update_esdf = true, visualize_esdf = false, use_aabb = true;
  std::string frame_id;
  Point aabb_min_m;
  Vector3 aabb_size_m;
};
struct EsdfAndGradientsResponse {
  Header header;  // 지도 좌표계 · 마지막으로 쌓은 구름의 시각
  Point origin_m;  // 첫 칸의 낮은 모서리
  float voxel_size_m = 0.0F;
  Float32MultiArray esdf_and_gradients;  // x · y · z 차례, z 가 가장 빨리 바뀐다. 못 본 칸 = 노드의 esdf_and_gradients_unobserved_value
  bool success = false;
};

// 삼각형 메시를 블록으로 나눈다: 삼각형은 무게중심의 블록에, 블록 사이에서 같이 쓰는 꼭짓점은 양쪽에. clear 를 켠 전체 한 장이 나온다.
//   triangles 끝의 filled 개는 채운 면: 꼭짓점을 따로 두어 (본 면과 같이 쓰지 않게) colors 의 a 로 가른다. loaded: 불러온 지도의 면.
//   normals · colors 는 비울 수 있다 (colors 가 비면 채운 면도 가르지 못한다). 없는 꼭짓점을 가리키는 삼각형이 있거나 길이가 안 맞으면 std::invalid_argument
Mesh make_mesh(const std::vector<std::array<float, 3>>& vertices, const std::vector<std::array<float, 3>>& normals, const std::vector<std::array<std::uint8_t, 3>>& colors,
               const std::vector<std::array<std::uint32_t, 3>>& triangles, std::size_t filled, float block_size_m, const std::string& frame_id, double stamp, bool loaded = false);

}  // namespace srf_engine::msgs::srf_msgs

SRF_MESSAGE_NAME(srf_engine::msgs::srf_msgs::Mesh, "srf_msgs/Mesh")
SRF_MESSAGE_NAME(srf_engine::msgs::srf_msgs::Audio, "srf_msgs/Audio")
SRF_MESSAGE_NAME(srf_engine::msgs::srf_msgs::EsdfAndGradientsRequest, "srf_msgs/srv/EsdfAndGradients_Request")
SRF_MESSAGE_NAME(srf_engine::msgs::srf_msgs::EsdfAndGradientsResponse, "srf_msgs/srv/EsdfAndGradients_Response")
