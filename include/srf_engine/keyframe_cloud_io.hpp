#pragma once

// 지도의 3D 재료: SLAM 의 keyframe 마다 센서가 본 점구름과 그때의 (loop 까지 고친) 센서 자세. RTAB-Map 의 database 처럼 지도와 같이 저장해 두면
//   나중에 · 다른 PC 에서 면 (메시) 을 다시 만들 수 있다. 쓰는 쪽: srf-cartographer, 읽는 쪽: srf-point-cloud-reconstruction. 순수 계산.
//
// 파일 (KEYFRAME_CLOUDS_FILE_NAME, little endian): "SRFCLOUD" · u32 판 (1) · u32 장 수 → 장마다
//   f64 시각 · f64 × 7 자세 (map ← 센서: 위치 x y z, 사원수 x y z w) · u32 본문 크기 · u32 앞 68 바이트의 CRC32 · 본문 (zstd 프레임, 체크섬 포함)
//   본문을 풀면: f32 angle_step · f32 unit · u32 점 수 n · x y z (i16, × unit m) · r g b (u8). 자리마다 앞 점과의 차를 바이트 평면으로 모았다 (zstd 가 잘 누르게)
#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "srf_engine/msgs.hpp"

namespace srf_engine {

inline constexpr const char* KEYFRAME_CLOUDS_FILE_NAME = "keyframe_clouds.bin";  // 지도 폴더 안의 이름

// 센서 하나가 한 번 본 것. 카메라가 여럿이면 같은 시각의 것이 센서 수만큼
struct KeyframeCloud {
  double stamp = 0.0;
  msgs::Transform map_from_sensor;
  // > 0: 방향 칸 (floor(x/z / angle_step), floor(y/z / angle_step)) 마다 가장 가까운 점 하나로 솎았다 (센서는 z 를 본다 — 카메라).  0 = 솎지 않았다 (3D 라이다 …, 축은 구름의 것)
  float angle_step = 0.0F;
  std::vector<std::array<float, 3>> points;         // 센서 좌표 (m)
  std::vector<std::array<std::uint8_t, 3>> colors;  // 같은 차례, 0 0 0 = 색을 모른다
};

// 구름을 센서마다 나누고 (vp_* 가 있으면) 카메라의 것은 솎는다: 면을 쌓을 때 어차피 방향마다 가장 가까운 점만 쓴다. 센서에서 min_range 보다 가깝거나 max_range (m, 0 = 상한 없음) 보다 먼 점,
//   drop (구름 좌표의 x y z — 자기 몸) 이 참인 점은 버린다. map_from_sensor 에는 구름 ← 센서를 담는다. 못 읽는 구름이면 빈 목록
[[nodiscard]] std::vector<KeyframeCloud> split_keyframe_cloud(const msgs::PointCloud2& cloud, double min_range = 0.0, double max_range = 0.0,
                                                              const std::function<bool(double, double, double)>& drop = {});

// 메모리에 갖고 있을 꼴 (눌린 본문 — 베껴도 본문은 함께 쓴다)
struct PackedKeyframeCloud {
  double stamp = 0.0;
  msgs::Transform map_from_sensor;
  std::shared_ptr<const std::vector<std::uint8_t>> body;
};
[[nodiscard]] PackedKeyframeCloud pack_keyframe_cloud(const KeyframeCloud& cloud);
[[nodiscard]] KeyframeCloud unpack_keyframe_cloud(const PackedKeyframeCloud& cloud);  // 본문의 꼴 · 체크섬이 틀리면 std::runtime_error

// 임시 파일에 쓰고 이름을 바꾼다 (쓰다 꺼져도 앞 파일이 남는다). 못 쓰면 (디스크가 모자란다) 임시 파일을 지우고 false
bool write_keyframe_clouds(const std::string& path, const std::vector<PackedKeyframeCloud>& clouds);

// 조각으로 오는 파일 (네트워크 · 큰 파일) 을 장마다 푼다. 남이 준 바이트다: 꼴 · 판 · 크기 · 체크섬 · 자세가 맞지 않으면 std::runtime_error (까닭) — 그 뒤로는 쓰지 않는다
class KeyframeCloudReader {
 public:
  void feed(const std::uint8_t* data, std::size_t size);
  [[nodiscard]] std::optional<KeyframeCloud> next();  // 다 온 장이 없으면 nullopt
  [[nodiscard]] std::size_t total() const { return total_; }  // 장 수 (머리가 오기 전에는 0)
  [[nodiscard]] bool done() const { return headed_ && read_ == total_; }

 private:
  std::vector<std::uint8_t> buffer_;
  std::size_t at_ = 0, total_ = 0, read_ = 0;
  bool headed_ = false;
};

// 파일 전부를 차례로 each(장, 장 수) 에. each 가 false 를 주면 거기서 그만두고 false. 못 열거나 도중에 끊겼거나 꼴이 틀리면 std::runtime_error (그 앞의 장은 이미 갔다)
bool read_keyframe_clouds(const std::string& path, const std::function<bool(KeyframeCloud&&, std::size_t total)>& each);

}  // namespace srf_engine
