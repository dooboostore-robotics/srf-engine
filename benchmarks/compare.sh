#!/usr/bin/env bash
# SRF vs ROS 2 성능 비교: 같은 컨테이너(ROS 2 공식 이미지)에서 srf_perf와 ros2_perf를 빌드해 차례로 돌린다.
#
#   ./benchmarks/compare.sh            # 전체
#   ./benchmarks/compare.sh --quick    # 짧게
#   ROS_IMAGE=ros:jazzy ./benchmarks/compare.sh
#
# 결과: benchmarks/results/<날짜>-<이미지>/{srf.json, ros2.json, results.md}
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
root="$(cd "$here/.." && pwd)"
image="${ROS_IMAGE:-ros:lyrical}"
args="${*:-}"
out_dir="benchmarks/results/$(date +%Y%m%d-%H%M%S)-${image//[:\/]/-}"
mkdir -p "$root/$out_dir"

docker run --rm -v "$root:/srf" -w /srf "$image" bash -lc "
  set -e
  source /opt/ros/\${ROS_DISTRO}/setup.bash
  cmake -S /srf -B /tmp/srf -DCMAKE_BUILD_TYPE=Release -DSRF_BUILD_TESTS=OFF > /tmp/srf.log 2>&1
  cmake --build /tmp/srf -j\$(nproc) --target srf_perf >> /tmp/srf.log 2>&1 || { tail -30 /tmp/srf.log; exit 1; }
  cmake -S /srf/benchmarks/ros2 -B /tmp/ros2 -DCMAKE_BUILD_TYPE=Release > /tmp/ros2.log 2>&1
  cmake --build /tmp/ros2 -j\$(nproc) >> /tmp/ros2.log 2>&1 || { tail -30 /tmp/ros2.log; exit 1; }
  {
    echo \"- 이미지: $image (ROS_DISTRO=\${ROS_DISTRO})\"
    echo \"- CPU: \$(nproc) cores, \$(uname -m), kernel \$(uname -r)\"
    echo \"- 컴파일러: \$(c++ --version | head -1)\"
  } > /srf/$out_dir/env.md
  /tmp/srf/srf_perf $args --json /srf/$out_dir/srf.json
  /tmp/ros2/ros2_perf $args --json /srf/$out_dir/ros2.json
"
echo
cat "$root/$out_dir/env.md"
echo
python3 "$here/compare.py" "$root/$out_dir/srf.json" "$root/$out_dir/ros2.json" --out "$root/$out_dir/results.md"
echo
echo "saved: $out_dir"
