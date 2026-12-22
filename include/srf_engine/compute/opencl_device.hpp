#pragma once

// OpenCL GPU 고르기 — 무거운 계산 (TSDF · 스캔 매칭) 이 같이 쓴다. srf_engine 이 OpenCL 을 찾았을 때만 있다 (SRF_ENGINE_HAS_OPENCL).
//   종류: cuda = NVIDIA GPU (CUDA API 가 아니라 NVIDIA 장치라는 뜻) · gpu = 다른 GPU (AMD · Intel) · mps = Apple GPU
//   순서: want 부터 cuda → gpu → mps ("auto" 는 cuda 부터). 아무것도 못 쓰면 부르는 쪽이 cpu 로 간다
#ifndef CL_TARGET_OPENCL_VERSION
#define CL_TARGET_OPENCL_VERSION 120
#endif
#ifndef CL_SILENCE_DEPRECATION
#define CL_SILENCE_DEPRECATION
#endif
#ifdef __APPLE__
#include <OpenCL/opencl.h>
#else
#include <CL/cl.h>
#endif

#include <optional>
#include <string>
#include <vector>

namespace srf_engine::compute {

struct OpenClDevice {
  cl_platform_id platform = nullptr;
  cl_device_id device = nullptr;
  std::string kind;  // cuda · gpu · mps
  std::string name;  // CL_DEVICE_NAME
};

// 쓸 수 있는 GPU 를 고르는 순서대로 (want: auto | cuda | gpu | mps — 모르는 값은 auto). 못 찾은 까닭은 log 뒤에 붙인다 ("… · ")
//   앞의 장치에서 context · 커널 만들기가 실패하면 다음 것을 쓰면 된다
std::vector<OpenClDevice> opencl_devices(const std::string& want, std::string& log);
// 그 첫째
std::optional<OpenClDevice> select_opencl_device(const std::string& want, std::string& log);

}  // namespace srf_engine::compute
