#include "srf_engine/compute/opencl_device.hpp"

#include <algorithm>
#include <utility>

namespace srf_engine::compute {
namespace {

std::string device_text(cl_device_id device, cl_device_info info) {
  std::size_t size = 0;
  clGetDeviceInfo(device, info, 0, nullptr, &size);
  std::string text(size, '\0');
  clGetDeviceInfo(device, info, size, text.data(), nullptr);
  while (!text.empty() && text.back() == '\0') text.pop_back();
  return text;
}

std::string platform_text(cl_platform_id platform, cl_platform_info info) {
  std::size_t size = 0;
  clGetPlatformInfo(platform, info, 0, nullptr, &size);
  std::string text(size, '\0');
  clGetPlatformInfo(platform, info, size, text.data(), nullptr);
  while (!text.empty() && text.back() == '\0') text.pop_back();
  return text;
}

}  // namespace

std::vector<OpenClDevice> opencl_devices(const std::string& want, std::string& log) {
  // GPU 장치를 종류별로: NVIDIA = cuda, Apple = mps, 나머지 = gpu
  std::vector<OpenClDevice> found, ordered;
  cl_uint platform_count = 0;
  if (clGetPlatformIDs(0, nullptr, &platform_count) != CL_SUCCESS || platform_count == 0) {
    log += "no OpenCL platform · ";
    return ordered;
  }
  std::vector<cl_platform_id> platforms(platform_count);
  clGetPlatformIDs(platform_count, platforms.data(), nullptr);
  for (cl_platform_id platform : platforms) {
    cl_uint device_count = 0;
    if (clGetDeviceIDs(platform, CL_DEVICE_TYPE_GPU, 0, nullptr, &device_count) != CL_SUCCESS || device_count == 0) continue;
    std::vector<cl_device_id> devices(device_count);
    clGetDeviceIDs(platform, CL_DEVICE_TYPE_GPU, device_count, devices.data(), nullptr);
    const std::string platform_name = platform_text(platform, CL_PLATFORM_NAME);
    for (cl_device_id device : devices) {
      const std::string vendor = device_text(device, CL_DEVICE_VENDOR);
      const std::string kind = vendor.find("NVIDIA") != std::string::npos ? "cuda" : platform_name.find("Apple") != std::string::npos ? "mps" : "gpu";
      found.push_back({platform, device, kind, device_text(device, CL_DEVICE_NAME)});
    }
  }
  const std::vector<std::string> order = {"cuda", "gpu", "mps"};
  auto start = std::find(order.begin(), order.end(), want);
  if (start == order.end()) start = order.begin();  // auto
  for (auto kind = start; kind != order.end(); ++kind) {
    bool any = false;
    for (const auto& device : found)
      if (device.kind == *kind) ordered.push_back(device), any = true;
    if (!any && want != "auto") log += *kind + " device missing · ";  // 고른 것이 없으면 다음 순서로
  }
  if (found.empty()) log += "no OpenCL GPU · ";
  return ordered;
}

std::optional<OpenClDevice> select_opencl_device(const std::string& want, std::string& log) {
  auto devices = opencl_devices(want, log);
  if (devices.empty()) return std::nullopt;
  return std::move(devices.front());
}

}  // namespace srf_engine::compute
