#pragma once


namespace srf_engine {

inline constexpr const char* SERVICE_EVENT_SUFFIX = "/_service_event";

// 서비스가 불린 것을 <서비스>/_service_event 로 얼마나 알리나 (ROS 2 configure_introspection 의 METADATA · CONTENTS). 듣는 곳 (구독 · 녹화기) 이 있을 때만 낸다
//   Metadata: 누가 언제 불렀는지만. 비밀번호 · 열쇠 · 터미널에 친 글처럼 파일이나 화면에 남으면 안 되는 것이 오가는 서비스
enum class ServiceIntrospection { Metadata, Contents };

}  // namespace srf_engine
