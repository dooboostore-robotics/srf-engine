#pragma once


namespace srf_engine::net::detail {

// 지금 로컬로 다시 발행하는, 네트워크로 온 메시지의 나이 (thread_local). 토픽 큐가 lifespan 을 잴 때 쓴다.
struct Received {
  const void* message = nullptr;  // 이 메시지에만 (콜백이 같은 스레드에서 낸 다른 메시지에는 쓰지 않는다)
  bool age_known = false;         // 보낸 App 과의 시계 차이를 안다
  double age = 0.0;               // 초
  double uncertainty = 0.0;       // 초
};

Received& receiving_message();

}  // namespace srf_engine::net::detail
