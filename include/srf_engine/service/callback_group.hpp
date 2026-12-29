#pragma once


namespace srf_engine {

// ROS 2 callback group. 기본은 MutuallyExclusive: 한 노드의 구독/타이머 콜백은 서로 동시에 돌지 않아
// 노드 멤버에 락이 필요 없다 (노드끼리는 병렬). Reentrant는 노드 줄을 거치지 않고 바로 Executor로 간다.
// 서비스 핸들러는 노드 줄에 넣지 않는다 (동기 호출 데드락을 피하려고): 이 App 안에서 부르면 부른 스레드에서 돈다.
// 다른 App 이 부르면 그 App 들의 요청이 한 줄로 차례로 돌고 (MutuallyExclusive), Reentrant 인 서비스만 저마다 자기 줄에서 돈다: 다른 서비스가 오래 걸려도 바로 (비상 정지)
enum class CallbackGroup { MutuallyExclusive, Reentrant };

}  // namespace srf_engine
