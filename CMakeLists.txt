cmake_minimum_required(VERSION 3.25)
project(srf_engine VERSION 0.0.1 LANGUAGES CXX)

if(PROJECT_IS_TOP_LEVEL)
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
  set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
  set(CMAKE_POSITION_INDEPENDENT_CODE ON)
  # GCC 15 + libstdc++ variant -O2 inlining false positives (inside the standard library).
  if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    add_compile_options(-Wno-free-nonheap-object -Wno-psabi)
  endif()
  # Checked build: -DSRF_SANITIZE=thread | address | undefined
  set(SRF_SANITIZE "" CACHE STRING "Sanitizer: thread, address, undefined (empty = off)")
  if(SRF_SANITIZE)
    add_compile_options(-fsanitize=${SRF_SANITIZE} -fno-omit-frame-pointer -g)
    add_link_options(-fsanitize=${SRF_SANITIZE})
  endif()
  include(CTest)
endif()

# A parent project may preset these (e.g. an app turns tests off before add_subdirectory).
option(SRF_BUILD_TESTS "Build srf engine tests" ${PROJECT_IS_TOP_LEVEL})

if(SRF_BUILD_TESTS)
  add_compile_definitions(_GLIBCXX_ASSERTIONS)  # 빈 optional · 범위 밖 [] 을 그 자리에서 잡는다 (ABI 는 같다)
endif()

find_package(Threads REQUIRED)
find_package(ZLIB REQUIRED)  # topic_codec: 브라우저 · bag 으로 가는 depth(16UC1)
find_path(ZSTD_INCLUDE_DIR zstd.h HINTS /opt/homebrew/include /usr/local/include REQUIRED)  # pack: App 사이의 토픽
find_library(ZSTD_LIBRARY zstd HINTS /opt/homebrew/lib /usr/local/lib REQUIRED)
find_path(SODIUM_INCLUDE_DIR sodium.h HINTS /opt/homebrew/include /usr/local/include REQUIRED)  # noise: App 사이의 인증 · 암호
find_library(SODIUM_LIBRARY NAMES libsodium.a sodium HINTS /opt/homebrew/lib /usr/local/lib REQUIRED)  # 정적인 것 먼저: 로봇에 따로 깔지 않게

add_library(srf_engine STATIC
  src/cloud_io.cpp
  src/msgs/srf_msgs.cpp
  src/keyframe_cloud_io.cpp
  src/app_config.cpp
  src/config_file.cpp
  src/context.cpp
  src/executor/executor.cpp
  src/executor/strand.cpp
  src/app.cpp
  src/log/log.cpp
  src/net/topic_codec.cpp
  src/net/topic_detail.cpp
  src/net/net_protocol.cpp
  src/net/net_peer.cpp
  src/net/frame_header.cpp
  src/net/send/send_queue.cpp
  src/net/pack.cpp
  src/net/keys.cpp
  src/net/noise.cpp
  src/net/session.cpp
  src/net/rpc.cpp
  src/net/codecs/builtin.cpp
  src/net/origin.cpp
  src/net/codecs/basic.cpp
  src/net/codecs/parameters.cpp
  src/net/codecs/control.cpp
  src/net/codecs/actions.cpp
  src/net/codecs/lifecycle.cpp
  src/node.cpp
  src/lifecycle/state_machine.cpp
  src/lifecycle/lifecycle_node.cpp
  src/lifecycle/lifecycle_service_client.cpp
  src/math.cpp
  src/parameter/param_value.cpp
  src/parameter/parameter_manager.cpp
  src/parameter_rpc.cpp
  src/service/service_base.cpp
  src/service/service_call.cpp
  src/service/service_server.cpp
  src/service/service_event_call.cpp
  src/service/service_registry.cpp
  src/time/system_time_source.cpp
  src/time/simulated_time_source.cpp
  src/time/timer.cpp
  src/topic/subscription_stats.cpp
  src/topic/delivery.cpp
  src/topic/deadline_watch.cpp
  src/topic/subscription_base.cpp
  src/topic/topic_registry.cpp
  src/urdf.cpp
  src/util/args.cpp
  src/util/base64.cpp
  src/util/env.cpp
  src/util/hash.cpp
  src/util/http.cpp
  src/util/i18n.cpp
  src/util/json.cpp
  src/util/serial.cpp
  src/util/strings.cpp
  src/util/yaml.cpp
  src/device/device_loop.cpp
  src/device/device_manager.cpp
  src/nodes/app_node.cpp
  src/nodes/diagnostic_aggregator_node.cpp
)

add_library(srf_engine::srf_engine ALIAS srf_engine)

include(cmake/translations.cmake)  # srf_engine_translations(): 다른 레포도 쓴다
srf_engine_translations(srf_engine)

target_include_directories(srf_engine
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(srf_engine PUBLIC Threads::Threads PRIVATE ZLIB::ZLIB ${ZSTD_LIBRARY} ${SODIUM_LIBRARY})
target_include_directories(srf_engine PRIVATE ${ZSTD_INCLUDE_DIR} ${SODIUM_INCLUDE_DIR})
target_compile_features(srf_engine PUBLIC cxx_std_20)
target_compile_options(srf_engine PRIVATE -Wall -Wextra -Wpedantic)

# 무거운 계산의 GPU 고르기 (compute/opencl_device.hpp: cuda → gpu → mps, 못 쓰면 부르는 쪽이 cpu). OpenCL 이 없으면 빠진다
find_package(OpenCL QUIET)
if(OpenCL_FOUND)
  target_sources(srf_engine PRIVATE src/compute/opencl_device.cpp)
  target_link_libraries(srf_engine PUBLIC OpenCL::OpenCL)
  target_compile_definitions(srf_engine PUBLIC SRF_ENGINE_HAS_OPENCL=1)
  message(STATUS "srf_engine: OpenCL found — GPU device auto = cuda → gpu → mps → cpu")
else()
  message(STATUS "srf_engine: no OpenCL — heavy computation on cpu only")
endif()

if(SRF_BUILD_TESTS)
  add_executable(srf_engine_tests
    tests/test_main.cpp
    tests/test_topics.cpp
    tests/test_teardown.cpp
    tests/test_qos_time.cpp
    tests/test_fallback.cpp
    tests/test_topic_detail.cpp
    tests/test_origin.cpp
    tests/test_node_select.cpp
    tests/test_receive_from.cpp
    tests/test_app_select.cpp
    tests/test_topic_switch.cpp
    tests/test_lifecycle.cpp
    tests/test_cloud_io.cpp
    tests/test_timers.cpp
    tests/test_parameters.cpp
    tests/test_plugin.cpp
    tests/test_urdf.cpp
    tests/test_nodes.cpp
    tests/test_util.cpp
    tests/test_i18n.cpp
    tests/test_net.cpp
    tests/test_large_messages.cpp
    tests/test_send_order.cpp
    tests/test_send_queue.cpp
    tests/test_srf_msgs.cpp
    tests/test_pack.cpp
    tests/test_noise.cpp
    tests/test_encryption.cpp
    tests/test_app_node.cpp
    tests/test_session.cpp
    tests/test_two_servers.cpp
    tests/test_device_manager.cpp
    tests/test_action.cpp
    tests/test_service_events.cpp
    tests/test_concurrency.cpp
  )
  target_link_libraries(srf_engine_tests PRIVATE srf_engine::srf_engine)
  target_compile_options(srf_engine_tests PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME srf_engine_tests COMMAND srf_engine_tests)
  add_test(NAME srf_engine_translations COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/tools/check_translations.py --korean ${CMAKE_CURRENT_SOURCE_DIR})
endif()

install(TARGETS srf_engine ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
