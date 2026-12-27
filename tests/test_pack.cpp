// App 사이 토픽 본문의 압축 (src/net/pack.hpp): 바이트까지 되돌아오나, 남이 보낸 깨진 것을 거절하나, 중계가 눌린 그대로 넘기나
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <bit>
#include <chrono>
#include <cstring>
#include <limits>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "../src/net/pack.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/net/rpc_codec.hpp"
#include "srf_engine/net/topic_codec.hpp"
#include "srf_engine/util/json.hpp"
#include "test_framework.hpp"
#include "test_keys.hpp"

using namespace std::chrono_literals;
using namespace srf_engine::net;
using srf_engine::Context;
using srf_engine::msgs::Image;
using srf_engine::msgs::PointCloud2;
using srf_engine::msgs::String;

namespace {

std::shared_ptr<const Frame> frame_of(Kind kind, const std::vector<std::uint8_t>& body) {
  Frame frame{kFramePeerTopic, "topic", kind, std::vector<std::uint8_t>(kQosHeaderSize, 7)};
  frame.payload.insert(frame.payload.end(), body.begin(), body.end());
  return std::make_shared<const Frame>(std::move(frame));
}
template <class T>
std::shared_ptr<const Frame> frame_of(const T& message) {
  RpcWriter writer;
  writer.deflate_depth = false;
  const auto* codec = find_topic_type(std::type_index(typeid(T)));
  codec->encode(writer, &message);
  return frame_of(codec->kind, writer.data);
}
// 눌렀다 풀면 바이트까지 같다. 눌렸는지를 돌려준다
bool same_after(const std::shared_ptr<const Frame>& frame, int level = 1) {
  const auto packed = pack_frame(frame, level, 1024);
  if (packed == frame) return false;
  CHECK(packed->type == kFramePeerTopicPacked && packed->payload.size() < frame->payload.size());
  const auto back = unpack_frame(*packed);
  CHECK(back && back->type == frame->type && back->topic == frame->topic && back->kind == frame->kind && back->payload == frame->payload);
  return true;
}
std::uint32_t random_state = 1;
std::uint32_t random_word() { return random_state = random_state * 1664525u + 1013904223u; }

PointCloud2 cloud_of(std::uint32_t points, std::uint32_t step) {
  PointCloud2 cloud;
  cloud.header = {1.5, "camera_depth_optical_frame"};
  cloud.width = points, cloud.height = 1, cloud.point_step = step, cloud.row_step = points * step;
  for (const char* name : {"x", "y", "z"}) cloud.fields.push_back({name, static_cast<std::uint32_t>(cloud.fields.size() * 4), srf_engine::msgs::PointField::FLOAT32, 1});
  cloud.data.resize(static_cast<std::size_t>(points) * step);
  for (std::size_t i = 0; i + 4 <= cloud.data.size(); i += 4) {
    const float value = i % 7 == 0 ? std::numeric_limits<float>::quiet_NaN() : 1.0F + static_cast<float>(i) * 1e-5F;
    std::memcpy(&cloud.data[i], &value, 4);
    if (i % 35 == 0) cloud.data[i] = static_cast<std::uint8_t>(random_word() >> 24);  // NaN 의 아래 비트도 지킨다
  }
  return cloud;
}
Image image_of(const std::string& encoding, std::uint32_t width, std::uint32_t height, std::uint32_t step) {
  Image image;
  image.header = {2.5, "camera"};
  image.width = width, image.height = height, image.encoding = encoding, image.step = step;
  image.data.resize(static_cast<std::size_t>(step) * height);
  for (std::size_t i = 0; i < image.data.size(); ++i) image.data[i] = static_cast<std::uint8_t>(i / 50 + (random_word() >> 31));
  return image;
}

template <class F>
bool eventually(F done, std::chrono::milliseconds limit = 8000ms) {
  const auto end = std::chrono::steady_clock::now() + limit;
  while (std::chrono::steady_clock::now() < end) {
    if (done()) return true;
    std::this_thread::sleep_for(20ms);
  }
  return done();
}
Context::Options app(const std::string& name, int server = 0, int level = 1) {
  Context::Options options;
  options.network.security = false;
  options.network.name = name;
  options.network.announce = false;
  options.network.host = "127.0.0.1";
  options.network.compression_level = level;
  if (server != 0) options.network.add_server("127.0.0.1", static_cast<std::uint16_t>(server));
  return options;
}

}  // namespace

SRF_TEST(pack_restores_every_byte_of_every_kind) {
  // 모든 메시지 타입 · 여러 크기. 그 타입의 형식이 아닌 본문이라도 (사용자 타입 · 깨진 메시지) 그대로 돌아온다
  std::vector<Kind> kinds{static_cast<Kind>(64), static_cast<Kind>(255)};
  for (const auto* type : topic_types()) kinds.push_back(type->kind);
  int packed = 0;
  for (const auto kind : kinds)
    for (const std::size_t size : {0, 1, 1023, 1024, 1025, 4097, 70001})
      for (const int mode : {0, 1, 2}) {  // 되풀이 · 0 · 무작위
        std::vector<std::uint8_t> body(size);
        for (std::size_t i = 0; i < size; ++i) body[i] = static_cast<std::uint8_t>(mode == 0 ? i / 3 % 11 : mode == 1 ? 0 : random_word() >> 24);
        const bool done = same_after(frame_of(kind, body));
        CHECK(!done || size >= 1024);
        if (mode == 2) CHECK(!done);  // 작아지지 않으면 그대로 보낸다
        packed += done;
      }
  CHECK(packed > static_cast<int>(kinds.size()) * 7);
  // 작은 압축본이 크게 풀리는 것: 상한을 넘으면 풀지 않는다
  const auto bomb = pack_frame(frame_of(Kind::String, std::vector<std::uint8_t>(1 << 20, 0)), 1, 1024);
  CHECK(bomb->type == kFramePeerTopicPacked && bomb->payload.size() < 1000);
  CHECK(unpack_frame(*bomb, 1 << 20).has_value() && !unpack_frame(*bomb, (1 << 20) - 1));
  CHECK(same_after(frame_of(String{std::string(5000, 'a')})) && same_after(frame_of(String{std::string(5000, 'a')}), 9));
}

SRF_TEST(pack_restores_points_and_pixels) {
  for (const std::uint32_t step : {12U, 13U, 14U, 16U, 20U, 32U, 48U, 1024U, 1028U})
    for (const std::uint32_t points : {101U, 1024U, 1025U, 5000U}) CHECK(same_after(frame_of(cloud_of(points, step))));
  CHECK(!same_after(frame_of(cloud_of(0, 16))) && !same_after(frame_of(cloud_of(0, 0))));
  auto odd = cloud_of(3000, 16);
  odd.data.resize(odd.data.size() - 5);  // 레코드로 나눠 떨어지지 않는다
  CHECK(same_after(frame_of(odd)));
  for (const auto& [encoding, bytes] : {std::pair{"rgb8", 3U}, {"bgra8", 4U}, {"mono8", 1U}, {"16UC1", 2U}, {"mono16", 2U}, {"32FC1", 4U}, {"64FC1", 8U}, {"what", 5U}})
    for (const std::uint32_t width : {101U, 640U}) {
      CHECK(same_after(frame_of(image_of(encoding, width, 37, width * bytes))));
      CHECK(same_after(frame_of(image_of(encoding, width, 37, width * bytes + 3))));  // 줄 끝의 남는 바이트
    }
  // 앞손질이 실제로 돈다: 매끄러운 16 비트 값은 그냥 누르는 것보다 훨씬 작다
  Image depth = image_of("16UC1", 640, 360, 1280);
  for (std::size_t i = 0; i < depth.data.size() / 2; ++i) {
    const auto value = static_cast<std::uint16_t>(500 + i / 3 + (random_word() >> 31));
    depth.data[2 * i] = static_cast<std::uint8_t>(value), depth.data[2 * i + 1] = static_cast<std::uint8_t>(value >> 8);
  }
  const auto arranged = frame_of(depth), plain = std::make_shared<const Frame>(Frame{kFramePeerTopic, "topic", Kind::String, arranged->payload});
  CHECK(same_after(arranged) && pack_frame(arranged, 1, 1024)->payload.size() * 2 < pack_frame(plain, 1, 1024)->payload.size());
}

SRF_TEST(pack_leaves_what_is_already_packed) {
  auto jpeg = image_of("jpeg", 640, 360, 0);
  jpeg.data.assign(50000, 1);  // 누르면 줄어들 바이트여도 해 보지 않는다
  CHECK(!same_after(frame_of(jpeg)));
  jpeg.encoding = "png";
  CHECK(!same_after(frame_of(jpeg)));
  // 깊이는 App 사이에서 두 번 눌리지 않는다. 브라우저 · bag 으로는 zlib 그대로
  const auto depth = image_of("16UC1", 64, 64, 128);
  const auto* codec = find_topic_type(Kind::Image);
  for (const bool deflate : {true, false}) {
    RpcWriter writer;
    writer.deflate_depth = deflate;
    codec->encode(writer, &depth);
    const std::string bytes(writer.data.begin(), writer.data.end());
    CHECK_EQ(deflate, bytes.find("16UC1;zlib") != std::string::npos);
  }
}

SRF_TEST(unpack_refuses_broken_and_hostile_frames) {
  for (const auto& frame : {frame_of(cloud_of(300, 16)), frame_of(image_of("16UC1", 50, 40, 100)), frame_of(String{std::string(2000, 'b')})}) {
    const auto packed = pack_frame(frame, 1, 1024);
    CHECK(packed != frame);
    for (std::size_t size = 0; size < packed->payload.size(); ++size) {  // 잘린 것
      Frame cut = *packed;
      cut.payload.resize(size);
      CHECK(!unpack_frame(cut));
    }
    for (std::size_t at = kQosHeaderSize; at < packed->payload.size(); ++at)  // 비트 하나가 바뀐 것: 거절하거나, 뜻이 없는 비트라 같은 본문이거나
      for (int bit = 0; bit < 8; ++bit) {
        Frame bad = *packed;
        bad.payload[at] = static_cast<std::uint8_t>(bad.payload[at] ^ (1 << bit));
        const auto got = unpack_frame(bad);
        CHECK(!got || got->payload == frame->payload);
      }
    Frame longer = *packed;
    longer.payload.push_back(0);
    CHECK(!unpack_frame(longer));
    CHECK(!unpack_frame(*frame));
  }
  // 앞손질 값을 지어낸 것
  const auto packed = pack_frame(frame_of(cloud_of(300, 16)), 1, 1024);
  CHECK_EQ(3, static_cast<int>(packed->payload[kQosHeaderSize]));
  const auto with = [&](std::size_t option, std::uint32_t value) {
    Frame bad = *packed;
    std::memcpy(&bad.payload[kQosHeaderSize + 1 + option * 5 + 1], &value, 4);
    return unpack_frame(bad).has_value();
  };
  CHECK(with(1, 16) && with(2, 4));
  for (const std::uint32_t bad : {0U, 1U, 5000U, 0x7fffffffU, 0xffffffffU}) CHECK(!with(0, bad));
  for (const std::uint32_t bad : {0U, 3U, 8U, 15U, 32U, 1025U, 0x80000000U, 0xffffffffU}) CHECK(!with(1, bad));
  for (const std::uint32_t bad : {0U, 1U, 2U, 3U, 5U, 8U, 0xffffffffU}) CHECK(!with(2, bad));
  // 원래 크기를 크게 말하는 zstd 프레임 (4 GB): 메모리를 잡기 전에 거절한다
  Frame bomb{kFramePeerTopicPacked, "topic", Kind::String, std::vector<std::uint8_t>(kQosHeaderSize, 0)};
  for (const int byte : {0, 0x28, 0xb5, 0x2f, 0xfd, 0xa0, 0xff, 0xff, 0xff, 0xff, 0x01, 0x00, 0x00}) bomb.payload.push_back(static_cast<std::uint8_t>(byte));
  CHECK(!unpack_frame(bomb));
}

// 로봇 → 가운데 App → viz 셋 (압축을 쓰는 것 · 끈 것 · 가운데 App 자신). 깨진 프레임은 그것만 버린다
SRF_TEST(packed_topics_pass_a_relay_and_a_broken_one_breaks_nothing) {
  // 콜백이 쓰는 것은 App 보다 먼저: 닫히는 동안에도 콜백이 돈다
  const auto cloud = cloud_of(20000, 16);
  const auto depth = image_of("16UC1", 320, 240, 640);
  std::atomic<int> clouds[3]{}, depths[3]{}, wrong{0};
  auto options = app("hub");
  options.network.relay.enabled = true;
  Context hub(options);
  const int at = hub.peer_network()->port();
  Context robot(app("robot", at)), viz(app("viz", at)), plain(app("plain", at, 0));
  std::vector<srf_engine::Subscription<PointCloud2>> points;
  std::vector<srf_engine::Subscription<Image>> images;
  Context* const receivers[] = {&viz, &plain, &hub};
  for (int i = 0; i < 3; ++i) {
    points.push_back(receivers[i]->topics().subscribe<PointCloud2>("points", [&, i](const PointCloud2& got) { ++(got.data == cloud.data && got.point_step == 16 ? clouds[i] : wrong); }));
    images.push_back(receivers[i]->topics().subscribe<Image>("depth", [&, i](const Image& got) { ++(got.data == depth.data && got.encoding == "16UC1" ? depths[i] : wrong); }));
  }
  const auto flows = [&] {
    for (int i = 0; i < 3; ++i) clouds[i] = depths[i] = 0;
    return eventually([&] {
      robot.topics().publish("points", cloud, srf_engine::QOS_SENSOR_DATA);
      robot.topics().publish("depth", depth, srf_engine::QOS_SENSOR_DATA);
      for (int i = 0; i < 3; ++i)
        if (clouds[i] < 3 || depths[i] < 3) return false;
      return true;
    });
  };
  CHECK(flows());
  // 손으로 붙어 깨진 압축 프레임을 보내는 App
  const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
  sockaddr_in to{};
  to.sin_family = AF_INET, to.sin_port = htons(static_cast<std::uint16_t>(at)), to.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  CHECK(::connect(fd, reinterpret_cast<sockaddr*>(&to), sizeof(to)) == 0);
  const std::string hello = "srf\nversion=" + std::to_string(kPeerProtocolVersion) + "\nauth=0\nname=broken\nid=77\npack=zstd";
  CHECK(write_frames(fd, {std::make_shared<const Frame>(Frame{kFramePeerControl, "__hello", Kind::String, {hello.begin(), hello.end()}})}));
  Frame bad = *pack_frame(frame_of(cloud), 1, 1024);
  bad.topic = "points";
  for (std::uint32_t seq = 1; seq < 20; ++seq) {
    RpcWriter head;
    head.u16(1), head.u8(0), head.u64(77), head.u32(seq), head.f64(0), head.f64(0), head.f64(0);
    std::copy(head.data.begin(), head.data.end(), bad.payload.begin());
    bad.payload[bad.payload.size() - 1 - seq * 40] ^= 0x55;
    CHECK(write_frames(fd, {std::make_shared<const Frame>(bad)}));
  }
  std::this_thread::sleep_for(300ms);
  CHECK(hub.peer_network()->peers().size() == 4 && viz.peer_network()->peers().size() == 1 && plain.peer_network()->peers().size() == 1);
  CHECK(flows());
  CHECK_EQ(0, wrong.load());
  ::close(fd);
}

SRF_TEST(pack_body_restores_and_refuses) {
  std::vector<std::uint8_t> small(1023, 1), noise(5000), body(1 << 20, 3);
  for (auto& byte : noise) byte = static_cast<std::uint8_t>(random_word() >> 24);
  for (auto* same : {&small, &noise}) {  // 작은 것 · 작아지지 않는 것은 그대로
    const auto before = *same;
    CHECK(!pack_body(*same, 1, 1024) && *same == before);
  }
  // 큰 것은 가운데를 맛본다: 거의 줄지 않을 것 (앞뒤만 비어 있는 잡음) 은 그대로
  std::vector<std::uint8_t> file(4 << 20, 0);
  for (std::size_t i = 1 << 16; i < file.size() - (1 << 16); ++i) file[i] = static_cast<std::uint8_t>(random_word() >> 24);
  CHECK(!pack_body(file, 1, 1024));
  auto off = body;
  CHECK(!pack_body(off, 0, 1024));
  auto packed = body;
  CHECK(pack_body(packed, 1, 1024) && packed.size() < 1000);
  auto back = packed;
  CHECK(unpack_body(back, body.size()) && back == body);
  auto large = packed;
  CHECK(!unpack_body(large, body.size() - 1) && large == packed);  // 작은 압축본이 크게 풀리는 것
  for (std::size_t size = 0; size < packed.size(); ++size) {
    std::vector<std::uint8_t> cut(packed.begin(), packed.begin() + static_cast<std::ptrdiff_t>(size));
    CHECK(!unpack_body(cut, kMaxMessage));
  }
  for (std::size_t at = 0; at < packed.size(); ++at) {
    auto bad = packed;
    bad[at] ^= 0x10;
    CHECK(!unpack_body(bad, body.size()) || bad == body);
  }
}

// 부르는 App → 가운데 App → 로봇. 가운데 App 의 상한이 본문보다 작다: 눌린 채로만, 풀지 않아야만 지나간다
SRF_TEST(packed_services_pass_a_relay_unopened) {
  const std::string big(1 << 20, 'z');
  for (const bool sealed : {false, true})
    for (const int level : {1, 0}) {  // 0: 압축을 끈 App 에게는 가운데 App 이 풀어서 준다 (그때는 상한도 넉넉히)
      auto robot_side = app("robot");
      robot_side.network.secret_key = secret_key("robot");
      robot_side.network.security = sealed;
      if (sealed) robot_side.network.clients = {{{"/.*/"}, {public_key("viz"), public_key("hub")}}};
      Context robot(robot_side);
      std::atomic<int> right{0};
      auto echo = robot.services().create_service<String, String>("echo", [&](const String& got) { right += got.data == big; return got; });
      auto middle = app("hub");
      middle.network.relay.enabled = true;
      if (level > 0) middle.network.max_message_size = 100'000;
      middle.network.security = sealed;
      if (sealed) middle.network.add_client("viz", public_key("viz"));
      middle.network.secret_key = secret_key("hub");
      middle.network.add_server("127.0.0.1", robot.peer_network()->port(), sealed ? public_key("robot") : "");
      Context hub(middle);
      auto side = app("viz", hub.peer_network()->port(), level);
      side.network.security = sealed;
      if (sealed) side.network.secret_key = secret_key("viz"), side.network.servers.at(0).public_key = public_key("hub"), side.network.add_app("robot", public_key("robot"));
      Context viz(side);
      std::string why;
      CHECK(eventually([&] {
        try {
          return viz.services().call<String, String>("echo", String{big}).data == big;
        } catch (const std::exception& error) {
          why = error.what();
          return false;
        }
      }));
      if (right == 0) std::puts(why.c_str());
      CHECK(right > 0);
    }
  // 상한은 푼 크기로: 눌러서 작아져도 넘으면 부른 쪽이 까닭을 안다
  auto limited = app("robot");
  limited.network.max_message_size = big.size();
  Context robot(limited);
  auto get = robot.services().create_service<String, String>("get", [&](const String&) { return String{big + big}; });
  Context viz(app("viz", robot.peer_network()->port()));
  std::string why;
  const auto fails = [&](const std::string& request) {
    return eventually([&] {
      try {
        (void)viz.services().call<String, String>("get", String{request});
        return false;
      } catch (const std::exception& error) {
        why = error.what();
        return why.find("max_message_size") != std::string::npos;
      }
    });
  };
  CHECK(fails(""));         // 답이 크다
  CHECK(fails(big + big));  // 요청이 크다: 받는 쪽이 풀지 않고 거절한다
  // 작게 눌려 온 답이 부른 쪽의 상한보다 크게 풀린다: 부른 쪽이 풀지 않고 바로 까닭을 말한다
  for (const bool keyed : {false, true}) {
    auto open = app("robot");
    if (keyed) open.network.security = true, open.network.secret_key = secret_key("robot"), open.network.add_client("/.*/", public_key("viz"));
    Context sender(open);
    auto large = sender.services().create_service<String, String>("get", [&](const String& got) { return got.data.empty() ? String{big} : got; });
    auto narrow = app("viz");
    narrow.network.max_message_size = 100'000;
    narrow.network.security = keyed;
    narrow.network.secret_key = secret_key("viz");
    narrow.network.add_server("127.0.0.1", sender.peer_network()->port(), keyed ? public_key("robot") : "");
    Context caller(narrow);
    CHECK(eventually([&] { try { return caller.services().call<String, String>("get", String{"x"}).data == "x"; } catch (const std::exception&) { return false; } }));
    const auto start = std::chrono::steady_clock::now();
    why.clear();
    try { (void)caller.services().call<String, String>("get", String{}); } catch (const std::exception& error) { why = error.what(); }
    CHECK(why.find("max_message_size") != std::string::npos);
    CHECK(std::chrono::steady_clock::now() - start < 2s);  // 시간이 다 되어 끝난 것이 아니다
  }
}

// App 이 뜨며 토픽 100 개를 한꺼번에 처음 낸다: 이웃 셋이 저마다 알림을 몇 번, 몇 바이트 받나
SRF_TEST(new_topics_are_told_together_and_soon) {
  Context robot(app("robot"));
  sockaddr_in to{};
  to.sin_family = AF_INET, to.sin_port = htons(static_cast<std::uint16_t>(robot.peer_network()->port())), to.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  std::vector<int> fds;
  for (int i = 0; i < 3; ++i) {
    const int fd = fds.emplace_back(::socket(AF_INET, SOCK_STREAM, 0));
    const timeval timeout{3, 0};
    ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    CHECK(::connect(fd, reinterpret_cast<sockaddr*>(&to), sizeof(to)) == 0);
    const std::string hello = "srf\nversion=" + std::to_string(kPeerProtocolVersion) + "\nauth=0\nname=raw" + std::to_string(i) + "\nid=" + std::to_string(70 + i) + "\npack=none";
    CHECK(write_frames(fd, {std::make_shared<const Frame>(Frame{kFramePeerControl, "__hello", Kind::String, {hello.begin(), hello.end()}})}));
  }
  CHECK(eventually([&] { return robot.peer_network()->peers().size() == 3; }));
  const auto start = std::chrono::steady_clock::now();
  const auto since = [&] { return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count(); };
  for (int i = 0; i < 100; ++i) robot.topics().publish("robot/sensor/topic_" + std::to_string(i), String{"x"});
  for (const int fd : fds) {
    srf_engine::net::FrameReader reader(fd);
    std::set<std::string> names;
    int told = 0;
    std::size_t bytes = 0;
    double last = 0;
    Frame got;
    while (names.size() < 100 && reader.read(got)) {
      if (got.topic != "__discover") continue;
      const std::string text(got.payload.begin(), got.payload.end());
      const std::size_t before = names.size();
      for (std::size_t at = text.find("robot/sensor/"); at != std::string::npos; at = text.find("robot/sensor/", at + 1)) names.insert(text.substr(at, text.find('\t', at) - at));
      if (names.size() > before) ++told, bytes += text.size(), last = since();
    }
    std::printf("    100 new topics: told %d times, %zu bytes, all within %.0f ms\n", told, bytes, last);
    CHECK_EQ(std::size_t{100}, names.size());
    CHECK(told <= 3);
    CHECK(last < 500);  // 알리지 않으면 다음 2 초 박자까지 기다린다
    ::close(fd);
  }
}
