#include <cassert>
#include <cstring>
#include <iostream>
#include <iterator>
#include <vector>
#include "fresh_capture.h"
struct Frame {
  struct { int64_t tv_sec, tv_usec; } timestamp;
  size_t width, height;
  int format;
  const uint8_t* buf;
  size_t len;
};
// Selector-only fixture. The Python driver also supplies encoded JPEGs.
static std::vector<uint8_t> envelope(size_t scanBytes = 450) {
  // 20x15 MCUs, six blocks each, two bits per block minimum.
  std::vector<uint8_t> image = {0xff,0xd8,0xff,0xc0,0,17,8,0,240,1,64,3,1,0x22,0,2,0x11,1,3,0x11,1};
  image.insert(image.end(), {0xff,0xdb,0,67});
  image.resize(image.size() + 65);
  image.insert(image.end(), {0xff,0xc4,0,20});
  image.resize(image.size() + 18);
  image.insert(image.end(), {0xff,0xda,0,12,3,1,0,2,17,3,17,0,63,0});
  if (scanBytes) {
    image.insert(image.end(), {0xff,0});
    image.insert(image.end(), scanBytes-1, 0x10);
  }
  image.insert(image.end(), {0xff,0xd9});
  return image;
}
static Frame frame(int64_t us) {
  static const auto image = envelope();
  return {{us/1000000, us%1000000},320,240,4,image.data(),image.size()};
}
const char* boot = "0123456789abcdef0123456789abcdef";
struct Fixture {
  int64_t now = 1000000, step = 10000;
  bool connected = true, disconnectOnGet = false;
  unsigned gets = 0;
  int64_t checkDelay = 0;
  unsigned clockCalls = 0;
  camera_fresh::JpegProfile profile = {320,240,4};
  std::vector<Frame*> frames, returned;
  camera_fresh::Result result;
  Frame* run(int64_t requested = 1000000, const char* id = boot) {
    return camera_fresh::acquire<Frame>(id, requested, result, profile,
      [&]() { now += step; if (disconnectOnGet) connected = false;
              return gets < frames.size() ? frames[gets++] : (++gets, nullptr); },
      [&](Frame* f) { returned.push_back(f); }, [&]() { if (++clockCalls == 3) now += checkDelay; return now; },
      [&]() { return connected; }, [&]() { now += 1000; });
  }
};
static void reject(Frame bad) {
  auto replacement = frame(1010000);
  Fixture f; f.frames = {&bad,&replacement};
  assert(!f.run() && f.gets == 1 && f.returned.size() == 1 && f.returned[0] == &bad);
  assert(f.result.discarded == 1 && !strcmp(f.result.error, "fresh_invalid_jpeg"));
}
int main(int argc, char** argv) {
  assert(argc == 2);
  const std::string name = argv[1];
  if (name == "request_mode") {
    using camera_fresh::Mode;
    assert(camera_fresh::mode(0, nullptr) == Mode::Legacy);
    assert(camera_fresh::mode(1, "1") == Mode::Fresh);
    assert(camera_fresh::mode(2, "1") == Mode::Invalid);
    for (const char* value : {"0", "", "true", "01", " 1", "1 "})
      assert(camera_fresh::mode(1, value) == Mode::Invalid);
  } else if (name == "old_then_new") {
    auto old = frame(900000), fresh = frame(1010000);
    old.buf = nullptr;
    Fixture f; f.frames = {&old,&fresh};
    assert(f.run() == &fresh && f.gets == 2 && f.returned.size() == 1 && f.returned[0] == &old);
    assert(f.result.discarded == 1 && f.result.error == nullptr);
  } else if (name == "invalid_jpeg") {
    auto bad = frame(1000001);
    bad.buf = nullptr; reject(bad);
    bad = frame(1000001); bad.format = 1; reject(bad);
    bad = frame(1000001); bad.width = 640; reject(bad);
    bad = frame(1000001); bad.height = 480; reject(bad);
    auto image = envelope();
    bad = frame(1000001); bad.buf = image.data();
    for (size_t i = 0; i < image.size(); ++i) { bad.len = i; reject(bad); }
    bad.len = image.size();
    for (size_t i : {0,1,2,3,4,5,6,8,9,11,13,22,91,113,116,127}) {
      image.at(i) ^= 0xff; reject(bad); image.at(i) ^= 0xff;
    }
    image[5] = 0; reject(bad);
    for (size_t count : {0,1,449}) {
      image = envelope(count);
      bad.buf = image.data(); bad.len = image.size(); reject(bad);
    }
    const auto extra = envelope();
    image.insert(image.end(), extra.begin(), extra.end());
    bad.buf = image.data(); bad.len = image.size(); reject(bad);
  } else if (name == "jpeg_restart") {
    auto image = envelope(0);
    image.insert(image.end()-2, {0xff,0xd0});
    auto candidate = frame(1000001);
    auto bind = [&]() { candidate.buf = image.data(); candidate.len = image.size(); };
    bind(); reject(candidate);
    image.insert(image.begin()+2, {0xff,0xdd,0,4,0,1});
    bind(); reject(candidate);
    image.insert(image.end()-4, 448, 0x10);
    bind(); reject(candidate);
    image.insert(image.end()-2, 0x10);
    bind(); reject(candidate); // restart marker does not add entropy
    image.insert(image.end()-2, 0x10);
    bind();
    Fixture f; f.frames = {&candidate};
    assert(f.run() == &candidate);
    image[image.size()-5] = 0xd1;
    reject(candidate);
  } else if (name == "jpeg") {
    std::vector<uint8_t> image((std::istreambuf_iterator<char>(std::cin)), {});
    Fixture f;
    auto candidate = frame(1000001);
    if (image.empty()) return 1;
    if (image[0] == 1) f.profile = {640,480,4};
    else if (image[0] == 2) f.profile = {800,600,4};
    candidate.width = f.profile.width; candidate.height = f.profile.height;
    candidate.buf = image.data()+1; candidate.len = image.size()-1;
    f.frames = {&candidate};
    return f.run() == &candidate ? 0 : 1;
  } else if (name == "post_validation_clock") {
    for (int64_t delay : {190000LL, -1LL}) {
      auto candidate = frame(1000001); Fixture f; f.checkDelay = delay; f.frames = {&candidate};
      assert(!f.run() && f.gets == 1 && f.returned.size() == 1 && f.returned[0] == &candidate);
      assert(!strcmp(f.result.error, delay < 0 ? "fresh_invalid_clock" : "fresh_budget_exceeded"));
    }
  } else if (name == "equal_repeated_limit") {
    auto equal = frame(1000000); Fixture f; f.frames = {&equal,&equal,&equal,&equal};
    assert(!f.run() && f.gets == 4 && f.returned.size() == 4);
    assert(!strcmp(f.result.error, "fresh_frame_limit"));
  } else if (name == "null") {
    Fixture f; assert(!f.run() && f.gets == 1 && f.returned.empty());
    assert(!strcmp(f.result.error, "fresh_capture_failed"));
  } else if (name == "invalid_timestamp") {
    for (int64_t stamp : {0LL, 9000000LL, -1LL}) {
      auto bad = frame(stamp); Fixture f; f.frames = {&bad};
      assert(!f.run() && f.returned.size() == 1);
      assert(!strcmp(f.result.error, "fresh_invalid_timestamp"));
    }
  } else if (name == "deadline") {
    Fixture expired; expired.now = 1200000;
    assert(!expired.run() && expired.gets == 0);
    for (int64_t delay : {200000LL, 4000000LL}) {
      auto candidate = frame(1000001); Fixture f; f.step = delay; f.frames = {&candidate};
      assert(!f.run() && f.gets == 1 && f.returned.size() == 1);
      assert(!strcmp(f.result.error, "fresh_budget_exceeded"));
    }
    auto old = frame(900000); Fixture f; f.step = 199999; f.frames = {&old};
    assert(!f.run() && f.gets == 1 && f.returned.size() == 1);
  } else if (name == "clock") {
    Fixture before; before.now = 999999; assert(!before.run() && before.gets == 0);
    auto candidate = frame(900000); Fixture f; f.step = -1; f.frames = {&candidate};
    assert(!f.run() && f.returned.size() == 1);
    assert(!strcmp(f.result.error, "fresh_invalid_clock"));
  } else if (name == "disconnect") {
    Fixture before; before.connected = false; assert(!before.run() && before.gets == 0);
    auto candidate = frame(1000001); Fixture f; f.frames = {&candidate}; f.disconnectOnGet = true;
    assert(!f.run() && f.returned.size() == 1);
    assert(!strcmp(f.result.error, "fresh_client_disconnected"));
  } else if (name == "boot_and_headers") {
    auto candidate = frame(1000001); Fixture bad; bad.frames = {&candidate};
    assert(!bad.run(1000000, "bad") && bad.returned.size() == 1);
    char tiny[8], out[192];
    assert(camera_fresh::headers(1000000,0,tiny,sizeof(tiny)) == 0 && tiny[0] == 0);
    assert(camera_fresh::headers(1000000,4,out,sizeof(out)) == 0);
    assert(camera_fresh::headers(0,0,out,sizeof(out)) == 0);
    assert(camera_fresh::headers(1000000,1,out,sizeof(out)) > 0);
    assert(strstr(out,"after_request\r\n"));
    char source[512];
    camera_source::headers(camera_source::identify(boot,1,1,1010000),source,sizeof(source));
    std::cout << source << out;
  } else { assert(false); }
}
