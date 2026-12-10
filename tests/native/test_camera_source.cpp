#include <cassert>
#include <cstring>
#include <iostream>
#include <limits>
#include <string>
#include "source_frame_metadata.h"
#include "bounded_response_write.h"
#include "wired_capture.h"

void testBoundedResponseWriter() {
  using camera_http::SendResult;
  const uint8_t payload[] = {1, 2, 3, 4, 5};
  uint32_t now = 100;
  auto clock = [&]() { return now; };
  auto pause = [&]() { ++now; };
  size_t written = 0;
  unsigned calls = 0;
  assert(camera_http::writeBounded(payload, sizeof(payload), 3, now, 5, written,
      [&](const uint8_t* data, size_t count) -> SendResult {
        ++calls;
        assert(data == payload + written && count <= 3);
        if (calls == 1) return {0, true};
        return {count > 2 ? size_t{2} : count, false};
      }, clock, pause));
  assert(written == sizeof(payload) && calls == 4 && now == 101);

  // Header may have consumed almost the whole response deadline, even across
  // the millisecond counter wrap. A blocked body must get only what remains.
  const uint32_t responseStart = std::numeric_limits<uint32_t>::max() - 2;
  now = 0;
  calls = 0;
  assert(!camera_http::writeBounded(payload, sizeof(payload), 3, responseStart, 5, written,
      [&](const uint8_t*, size_t) -> SendResult { ++calls; return {0, true}; }, clock, pause));
  assert(written == 0 && calls == 2 && now == 2);

  calls = 0;
  assert(!camera_http::writeBounded(payload, sizeof(payload), 3, now, 5, written,
      [&](const uint8_t*, size_t) -> SendResult {
        return ++calls == 1 ? SendResult{2, false} : SendResult{0, false};
      }, clock, pause));
  assert(written == 2 && calls == 2);
}

void testWiredRequests() {
  using namespace camera_wired;
  const std::string nonce = "fedcba9876543210fedcba9876543210";
  const std::string boot = "0123456789abcdef0123456789abcdef";
  const std::string query = "MB1 C " + nonce + " " + boot;
  Input input;
  Request request;
  auto line = [&](const std::string& text, uint32_t now) {
    for (char byte : text) assert(!input.feed(byte, now, request));
    return input.feed('\n', now, request);
  };
  assert(line("MB1 I "+boot, 0));
  assert(request.operation == Operation::Identify && request.nonce == boot);
  assert(line(query, 1));
  assert(request.operation == Operation::Capture && request.expectedBoot == boot && request.nonce == nonce);
  assert(line("MB1 Z "+nonce, 6) && request.operation == Operation::Invalid);
  assert(line("MB1 C "+nonce+" A", 7) && request.operation == Operation::Invalid);
  assert(!line(query+"0", 8));
  assert(!line("MB1 I "+std::string(32,'A'), 9));
  assert(!line(std::string(1000,'x')+query, 10));
  assert(!line(query.substr(0,10)+std::string(1,0)+query.substr(11), 11));
  assert(!line(query+"\r", 12));

  assert(!input.feed('M', UINT32_MAX-10, request));
  assert(!line(query.substr(1), 260));
  assert(line(query, 261));

  RequestHistory history;
  const std::string identify = "MB1 I "+nonce;
  const std::string first = "MB1 C 00000000000000010000000000000001 "+boot;
  const std::string second = "MB1 C 00000000000000010000000000000002 "+boot;
  auto admit = [&](const std::string& text) {
    assert(line(text, 300));
    return history.admit(request, boot.c_str());
  };
  assert(!strcmp(admit(first),"session_mismatch"));
  assert(!admit(identify) && history.epoch == 1);
  assert(!strcmp(admit("MB1 C 00000000000000010000000000000000 "+boot),"invalid_sequence"));
  assert(!strcmp(admit(second),"invalid_sequence"));
  assert(!strcmp(admit("MB1 C 00000000000000010000000000000001 "+nonce),"boot_mismatch"));
  assert(!admit(first));
  assert(!strcmp(admit(first),"invalid_sequence"));  // Even if image acquisition failed.
  assert(!admit(second));
  assert(!strcmp(admit(first),"invalid_sequence"));
  assert(!admit(identify) && history.epoch == 2);    // Replaying an I cannot revive the first session.
  assert(!strcmp(admit(first),"session_mismatch"));
  assert(!admit("MB1 C 00000000000000020000000000000001 "+boot));
  assert(!admit("MB1 C 0000000000000002ffffffffffffffff "+boot));
  assert(!strcmp(admit("MB1 C 00000000000000020000000000000002 "+boot),"invalid_sequence"));
  history.epoch = UINT64_MAX;
  assert(!strcmp(admit(identify),"epoch_exhausted") && history.epoch == UINT64_MAX);
}

void testWiredFrame(bool emit) {
  using namespace camera_wired;
  const char* nonce = "fedcba9876543210fedcba9876543210";
  const char* boot = "0123456789abcdef0123456789abcdef";
  const uint8_t jpeg[] = {0xff,0xd8,0,0x0a,0xff,0,0xff,0xd9};
  const auto source = camera_source::identify(boot,12,345,13000000);
  char header[192];
  assert(!frameHeader(header,1,nonce,12000000,source,2,jpeg,sizeof(jpeg)));
  assert(!frameHeader(header,sizeof(header),nonce,source.capturedUs,source,2,jpeg,sizeof(jpeg)));
  assert(!frameHeader(header,sizeof(header),nonce,12000000,source,4,jpeg,sizeof(jpeg)));
  assert(!frameHeader(header,sizeof(header),nonce,12000000,source,0,jpeg+1,sizeof(jpeg)-1));
  assert(!frameHeader(header,sizeof(header),nonce,12000000,source,0,jpeg,sizeof(jpeg)-1));
  assert(!frameHeader(header,sizeof(header),nonce,12000000,source,0,jpeg,MAX_JPEG_BYTES+1));
  const auto n = frameHeader(header,sizeof(header),nonce,12000000,source,2,jpeg,sizeof(jpeg));
  assert(n && n == strlen(header) && header[n-1] == '\n');
  if (emit) {
    std::cout.write(header,n);
    std::cout.write(reinterpret_cast<const char*>(jpeg),sizeof(jpeg));
  }
}

int main(int argc, char** argv) {
  testBoundedResponseWriter();
  testWiredRequests();
  testWiredFrame(argc > 1 && !strcmp(argv[1], "wired"));
  const char* boot = "0123456789abcdef0123456789abcdef";
  const auto first = camera_source::identify(boot, 12, 345, 13000000);
  assert(first.valid && first.capturedUs == 12000345 && first.sourceAgeUs == 999655);
  const auto repeated = camera_source::identify(boot, 12, 345, 14000000);
  assert(repeated.valid && !strcmp(first.frameId, repeated.frameId));
  assert(repeated.sourceAgeUs == first.sourceAgeUs + 1000000);
  const auto next = camera_source::identify(boot, 12, 346, 13000000);
  assert(next.valid && strcmp(next.frameId, first.frameId));
  const auto rebooted = camera_source::identify("abcdef0123456789abcdef0123456789", 12, 345, 13000000);
  assert(rebooted.valid && strcmp(first.frameId, rebooted.frameId));
  assert(!camera_source::identify(boot, -1, 0, 10).valid);
  assert(!camera_source::identify(boot, 0, 0, 10).valid);
  assert(!camera_source::identify(boot, 0, 11, 10).valid);
  assert(!camera_source::identify(boot, 0, -1, 10).valid);
  assert(!camera_source::identify(boot, 0, 1000000, 2000000).valid);
  assert(!camera_source::identify(boot, std::numeric_limits<int64_t>::max(), 0, 2000000).valid);
  assert(!camera_source::identify("bad\r\nid", 1, 0, 2000000).valid);
  assert(!camera_source::identify(nullptr, 1, 0, 2000000).valid);
  char tiny[8];
  assert(camera_source::headers(first, tiny, sizeof(tiny)) == 0 && tiny[0] == 0);
  char out[512];
  const size_t size = camera_source::headers(first, out, sizeof(out));
  assert(size == strlen(out) && size > 0);
  assert(strstr(out, "X-MotionBrain-Captured-Us: 12000345\r\n"));
  assert(strstr(out, "first_dma_buffer\r\n"));
  if (argc > 1 && !strcmp(argv[1], "headers")) std::cout << out;
}
