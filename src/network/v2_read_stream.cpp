#if MOTIONBRAIN_V2_READ_STREAM
#if !MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2 || MOTIONBRAIN_MANUAL_ONLY
#error "V2 read stream requires the V2 action executor"
#endif

#include "v2_read_stream.h"
#include <lwip/sockets.h>

namespace v2_read {
namespace {
Channel channel;
String snapshot;

struct Peer {
  int fd;
  uint32_t now() const { return millis(); }
  void yieldTick() const { vTaskDelay(1); }
  int read(char* buffer, size_t size, uint32_t budget) const {
    fd_set ready;
    FD_ZERO(&ready);
    FD_SET(fd, &ready);
    timeval timeout{};
    timeout.tv_sec = budget / 1000;
    timeout.tv_usec = (budget % 1000) * 1000;
    if (select(fd + 1, &ready, nullptr, nullptr, &timeout) != 1) return -1;
    return recv(fd, buffer, size, MSG_DONTWAIT);
  }
  int writeOnce(const char* buffer, size_t size) const {
    return send(fd, buffer, size, MSG_DONTWAIT);
  }
};

// Socket operations including close() can block in lwIP. Keep them entirely
// off the Arduino loop. Only the loop may touch the action executor.
void listenTask(void*) {
  const int listener = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(8082);
  addr.sin_addr.s_addr = htonl(INADDR_ANY);
  if (listener >= 0 && !bind(listener, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) &&
      !listen(listener, 1)) {
    for (;;) {
      Peer peer{nextClient([listener] { return accept(listener, nullptr, nullptr); },
                           [] { vTaskDelay(pdMS_TO_TICKS(25)); })};
      if (peer.fd < 0) break;
      const int enabled = 1;
      if (!setsockopt(peer.fd, IPPROTO_TCP, TCP_NODELAY, &enabled, sizeof(enabled)))
        channel.serve(peer);
      close(peer.fd);
      vTaskDelay(1);
    }
  }
  if (listener >= 0) close(listener);
  vTaskDelete(nullptr);
}
}  // namespace

void begin() {
  if (snapshot.reserve(MAX_REPLY))
    xTaskCreatePinnedToCore(listenTask, "v2_read", 4096, nullptr, 1, nullptr, 0);
}

void poll() { channel.poll(snapshot); }

}  // namespace v2_read
#endif
