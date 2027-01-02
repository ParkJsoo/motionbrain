#pragma once

#include <atomic>
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include "control/bounded_action_service.h"

namespace v2_read {

// One request at a time. Like GET /actions, this socket has no write routes,
// token, or access to WebServer's client. "-" selects the status snapshot.
// MBR1 <connection nonce> <1-based sequence> <boot> <command ID> LF
// MBR1 <connection nonce> <same sequence> <GET JSON> LF
constexpr uint32_t FRAME_MS = 160;
constexpr uint32_t IDLE_MS = 10000;
constexpr size_t MAX_REPLY = 1024;  // Both current GET bodies fit in one TCP segment.

// A handshake can disappear or the socket pool can be temporarily exhausted.
// Wait for a new peer only. This path never replays a request or response.
template<class Accept, class Pause>
int nextClient(Accept take, Pause pause) {
  for (;;) {
    const int fd = take();
    if (fd >= 0) return fd;
    const int error = errno;
    if (error != EINTR && error != EAGAIN && error != EWOULDBLOCK &&
        error != ECONNABORTED && error != ECONNRESET && error != ETIMEDOUT &&
        error != ENOBUFS && error != ENOMEM && error != EMFILE && error != ENFILE)
      return -1;
    pause();
  }
}

class Channel {
public:
  // Network task only. Any framing, identity, timeout or transport failure
  // ends this connection. No partial write is replayed.
  template<class Socket>
  void serve(Socket& peer) {
    char nonce[33]{};
    for (uint32_t sequence = 1; sequence; ++sequence) {
      if (pending_.load()) return;  // Previous abandoned request still owned by loop.
      uint32_t start = peer.now();
      if (!receive(peer, start) || !parse(nonce, sequence)) return;
      pending_.store(true);
      while (pending_.load()) {
        if (peer.now() - start >= FRAME_MS) return;
        peer.yieldTick();
      }
      if (peer.now() - start >= FRAME_MS || !length_ ||
          peer.writeOnce(response_, length_) != static_cast<int>(length_)) return;
    }
  }

  // Control loop only, after HTTP handling and safety tick. The atomic flag
  // transfers exclusive buffer ownership; network timeouts never revoke it.
  // No socket calls, waiting, lease renewal or command dispatch here.
  void poll(String& json) {
    if (!pending_.load()) return;
    length_ = 0;
    const auto* core = BoundedActions::executor();
    if (core && !strcmp(core->bootId(), bootId_)) {
      const char* prefix = request_;  // Validated prefix, including trailing space.
      json = prefix;
      if (!strcmp(id_, "-")) {
        BoundedActions::appendStatusJson(json);
      } else {
        const auto result = core->find(bootId_, id_);
        if (result.code == bounded::LookupCode::Found)
          BoundedActions::appendRecordJson(json, *result.record);
      }
      const char* body = json.c_str();
      const size_t n = body ? strlen(body) : 0;
      if (n && n < sizeof(response_) && body[n - 1] == '}') {
        memcpy(response_, body, n);
        response_[n] = '\n';
        length_ = n + 1;
      }
    }
    pending_.store(false);
  }

private:
  template<class Socket>
  bool receive(Socket& peer, uint32_t& start) {
    size_t used = 0;
    while (used < sizeof(request_)) {
      const auto budget = used ? FRAME_MS : IDLE_MS;
      const uint32_t age = peer.now() - start;
      if (age >= budget) return false;
      const int n = peer.read(request_ + used, sizeof(request_) - used, budget - age);
      const uint32_t now = peer.now();
      if (n <= 0 || now - start >= budget) return false;
      if (!used) start = now;
      for (int i = 0; i < n; ++i) {
        const char c = request_[used++];
        if (c == '\n') {
          request_[used - 1] = '\0';
          return i + 1 == n;  // No extra frames in this read.
        }
        if (c < ' ' || c > '~') return false;
      }
    }
    return false;
  }

  bool parse(char (&nonce)[33], uint32_t sequence) {
    constexpr char hex[] = "0123456789abcdef";
    if (strncmp(request_, "MBR1 ", 5) || strspn(request_ + 5, hex) != 32) return false;
    if (sequence == 1) memcpy(nonce, request_ + 5, 32);
    char prefix[50];
    const int n = snprintf(prefix, sizeof(prefix), "MBR1 %s %lu ", nonce,
                           static_cast<unsigned long>(sequence));
    if (n <= 0 || n >= static_cast<int>(sizeof(prefix)) || strncmp(request_, prefix, n))
      return false;
    char* boot = request_ + n;
    if (strspn(boot, hex) != 32 || boot[32] != ' ') return false;
    id_ = boot + 33;
    const size_t size = strlen(id_);
    if (!size || size >= sizeof(bounded::Request::commandId) ||
        strspn(id_, "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789_.:-") != size)
      return false;
    memcpy(bootId_, boot, 32);
    *boot = '\0';
    return true;
  }

  std::atomic<bool> pending_{false};
  char request_[224]{};
  char bootId_[33]{};
  const char* id_ = nullptr;
  char response_[MAX_REPLY];
  size_t length_ = 0;
};

void begin();
void poll();

}  // namespace v2_read
