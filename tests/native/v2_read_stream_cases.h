#include "network/v2_read_stream.h"

namespace stream_test {

// Only network I/O and its scheduling are synthetic. Exercise the V2 executor,
// deadline, PWM log and both existing HTTP JSON serializers in the native case.
struct Peer {
  v2_read::Channel& channel;
  std::vector<std::string> input, output;
  String snapshot;
  const bounded::Record* stop = nullptr;
  bool planned = false, applied = false, shortWrite = false, stalled = false;
  uint32_t clock = UINT32_MAX - 2;
  uint32_t delayAtSecondRead = 0;
  size_t reads = 0;
  Peer(v2_read::Channel& c, std::vector<std::string> frames) : channel(c), input(frames) {}
  uint32_t now() const { return clock; }
  int read(char* buffer, size_t size, uint32_t budget) {
    assert(budget && budget <= v2_read::IDLE_MS);
    if (reads == input.size()) return 0;
    if (reads == 1) clock += delayAtSecondRead;
    const auto& frame = input[reads++];
    const size_t n = frame.size() < size ? frame.size() : size;
    memcpy(buffer, frame.data(), n);
    return static_cast<int>(n);
  }
  void yieldTick() {
    ++clock;
    if (stalled) return;
    if (stop && output.size() == 1) {
      // HTTP STOP or CANCEL wins before the pending lookup is sampled.
      applied = planned ? BoundedActions::stopTarget(*stop) : BoundedActions::cancelTarget(*stop);
      BoundedActions::tick();
      stop = nullptr;
    }
    channel.poll(snapshot);
  }
  int writeOnce(const char* buffer, size_t size) {
    output.emplace_back(buffer, shortWrite ? size - 1 : size);
    return static_cast<int>(output.back().size());
  }
};

static bool run(const bounded::Record& record, bool planned) {
  int attempts = 0, pauses = 0;
  auto acceptNext = [&] {
    if (++attempts == 3) return 20;
    errno = attempts == 1 ? ECONNABORTED : ENOBUFS;
    return -1;
  };
  assert(v2_read::nextClient(acceptNext, [&] { ++pauses; }) == 20);
  assert(attempts == 3 && pauses == 2);
  assert(v2_read::nextClient([] { errno = EBADF; return -1; }, [] { assert(false); }) == -1);

  const size_t originalWrites = writes.size();
  const std::string nonce(32, 'a'), boot = record.request.bootId;
  const std::string prefix = "MBR1 " + nonce + " ";
  const auto query = [&](const std::string& seq, const std::string& id) {
    return prefix + seq + " " + boot + " " + id + "\n";
  };
  const std::string status = query("1", "-");
  const std::string lookup = query("1", record.request.commandId);
  v2_read::Channel channel;
  String expected;
  BoundedActions::appendStatusJson(expected);
  for (auto frame : {query("01", "-"), query("0", "-"), query("2", "-"),
                     query("1", ""), query("1", "missing"), query("1", "/actions/stop"),
                     query("1", std::string(129, 'a')), query("1", std::string("id\0x", 4)),
                     prefix + "1 " + (boot[0] == 'd' ? "c" : "d") + boot.substr(1) + " -\n",
                     status + status, lookup.substr(0, lookup.size() - 1), status + "x",
                     std::string(300, 'a')}) {
    Peer bad(channel, {frame});
    channel.serve(bad);
    assert(bad.output.empty());
  }
  for (auto next : {status, query("3", "-"), "MBR1 " + std::string(32, 'c') + " 2 " + boot + " -\n"}) {
    Peer stale(channel, {status, next});
    channel.serve(stale);
    assert(stale.output.size() == 1 && stale.output[0] == prefix + "1 " + expected.c_str() + "\n");
  }
  Peer delayed(channel, {lookup.substr(0, 7), lookup.substr(7)});
  delayed.delayAtSecondRead = v2_read::FRAME_MS;
  channel.serve(delayed);
  assert(delayed.output.empty());
  Peer partial(channel, {status, query("2", "-")});
  partial.shortWrite = true;
  channel.serve(partial);
  assert(partial.output.size() == 1 && partial.reads == 1 && partial.output[0].back() == '}');
  Peer expired(channel, {lookup});
  expired.stalled = true;
  channel.serve(expired);
  assert(expired.output.empty());
  Peer busy(channel, {status});
  channel.serve(busy);
  assert(busy.output.empty() && !busy.reads);
  channel.poll(expired.snapshot);  // Late completion cannot reach the next connection.
  assert(writes.size() == originalWrites && record.state == bounded::State::Running);

  Peer race(channel, {status.substr(0, 10), status.substr(10), query("2", record.request.commandId),
                      query("3", "-")});
  race.delayAtSecondRead = 10;  // Includes millis wrap.
  race.stop = &record;
  race.planned = planned;
  channel.serve(race);
  assert(race.applied && record.outputOff);
  assert(record.reason == (planned ? bounded::Reason::PlannedStop : bounded::Reason::Cancelled));
  String terminal, stopped;
  BoundedActions::appendRecordJson(terminal, record);
  BoundedActions::appendStatusJson(stopped);
  assert(race.output.size() == 3 && race.output[0] == prefix + "1 " + expected.c_str() + "\n");
  assert(race.output[1] == prefix + "2 " + terminal.c_str() + "\n");
  assert(race.output[2] == prefix + "3 " + stopped.c_str() + "\n");
  return planned && race.applied;
}
}  // namespace stream_test
