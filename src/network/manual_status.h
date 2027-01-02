#pragma once

#include "manual_control_lease.h"
#include <string.h>

namespace manual_control {

// 다른 /status 인수는 그대로 둔다. ops가 있으면 단일 ops=1만 허용한다.
template <typename Server>
bool statusQuery(Server& server, bool& includeLeases) {
  includeLeases = false;
  for (int i = 0; i < server.args(); ++i) {
    const auto name = server.argName(i);
    if (strcmp(name.c_str(), "ops")) continue;
    const auto value = server.arg(i);
    if (server.args() != 1 || name.length() != 3 || value.length() != 1 || value[0] != '1')
      return false;
    includeLeases = true;
  }
  return true;
}

struct OpsSnapshot {
  uint32_t at;
  bool armed, revoked;
};

// 두 GET 경로에서 같은 형식과 동기화를 사용한다. 제어권 발급·갱신은 하지 않는다.
template <typename Buffer>
bool appendSnapshot(Buffer& json, Leases& leases, Port& port, const OpsSnapshot* ops) {
  if (!*leases.bootId()) return false;
  leases.synchronize(port);
  if (!json.concat("{\"schemaVersion\":\"motionbrain.manual_control_leases.v1\",\"bootId\":\"") ||
      !json.concat(leases.bootId()) || !json.concat("\",\"ttlMs\":") || !json.concat(TTL_MS)) return false;
  if (ops && (!json.concat(",\"opsAtMs\":") || !json.concat(ops->at) ||
              !json.concat(",\"opsManual\":1,\"opsArmed\":") || !json.concat(ops->armed ? "true" : "false") ||
              !json.concat(",\"opsRevoked\":") || !json.concat(ops->revoked ? "true" : "false"))) return false;
  if (!json.concat(",\"motors\":[")) return false;
  for (uint8_t motor = 1; motor <= 5; ++motor) {
    const auto* state = leases.state(motor);
    if (!json.concat(motor == 1 ? "{\"motor\":" : ",{\"motor\":") || !json.concat(motor) ||
        !json.concat(",\"generation\":") || !json.concat(state->generation) ||
        !json.concat(",\"active\":") || !json.concat(state->active ? "true}" : "false}")) return false;
  }
  return json.concat("]}");
}

}  // namespace manual_control
