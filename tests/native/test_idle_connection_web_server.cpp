#include <cassert>
#include <memory>
#include "network/idle_connection_web_server.h"
uint32_t now = 0;
uint32_t millis() { return now; }
struct Server : IdleConnectionWebServer {
  Server() : IdleConnectionWebServer(80) {}
  void explicitLength(size_t length) { _contentLength = length; }
  bool cleared() const { return !_postArgs && !_postArgsLen; }
  void seed(const std::shared_ptr<ClientState>& c, uint32_t at, HTTPClientStatus state=HC_WAIT_READ) {
    _currentClient.value=c; _currentStatus=state; _statusChange=at;
  }
};
static void shortJsonResponses() {
  for (int code : {200, 404, 409, 503}) {
    for (const auto& body : {String("{\"message\":\"정지\"}"), String(1200, 'x')}) {
      Server original, compact;
      original.headers = compact.headers = "Cache-Control: no-store\r\nX-MB-Handler-Ms: 12\r\n";
      original.send(code, "application/json", body);
      compact.sendControlJson(code, body);
      assert(original.writes.size() == 2 && compact.writes.size() == 1);
      assert(compact.writes[0] == original.writes[0] + original.writes[1]);
      assert(compact.headers.empty());
      compact.sendControlJson(200, "{}");
      assert(compact.writes[1].find("X-MB-Handler-Ms") == std::string::npos);
    }
  }
  // Large output logs and explicit body framing stay on the SDK's send path.
  Server large, explicitSize;
  large.sendControlJson(200, String(1201, 'x'));
  explicitSize.explicitLength(2);
  explicitSize.sendControlJson(200, "{}");
  assert(large.writes.size() == 2 && explicitSize.writes.size() == 2);
  Server original, lowMemory;
  original.send(200, "application/json", "{}");
  lowMemory.failConcat = true;
  lowMemory.sendControlJson(200, "{}");
  assert(lowMemory.writes == original.writes);
  // A short socket write is never retried as a second response.
  for (bool fail : {false, true}) {
    Server broken;
    broken.failConcat = fail;
    broken.writeLimit = 5;
    broken.sendControlJson(200, "{}");
    assert(broken.writes.size() == 1 && broken.writes[0] == "HTTP/");
  }
}
int main() {
  shortJsonResponses();
  {
    Server forms;
    auto partial = std::make_shared<ClientState>(), next = std::make_shared<ClientState>();
    partial->bytes = next->bytes = 32;
    partial->partialForm = true;
    forms.pending = {partial, next};
    forms.handleClient();
    assert(forms.handled == 0 && forms.cleared());
    forms.handleClient();
    assert(forms.handled == 1 && forms.staleFieldsSeen == 0 && forms.cleared());
  }
  // A request recovered by a 239-281 ms TCP retransmission remains admissible.
  {
    Server recovery; auto client=std::make_shared<ClientState>();
    recovery.seed(client,0); now=300; recovery.handleClient();
    assert(client->stops==0);
    client->bytes=32; recovery.handleClient();
    assert(recovery.handled==1 && client->stops==0);
  }
  Server s; auto idle=std::make_shared<ClientState>();
  auto request=std::make_shared<ClientState>(); request->bytes=32;
  s.seed(idle,1000); s.pending.push_back(request);
  now=1499; s.handleClient(); assert(idle->stops==0 && s.handled==0);
  now=1500; s.handleClient(); assert(idle->stops==1 && s.idleConnectionReleases()==1);
  s.handleClient(); assert(s.handled==1 && request->stops==0);
  // An old connection with request bytes is still parsed normally.
  auto data=std::make_shared<ClientState>(); data->bytes=1;
  s.seed(data,0); now=9000; s.handleClient(); assert(data->stops==0 && s.handled==2);
  // Disconnected clients are cleared by the base without an idle release.
  auto gone=std::make_shared<ClientState>(); gone->connected=false;
  s.seed(gone,0); s.handleClient(); assert(gone->stops==0 && s.idleConnectionReleases()==1);
  auto closing=std::make_shared<ClientState>();
  s.seed(closing,0,HC_WAIT_CLOSE); s.handleClient(); assert(closing->stops==0);
  // Unsigned 32-bit elapsed time across millis wraparound.
  auto wrapped=std::make_shared<ClientState>(); s.seed(wrapped,0xfffffff0u);
  now=483; s.handleClient(); assert(wrapped->stops==0);
  now=484; s.handleClient(); assert(wrapped->stops==1 && s.idleConnectionReleases()==2);
  // Two queued empty connections each get their own first-byte window.
  auto a=std::make_shared<ClientState>(), b=std::make_shared<ClientState>();
  s.pending={a,b}; now=2000; s.handleClient(); now=2500; s.handleClient();
  now=2550; s.handleClient(); now=3049; s.handleClient(); assert(b->stops==0);
  now=3050; s.handleClient(); assert(a->stops==1 && b->stops==1);
}
