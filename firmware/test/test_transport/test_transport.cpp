// Unity tests for transport/: the device end of a TCP link (ADR-0010).
//
// - TcpServerTransport (the Arduino WiFiServer one), with a fake server and
//   fake clients whose state the test sets: what each client sent, whether it
//   has closed, what the device wrote, flushed, half-closed and stopped.
// - PosixTcpTransport (the PC one), with real sockets on 127.0.0.1.
//
// Both by the same rules: one client at a time; a second one gets `# busy`
// and is closed without losing that line (its bytes are read and thrown
// away, it is closed once it has closed or after 200 ms); a client that goes
// away frees the slot, a line it left half-written is ended with a newline,
// and the next client is accepted.
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <string.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>
#include <unity.h>

#include <deque>
#include <memory>
#include <string>
#include <vector>

#include "transport/PosixTcpTransport.h"
#include "transport/TcpServerTransport.h"

using robosim::PosixTcpTransport;
using robosim::TcpServerTransport;

void setUp() {}
void tearDown() {}

// ---- Fakes for TcpServerTransport ---------------------------------------------------

/// One TCP connection as the device sees it, and what the device did to it.
struct Conn {
  std::string sent;      ///< bytes from the client, not read yet by the device
  std::string received;  ///< what the device wrote to it
  bool peer_open = true;  ///< false once the client has closed (or the link died)
  bool stopped = false;   ///< the device called stop()
  int flushes = 0;
  bool half_closed = false;  ///< the half-close hook ran
  bool set_up = false;       ///< the on-accept hook ran
};

/// Arduino-ESP32 semantics: connected() is false once the peer has closed,
/// even with bytes still unread; available() still reports those bytes.
struct FakeClient {
  Conn* c = nullptr;

  FakeClient() = default;
  explicit FakeClient(Conn* conn) : c(conn) {}

  int available() { return live() ? static_cast<int>(c->sent.size()) : 0; }
  int read() {
    if (available() <= 0) return -1;
    const uint8_t b = static_cast<uint8_t>(c->sent[0]);
    c->sent.erase(0, 1);
    return b;
  }
  int read(uint8_t* buf, size_t len) {
    const size_t n = len < c->sent.size() ? len : c->sent.size();
    if (!live() || n == 0) return -1;
    c->sent.copy(reinterpret_cast<char*>(buf), n);
    c->sent.erase(0, n);
    return static_cast<int>(n);
  }
  size_t write(const uint8_t* data, size_t len) {
    if (!live() || !c->peer_open) return 0;
    c->received.append(reinterpret_cast<const char*>(data), len);
    return len;
  }
  void flush() {
    if (c != nullptr) ++c->flushes;
  }
  uint8_t connected() { return live() && c->peer_open ? 1 : 0; }
  void stop() {
    if (c != nullptr) c->stopped = true;
  }
  explicit operator bool() { return connected() != 0; }

 private:
  bool live() const { return c != nullptr && !c->stopped; }
};

struct FakeServer {
  std::deque<Conn*> waiting;
  FakeClient accept() {
    if (waiting.empty()) return FakeClient();
    Conn* c = waiting.front();
    waiting.pop_front();
    return FakeClient(c);
  }
};

unsigned long g_ms = 1000;
unsigned long fakeMillis() { return g_ms; }

using Transport = TcpServerTransport<FakeServer, FakeClient>;

/// Everything the device reads now, as available() / read() hand it over.
template <typename T>
std::string drain(T& t) {
  std::string out;
  for (int n = t.available(); n > 0; n = t.available()) {
    for (; n > 0; --n) {
      const int b = t.read();
      if (b < 0) break;
      out += static_cast<char>(b);
    }
  }
  return out;
}

void send(robosim::ITransport& t, const char* text) {
  t.write(reinterpret_cast<const uint8_t*>(text), strlen(text));
}

// ---- TcpServerTransport ------------------------------------------------------------

void test_server_accepts_reads_and_writes() {
  FakeServer server;
  Transport t(server, &fakeMillis);
  t.setOnAccept([](FakeClient& c) { c.c->set_up = true; });
  TEST_ASSERT_EQUAL_INT(0, t.available());
  TEST_ASSERT_FALSE(t.connected());

  Conn a;
  a.sent = "HELLO 1\n";
  server.waiting.push_back(&a);
  TEST_ASSERT_EQUAL_STRING("HELLO 1\n", drain(t).c_str());
  TEST_ASSERT_TRUE(t.connected());
  TEST_ASSERT_TRUE(a.set_up);
  TEST_ASSERT_EQUAL_UINT32(1, t.clients());

  send(t, "ACK\n");
  TEST_ASSERT_EQUAL_STRING("ACK\n", a.received.c_str());
  TEST_ASSERT_EQUAL_INT(-1, t.read());  // nothing waiting: -1, never blocks
}

void test_server_turns_a_second_client_away_with_busy() {
  FakeServer server;
  Transport t(server, &fakeMillis);
  t.setHalfClose([](FakeClient& c) { c.c->half_closed = true; });
  Conn a;
  Conn b;
  server.waiting.push_back(&a);
  t.poll();
  b.sent = "HELLO 2\n";  // sent before it read the busy line
  server.waiting.push_back(&b);
  t.poll();

  TEST_ASSERT_EQUAL_STRING("# busy\n", b.received.c_str());
  TEST_ASSERT_GREATER_THAN_INT(0, b.flushes);
  TEST_ASSERT_TRUE(b.half_closed);
  TEST_ASSERT_TRUE(b.sent.empty());  // read and thrown away, so its close is no reset
  TEST_ASSERT_FALSE(b.stopped);      // it closes first
  TEST_ASSERT_EQUAL_UINT32(1, t.turnedAway());
  TEST_ASSERT_EQUAL(1u, t.leaving());

  b.sent = "more\n";  // still talking: still read and thrown away
  g_ms += 50;
  t.poll();
  TEST_ASSERT_TRUE(b.sent.empty());
  TEST_ASSERT_FALSE(b.stopped);
  b.peer_open = false;  // the client read "# busy" and closed
  t.poll();
  TEST_ASSERT_TRUE(b.stopped);
  TEST_ASSERT_EQUAL(0u, t.leaving());

  // The first client never noticed.
  TEST_ASSERT_TRUE(t.connected());
  TEST_ASSERT_FALSE(a.stopped);
  a.sent = "still here\n";
  TEST_ASSERT_EQUAL_STRING("still here\n", drain(t).c_str());
  send(t, "x\n");
  TEST_ASSERT_EQUAL_STRING("x\n", a.received.c_str());
  TEST_ASSERT_EQUAL_STRING("# busy\n", b.received.c_str());
  TEST_ASSERT_EQUAL_UINT32(1, t.clients());
}

void test_server_closes_a_turned_away_client_after_200_ms() {
  FakeServer server;
  Transport t(server, &fakeMillis);  // no half-close hook: flush, then drain and wait
  Conn a;
  Conn b;
  server.waiting.push_back(&a);
  server.waiting.push_back(&b);
  t.poll();
  TEST_ASSERT_EQUAL_STRING("# busy\n", b.received.c_str());
  TEST_ASSERT_FALSE(b.half_closed);
  TEST_ASSERT_GREATER_THAN_INT(0, b.flushes);
  g_ms += robosim::tcp::kBusyLingerMs - 1;
  t.poll();
  TEST_ASSERT_FALSE(b.stopped);
  g_ms += 1;
  t.poll();
  TEST_ASSERT_TRUE(b.stopped);  // it never closed: closed for it
  TEST_ASSERT_FALSE(a.stopped);
}

void test_server_closes_the_oldest_turned_away_client_when_its_slots_are_full() {
  FakeServer server;
  Transport t(server, &fakeMillis);  // 2 slots
  Conn a;
  Conn b[3];
  server.waiting.push_back(&a);
  t.poll();
  for (Conn& c : b) {
    server.waiting.push_back(&c);
    t.poll();
    g_ms += 10;
  }
  TEST_ASSERT_EQUAL_UINT32(3, t.turnedAway());
  TEST_ASSERT_TRUE(b[0].stopped);
  TEST_ASSERT_FALSE(b[1].stopped);
  TEST_ASSERT_FALSE(b[2].stopped);
  for (Conn& c : b) TEST_ASSERT_EQUAL_STRING("# busy\n", c.received.c_str());
  TEST_ASSERT_EQUAL(2u, t.leaving());
}

void test_server_frees_the_slot_of_a_client_that_went_away() {
  FakeServer server;
  Transport t(server, &fakeMillis);
  Conn a;
  server.waiting.push_back(&a);
  t.poll();
  a.sent = "STOP\n{\"v\":0,\"s\":9,";  // a last message, then a line cut off
  a.peer_open = false;

  // What it sent before it went is still read, then a newline ends the cut-off line.
  TEST_ASSERT_EQUAL_STRING("STOP\n{\"v\":0,\"s\":9,\n", drain(t).c_str());
  TEST_ASSERT_FALSE(t.connected());
  TEST_ASSERT_TRUE(a.stopped);
  TEST_ASSERT_EQUAL(4u, t.write(reinterpret_cast<const uint8_t*>("lost"), 4));  // as a UART
  TEST_ASSERT_TRUE(a.received.empty());

  Conn c;  // the next client is served, not turned away
  c.sent = "HELLO 3\n";
  server.waiting.push_back(&c);
  TEST_ASSERT_EQUAL_STRING("HELLO 3\n", drain(t).c_str());
  TEST_ASSERT_TRUE(c.received.empty());
  TEST_ASSERT_EQUAL_UINT32(2, t.clients());
  TEST_ASSERT_EQUAL_UINT32(0, t.turnedAway());
  send(t, "ACK\n");
  TEST_ASSERT_EQUAL_STRING("ACK\n", c.received.c_str());
}

void test_server_takes_a_client_that_reconnects_in_the_same_poll() {
  FakeServer server;
  Transport t(server, &fakeMillis);
  Conn a;
  server.waiting.push_back(&a);
  t.poll();
  Conn b;  // the host reconnects before the device noticed the old link drop
  a.peer_open = false;
  b.sent = "HELLO\n";
  server.waiting.push_back(&b);
  TEST_ASSERT_EQUAL_STRING("\nHELLO\n", drain(t).c_str());
  TEST_ASSERT_TRUE(b.received.empty());  // no "# busy" for it
  TEST_ASSERT_EQUAL_UINT32(2, t.clients());
}

// ---- PosixTcpTransport -------------------------------------------------------------

/// A blocking client socket on 127.0.0.1:port, with a 2 s receive timeout.
int connectTo(uint16_t port) {
  const int fd = socket(AF_INET, SOCK_STREAM, 0);
  TEST_ASSERT_TRUE(fd >= 0);
  struct timeval tv = {2, 0};
  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
  struct sockaddr_in addr = {};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port);
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  TEST_ASSERT_EQUAL_INT(0, connect(fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)));
  return fd;
}

void sendAll(int fd, const char* text) {
  TEST_ASSERT_EQUAL_INT(static_cast<int>(strlen(text)), send(fd, text, strlen(text), 0));
}

void sleepMs(int ms) {
  struct timespec ts = {ms / 1000, (ms % 1000) * 1000000L};
  nanosleep(&ts, nullptr);
}

/// Poll the transport (as the device loop does) until `done` or 2 s.
template <typename F>
bool pollUntil(PosixTcpTransport& t, F done) {
  for (int i = 0; i < 2000; ++i) {
    t.poll();
    if (done()) return true;
    sleepMs(1);
  }
  return false;
}

/// The device's input until `want` bytes have come (or 2 s).
std::string readDevice(PosixTcpTransport& t, size_t want) {
  std::string out;
  pollUntil(t, [&] {
    out += drain(t);
    return out.size() >= want;
  });
  return out;
}

/// Everything the device sends to `fd` until it closes the connection.
std::string readUntilClosed(PosixTcpTransport& t, int fd) {
  std::string out;
  pollUntil(t, [&] {
    char buf[64];
    const ssize_t n = recv(fd, buf, sizeof(buf), MSG_DONTWAIT);
    if (n > 0) out.append(buf, static_cast<size_t>(n));
    return n == 0;
  });
  return out;
}

std::string recvLine(int fd) {
  std::string out;
  char c;
  while (recv(fd, &c, 1, 0) == 1) {
    out += c;
    if (c == '\n') break;
  }
  return out;
}

std::unique_ptr<PosixTcpTransport> listening() {
  std::unique_ptr<PosixTcpTransport> t(new PosixTcpTransport());
  std::string error;
  TEST_ASSERT_TRUE_MESSAGE(t->listen("127.0.0.1", 0, &error), error.c_str());
  TEST_ASSERT_TRUE(t->port() > 0);
  TEST_ASSERT_EQUAL_STRING(("127.0.0.1:" + std::to_string(t->port())).c_str(),
                           t->address().c_str());
  return t;
}

void test_posix_accepts_reads_and_writes() {
  auto t = listening();
  TEST_ASSERT_EQUAL_INT(0, t->available());
  TEST_ASSERT_EQUAL_INT(-1, t->read());
  TEST_ASSERT_EQUAL(5u, t->write(reinterpret_cast<const uint8_t*>("lost\n"), 5));  // no client

  const int a = connectTo(t->port());
  sendAll(a, "HELLO 1\n");
  TEST_ASSERT_EQUAL_STRING("HELLO 1\n", readDevice(*t, 8).c_str());
  TEST_ASSERT_TRUE(t->connected());
  TEST_ASSERT_EQUAL_UINT32(1, t->clients());
  send(*t, "ACK\n");
  t->flush();
  TEST_ASSERT_EQUAL_STRING("ACK\n", recvLine(a).c_str());
  close(a);
}

void test_posix_turns_a_second_client_away_with_busy() {
  auto t = listening();
  const int a = connectTo(t->port());
  TEST_ASSERT_TRUE(pollUntil(*t, [&] { return t->connected(); }));

  const int b = connectTo(t->port());
  sendAll(b, "HELLO 2\n");  // unread by the device: must not reset the busy line away
  TEST_ASSERT_EQUAL_STRING("# busy\n", readUntilClosed(*t, b).c_str());
  TEST_ASSERT_EQUAL_UINT32(1, t->turnedAway());
  close(b);  // the device closes its end once it sees ours closed
  TEST_ASSERT_TRUE(pollUntil(*t, [&] { return t->leaving() == 0; }));

  // The first client never noticed.
  sendAll(a, "still here\n");
  TEST_ASSERT_EQUAL_STRING("still here\n", readDevice(*t, 11).c_str());
  send(*t, "x\n");
  TEST_ASSERT_EQUAL_STRING("x\n", recvLine(a).c_str());
  TEST_ASSERT_EQUAL_UINT32(1, t->clients());
  close(a);
}

void test_posix_closes_a_turned_away_client_that_stays_after_200_ms() {
  auto t = listening();
  const int a = connectTo(t->port());
  TEST_ASSERT_TRUE(pollUntil(*t, [&] { return t->connected(); }));
  const int b = connectTo(t->port());
  TEST_ASSERT_TRUE(pollUntil(*t, [&] { return t->leaving() == 1; }));
  TEST_ASSERT_EQUAL_STRING("# busy\n", recvLine(b).c_str());
  sleepMs(static_cast<int>(robosim::tcp::kBusyLingerMs) / 2);
  t->poll();
  TEST_ASSERT_EQUAL(1u, t->leaving());  // b keeps its end open: the device waits...
  TEST_ASSERT_TRUE(pollUntil(*t, [&] { return t->leaving() == 0; }));  // ...200 ms at most
  char c;
  TEST_ASSERT_EQUAL_INT(0, recv(b, &c, 1, 0));  // closed, cleanly
  TEST_ASSERT_TRUE(t->connected());
  close(b);
  close(a);
}

void test_posix_frees_the_slot_of_a_client_that_went_away() {
  auto t = listening();
  const int a = connectTo(t->port());
  sendAll(a, "STOP\n{\"v\":0,");  // a last message, then a line cut off
  TEST_ASSERT_EQUAL_STRING("STOP\n{\"v\":0,", readDevice(*t, 12).c_str());
  close(a);
  TEST_ASSERT_TRUE(pollUntil(*t, [&] { return !t->connected(); }));
  TEST_ASSERT_EQUAL_STRING("\n", drain(*t).c_str());  // ends the cut-off line

  const int c = connectTo(t->port());  // the next client is served, not turned away
  sendAll(c, "HELLO 3\n");
  TEST_ASSERT_EQUAL_STRING("HELLO 3\n", readDevice(*t, 8).c_str());
  TEST_ASSERT_EQUAL_UINT32(2, t->clients());
  TEST_ASSERT_EQUAL_UINT32(0, t->turnedAway());
  send(*t, "ACK\n");
  t->flush();
  TEST_ASSERT_EQUAL_STRING("ACK\n", recvLine(c).c_str());
  close(c);
}

void test_posix_notices_a_client_gone_while_writing() {
  auto t = listening();
  const int a = connectTo(t->port());
  TEST_ASSERT_TRUE(pollUntil(*t, [&] { return t->connected(); }));
  struct linger hard = {1, 0};
  setsockopt(a, SOL_SOCKET, SO_LINGER, &hard, sizeof(hard));
  close(a);  // a reset, as when the PC's network goes away and comes back
  TEST_ASSERT_TRUE(pollUntil(*t, [&] {
    send(*t, "TELEMETRY\n");  // never blocks, never raises SIGPIPE
    return !t->connected();
  }));
  const int c = connectTo(t->port());
  TEST_ASSERT_TRUE(pollUntil(*t, [&] { return t->connected(); }));
  TEST_ASSERT_EQUAL_UINT32(0, t->turnedAway());
  close(c);
}

void test_posix_listen_errors_are_reported() {
  auto t = listening();
  PosixTcpTransport other;
  std::string error;
  TEST_ASSERT_FALSE(other.listen("127.0.0.1", t->port(), &error));  // taken
  TEST_ASSERT_FALSE(error.empty());
  error.clear();
  TEST_ASSERT_FALSE(other.listen("no such host.invalid", 0, &error));
  TEST_ASSERT_FALSE(error.empty());
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_server_accepts_reads_and_writes);
  RUN_TEST(test_server_turns_a_second_client_away_with_busy);
  RUN_TEST(test_server_closes_a_turned_away_client_after_200_ms);
  RUN_TEST(test_server_closes_the_oldest_turned_away_client_when_its_slots_are_full);
  RUN_TEST(test_server_frees_the_slot_of_a_client_that_went_away);
  RUN_TEST(test_server_takes_a_client_that_reconnects_in_the_same_poll);
  RUN_TEST(test_posix_accepts_reads_and_writes);
  RUN_TEST(test_posix_turns_a_second_client_away_with_busy);
  RUN_TEST(test_posix_closes_a_turned_away_client_that_stays_after_200_ms);
  RUN_TEST(test_posix_frees_the_slot_of_a_client_that_went_away);
  RUN_TEST(test_posix_notices_a_client_gone_while_writing);
  RUN_TEST(test_posix_listen_errors_are_reported);
  return UNITY_END();
}
