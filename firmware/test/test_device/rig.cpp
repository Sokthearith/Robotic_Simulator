#include "rig.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unity.h>

using namespace robosim;
using namespace robosim::protocol;

namespace testing {

namespace {

FILE* replies_file() {
  static FILE* f = [] {
    const char* path = getenv("ROBOSIM_REPLIES_FILE");
    return (path != nullptr && path[0] != '\0') ? fopen(path, "ab") : nullptr;
  }();
  return f;
}

std::string str(const char* p, size_t v) {
  char buf[600];
  json::stringToUtf8(p, v, buf, sizeof(buf));
  return buf;
}

long integer(const char* p, size_t v) {
  int64_t x = -1;
  json::toInt64(p, v, &x);
  return static_cast<long>(x);
}

}  // namespace

Reply parseReply(const std::string& line) {
  Reply r;
  r.line = line;
  // payload "*" XXXX "\n"
  if (line.size() < 7 || line.back() != '\n' || line[line.size() - 6] != '*') return r;
  r.payload = line.substr(0, line.size() - 6);
  char crc[5];
  snprintf(crc, sizeof(crc), "%04X", crc16(r.payload.data(), r.payload.size()));
  if (line.compare(line.size() - 5, 4, crc) != 0) return r;
  if (r.payload.size() > kMaxPayload) return r;
  static json::Validator validator;
  const char* p = r.payload.c_str();
  const size_t end = r.payload.size();
  if (!validator.validate(p, end) || json::kindAt(p, 0) != json::Kind::Object) return r;

  bool v0 = false;
  json::MemberReader top(p, 0, end);
  while (top.next()) {
    const size_t k = top.key();
    const size_t v = top.value();
    using json::stringIs;
    if (stringIs(p, k, "v")) v0 = integer(p, v) == 0;
    else if (stringIs(p, k, "s")) r.s = integer(p, v);
    else if (stringIs(p, k, "re")) r.re = integer(p, v);
    else if (stringIs(p, k, "t")) r.t = str(p, v);
    else if (stringIs(p, k, "ch")) r.ch = integer(p, v);
    else if (stringIs(p, k, "code")) r.code = str(p, v);
    else if (stringIs(p, k, "msg")) r.msg = str(p, v);
    else if (stringIs(p, k, "state")) r.state = str(p, v);
    else if (stringIs(p, k, "more")) r.more = json::kindAt(p, v) == json::Kind::True;
    else if (stringIs(p, k, "device")) r.device = str(p, v);
    else if (stringIs(p, k, "board")) r.board = str(p, v);
    else if (stringIs(p, k, "fw")) r.fw = str(p, v);
    else if (stringIs(p, k, "uid")) r.uid = str(p, v);
    else if (stringIs(p, k, "watchdog_ms")) r.watchdog_ms = integer(p, v);
    else if (stringIs(p, k, "max_telemetry_hz")) r.max_telemetry_hz = integer(p, v);
    else if (stringIs(p, k, "uptime_ms")) r.uptime_ms = integer(p, v);
    else if (stringIs(p, k, "t_us")) r.t_us = integer(p, v);
    else if (stringIs(p, k, "pos")) r.pos = json::toDouble(p, v);
    else if (stringIs(p, k, "vel")) r.vel = json::toDouble(p, v);
    else if (stringIs(p, k, "cur")) {
      r.has_cur = true;
      r.cur = json::toDouble(p, v);
    } else if (stringIs(p, k, "vbus")) {
      r.has_vbus = true;
      r.vbus = json::toDouble(p, v);
    } else if (stringIs(p, k, "features")) {
      json::ElementReader items(p, v, end);
      while (items.next()) r.features.push_back(str(p, items.value()));
    } else if (stringIs(p, k, "d")) {
      json::ElementReader rows(p, v, end);
      while (rows.next()) {
        std::vector<double> row;
        json::ElementReader cols(p, rows.value(), end);
        while (cols.next()) row.push_back(json::toDouble(p, cols.value()));
        r.d.push_back(row);
      }
    } else if (stringIs(p, k, "channels")) {
      if (json::kindAt(p, v) == json::Kind::Int) {
        r.channel_count = integer(p, v);  // HELLO_ACK
        continue;
      }
      json::ElementReader items(p, v, end);  // CAPABILITIES or STATUS
      while (items.next()) {
        StatusChannel sc;
        long cap_ch = -1;
        std::vector<std::string> gains;
        json::MemberReader fields(p, items.value(), end);
        while (fields.next()) {
          const size_t fk = fields.key();
          const size_t fv = fields.value();
          if (stringIs(p, fk, "ch")) cap_ch = integer(p, fv);
          if (stringIs(p, fk, "gains")) {
            json::ElementReader names(p, fv, end);
            while (names.next()) gains.push_back(str(p, names.value()));
          }
          if (stringIs(p, fk, "enabled")) sc.enabled = json::kindAt(p, fv) == json::Kind::True;
          if (stringIs(p, fk, "homed")) sc.homed = json::kindAt(p, fv) == json::Kind::True;
          if (stringIs(p, fk, "fault")) sc.fault = str(p, fv);
        }
        if (cap_ch >= 0) {
          r.cap_channels.push_back(cap_ch);
          r.cap_gains.push_back(gains);
        } else {
          r.status.push_back(sc);
        }
      }
    }
  }
  r.valid = v0 && r.s >= 0 && !r.t.empty();
  return r;
}

Rig::Rig(size_t n, uint32_t watchdog_ms, bool start, const ChannelInfo& info) : channels(n) {
  for (size_t i = 0; i < n; ++i) TEST_ASSERT_TRUE(device.addChannel(axes[i].channel, info));
  device.setWatchdogMs(watchdog_ms);
  if (start) TEST_ASSERT_TRUE(device.begin(link, board));
}

void Rig::sendRaw(const std::string& payload) {
  char crc[8];
  snprintf(crc, sizeof(crc), "*%04X\n", crc16(payload.data(), payload.size()));
  link.in += payload;
  link.in += crc;
}

uint16_t Rig::send(const char* type, const std::string& fields) {
  const uint16_t s = next_s++;
  sendRaw("{\"v\":0,\"s\":" + std::to_string(s) + ",\"t\":\"" + type + "\"" + fields + "}");
  return s;
}

void Rig::collect() {
  size_t start = 0;
  for (size_t nl; (nl = link.out.find('\n', start)) != std::string::npos; start = nl + 1) {
    const std::string line = link.out.substr(start, nl + 1 - start);
    Reply r = parseReply(line);
    TEST_ASSERT_TRUE_MESSAGE(r.valid, line.c_str());
    if (FILE* f = replies_file()) fwrite(line.data(), 1, line.size(), f);
    replies.push_back(r);
  }
  link.out.erase(0, start);
  TEST_ASSERT_EQUAL_INT(0, board.depth);
  TEST_ASSERT_LESS_OR_EQUAL_INT(1, board.max_depth);
  TEST_ASSERT_EQUAL_INT(0, link.writes_under_lock);
}

void Rig::tick() {
  board.t_us += 1000;
  for (size_t i = 0; i < channels; ++i) axes[i].motor.step(0.001f);
  device.controlTick(0.001f);
  device.poll();
  collect();
}

void Rig::run(int ms) {
  for (int i = 0; i < ms; ++i) tick();
}

void Rig::poll() {
  device.poll();
  collect();
}

std::vector<Reply> Rig::take() {
  std::vector<Reply> out(replies.begin() + static_cast<long>(seen), replies.end());
  seen = replies.size();
  return out;
}

std::vector<Reply> Rig::request(const char* type, const std::string& fields) {
  take();
  send(type, fields);
  poll();
  return take();
}

Reply Rig::ask(const char* type, const std::string& fields) {
  const uint16_t s = next_s;
  std::vector<Reply> rs = request(type, fields);
  TEST_ASSERT_EQUAL_MESSAGE(1, rs.size(), type);
  TEST_ASSERT_EQUAL(s, rs[0].re);
  return rs[0];
}

void Rig::enableAll() {
  TEST_ASSERT_EQUAL_STRING("HELLO_ACK",
                           ask("HELLO", ",\"host\":\"test\",\"protocols\":[0]").t.c_str());
  TEST_ASSERT_EQUAL_STRING("ACK", ask("ENABLE").t.c_str());
}

bool Rig::inject(robosim::Fault code, int ch) {
  const bool ok = device.injectFault(code, ch);
  collect();
  return ok;
}

size_t countType(const std::vector<Reply>& rs, const char* t) {
  size_t n = 0;
  for (const Reply& r : rs) n += r.t == t ? 1 : 0;
  return n;
}

}  // namespace testing
