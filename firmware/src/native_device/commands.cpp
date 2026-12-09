#include "commands.h"

#include <stdio.h>
#include <stdlib.h>

#include <vector>

namespace native_device {

using robosim::Fault;

const char* const kCommandsHelp =
    "commands: fault <CODE> [<ch>|all] \xC2\xB7 estop on|off \xC2\xB7 stall <ch> [on|off] "
    "\xC2\xB7 status \xC2\xB7 help";

namespace {

/// FakeDevice's INJECTABLE_FAULTS, in its order (the error text lists them).
const char* const kInjectable[] = {"FOLLOWING_ERROR", "ENCODER",  "LIMIT",
                                   "OVERCURRENT",     "OVERTEMP", "UNDERVOLTAGE"};

bool isSpace(char c) {
  return c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '\v' || c == '\f' ||
         (c >= '\x1c' && c <= '\x1f');  // what Python's str.split() and strip() treat as space
}

std::vector<std::string> split(const std::string& line) {
  std::vector<std::string> words;
  size_t i = 0;
  while (i < line.size()) {
    while (i < line.size() && isSpace(line[i])) ++i;
    const size_t start = i;
    while (i < line.size() && !isSpace(line[i])) ++i;
    if (i > start) words.push_back(line.substr(start, i - start));
  }
  return words;
}

std::string strip(const std::string& s) {
  size_t a = 0;
  size_t b = s.size();
  while (a < b && isSpace(s[a])) ++a;
  while (b > a && isSpace(s[b - 1])) --b;
  return s.substr(a, b - a);
}

std::string lower(std::string s) {
  for (char& c : s) {
    if (c >= 'A' && c <= 'Z') c = static_cast<char>(c - 'A' + 'a');
  }
  return s;
}

std::string upper(std::string s) {
  for (char& c : s) {
    if (c >= 'a' && c <= 'z') c = static_cast<char>(c - 'a' + 'A');
  }
  return s;
}

/// Python's repr() of a str, for the "unknown command" error.
std::string pyRepr(const std::string& s) {
  const bool has_single = s.find('\'') != std::string::npos;
  const bool has_double = s.find('"') != std::string::npos;
  const char quote = has_single && !has_double ? '"' : '\'';
  std::string out(1, quote);
  for (const char c : s) {
    const unsigned char u = static_cast<unsigned char>(c);
    if (c == quote || c == '\\') {
      out += '\\';
      out += c;
    } else if (c == '\t') {
      out += "\\t";
    } else if (c == '\n') {
      out += "\\n";
    } else if (c == '\r') {
      out += "\\r";
    } else if (u < 0x20 || u == 0x7f) {
      char hex[8];
      snprintf(hex, sizeof(hex), "\\x%02x", u);
      out += hex;
    } else {
      out += c;  // printable ASCII, or UTF-8 bytes (printed as they are)
    }
  }
  out += quote;
  return out;
}

/// FakeDevice's _channel_arg: digits only, below the channel count.
bool channelArg(const Hooks& h, const std::string& text, size_t* ch, std::string* error) {
  const size_t count = h.device.channelCount();
  bool digits = !text.empty();
  size_t value = 0;
  for (const char c : text) {
    if (c < '0' || c > '9') {
      digits = false;
      break;
    }
    if (value < 1000000) value = value * 10 + static_cast<size_t>(c - '0');
  }
  if (!digits || value >= count) {
    *error = "error: no channel " + text + ": this device has " + std::to_string(count);
    return false;
  }
  *ch = value;
  return true;
}

std::string injectableList() {
  std::string out = "(";
  for (size_t i = 0; i < sizeof(kInjectable) / sizeof(kInjectable[0]); ++i) {
    if (i > 0) out += ", ";
    out += std::string("'") + kInjectable[i] + "'";
  }
  return out + ")";
}

bool injectable(const std::string& code, Fault* fault) {
  for (const char* c : kInjectable) {
    if (code == c) return robosim::faultFromCode(c, fault);
  }
  return false;
}

}  // namespace

bool runCommand(Hooks& h, const std::string& line, std::string* reply) {
  const std::vector<std::string> words = split(line);
  if (words.empty()) return false;
  const std::string cmd = lower(words[0]);
  const std::vector<std::string> args(words.begin() + 1, words.end());
  const size_t n = args.size();

  if (cmd == "fault" && n >= 1 && n <= 2) {
    const std::string code = upper(args[0]);
    const std::string where = n == 2 ? lower(args[1]) : "0";
    size_t ch = 0;
    const bool all = where == "all";
    if (!all && !channelArg(h, where, &ch, reply)) return true;
    Fault fault;
    if (!injectable(code, &fault)) {
      *reply = "error: inject_fault takes one of " + injectableList() + "; use set_estop";
      return true;
    }
    h.device.injectFault(fault, all ? -1 : static_cast<int>(ch));
    h.settle(h.context);
    *reply = "ok fault " + code + (all ? " all" : " ch " + std::to_string(ch));
    return true;
  }
  if (cmd == "estop" && n == 1 && (lower(args[0]) == "on" || lower(args[0]) == "off")) {
    h.board.estop = lower(args[0]) == "on";
    h.settle(h.context);  // the device reads the input and reports FAULT ESTOP
    *reply = "ok estop " + lower(args[0]);
    return true;
  }
  if (cmd == "stall" && n >= 1 && n <= 2) {
    size_t ch = 0;
    if (!channelArg(h, args[0], &ch, reply)) return true;
    const bool on = n == 1 || lower(args[1]) == "on";
    h.block(h.context, ch, on);
    *reply = "ok stall ch " + std::to_string(ch) + (on ? " on" : " off");
    return true;
  }
  if (cmd == "status" && n == 0) {
    h.settle(h.context);
    *reply = std::string("ok estop=") + (h.board.estop ? "on" : "off");
    for (size_t i = 0; i < h.device.channelCount(); ++i) {
      const robosim::ChannelState c = h.device.channel(i).state();
      *reply += " ch" + std::to_string(i) + "=" + (c.enabled ? "enabled" : "disabled");
      if (c.fault != Fault::None) *reply += std::string(",") + robosim::faultCode(c.fault);
    }
    return true;
  }
  if (cmd == "turn" && n == 2 && h.turn != nullptr) {
    size_t ch = 0;
    if (!channelArg(h, args[0], &ch, reply)) return true;
    char* end = nullptr;
    const double rad = strtod(args[1].c_str(), &end);
    if (end == args[1].c_str() || *end != '\0' || !(rad == rad) || rad > 1e6 || rad < -1e6) {
      *reply = "error: turn takes an angle in rad, got " + args[1];
      return true;
    }
    if (!h.turn(h.context, ch, rad, reply)) return true;
    h.settle(h.context);
    *reply = "ok turn ch " + std::to_string(ch);
    return true;
  }
  if (cmd == "help") {
    *reply = std::string("ok ") + kCommandsHelp;
    return true;
  }
  *reply = "error: unknown command " + pyRepr(strip(line)) + "; " + kCommandsHelp;
  return true;
}

}  // namespace native_device
