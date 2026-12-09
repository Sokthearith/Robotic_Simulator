// RoboSimDevice: the device side of protocol v0 (DEVICE_PROTOCOL.md §3-6),
// in either encoding: v0's JSON lines, or binary protocol v1 (bin1, §8,
// ADR-0020) after the host's SET_ENCODING, when built with ROBOSIM_BIN1 (the
// default). Every session starts in v0; the device goes back to v0 when its
// watchdog fires (FAULT WATCHDOG in bin1, then a lone '\n') and when a new TCP
// client connects (ITransport::clients()).
// It ties the codec (protocol/) to the channels (channel/): it answers every
// host message, runs the watchdog, reports faults, latches the E-stop and
// streams telemetry. Behaviour matches FakeDevice
// (backend/.../hardware/devices/fake.py), the protocol reference.
//
//     RoboSimDevice device("esp32-stepper", "custom-pcb-r1", "0.3.1");
//     device.addChannel(ch0);                 // an IChannel (a Channel), + ChannelInfo
//     device.begin(transport, board);         // ITransport, IBoard
//     loop:     device.poll();                // protocol, watchdog, faults, telemetry
//     1 kHz:    device.controlTick(0.001f);   // Channel::update on every channel
//
// Threading contract (one mechanism: the board's lock):
// - poll() and everything below "Hooks" run on one thread, the protocol
//   thread. Only that thread touches the queue, the codec and the transport.
// - controlTick() may run on another thread or core (an RTOS task). It holds
//   IBoard::lock() for the whole tick. poll() holds the same lock around every
//   access to the channels, and never while it writes to the transport.
// - Both on one thread (the PC build, tests): leave lock()/unlock() as no-ops.
// - Never call either from an ISR, and don't touch the channels from other
//   threads without the lock.
//
// Channels: the device drives each one through IChannel (channel/IChannel.h).
// Channel, with its loop on this board, is one; a channel whose loop runs in
// a drive (an ODrive over CAN) is another. Live gain tuning (SET_GAINS,
// ADR-0011) is offered for a channel whose ChannelInfo lists `gains`; the
// device then adds "pid_tuning" to CAPABILITIES `features` by itself.
//
// Memory: no heap at all. Everything lives in the object, about 38 KB with
// the defaults: the receive queue, kQueueDepth × sizeof(protocol::HostMessage)
// = 64 × 520 B ≈ 33 KB, the decoder (~1.7 KB), the encoder (~0.5 KB) and the
// telemetry buffer (7 channels × 16 fields × 8 B ≈ 0.9 KB). Give it static
// storage on a microcontroller. poll() itself uses under 1 KB of stack. The
// sizes are compile-time settings in config.h (ROBOSIM_RX_QUEUE_DEPTH,
// ROBOSIM_MAX_CHANNELS, ROBOSIM_MAX_TELEMETRY_FIELDS): about 4.5 KB with the
// Arduino Mega's 4 messages and 2 channels. stats() counts anything that hit
// a limit. A smaller queue still keeps STOP ahead of the messages queued with
// it; only a burst of more than kQueueDepth messages in one poll() gets its
// oldest handled before a STOP that comes after them.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "channel/Channel.h"
#include "channel/IChannel.h"
#include "config.h"
#include "device/ChannelInfo.h"
#include "device/IBoard.h"
#include "device/ITransport.h"
#include "protocol/protocol.h"

namespace robosim {

/// Counters, for diagnostics and tests.
struct DeviceStats {
  uint32_t received;      ///< valid messages from the host (the decoder counts the dropped ones)
  uint32_t sent;          ///< lines written whole
  uint32_t write_errors;  ///< lines the transport didn't take whole
  uint32_t too_long;      ///< replies that didn't fit one line and weren't sent
  uint32_t queue_full;    ///< messages handled before reading on, because the queue was full
  uint32_t telemetry;     ///< TELEMETRY frames sent
  uint32_t watchdog;      ///< watchdog trips
};

/// The Fault for a §6 code ("FOLLOWING_ERROR" → Fault::FollowingError), for
/// test hooks like the PC build's `fault <CODE> <ch>`. false for an unknown code.
bool faultFromCode(const char* code, Fault* out);

static_assert(config::kMaxTelemetryFields <= protocol::kMaxTelemetryFieldsInMessage,
              "more telemetry fields than one SET_TELEMETRY line can list");

class RoboSimDevice {
 public:
  /// Messages waiting to be handled. STOP never waits (§5).
  static constexpr size_t kQueueDepth = config::kRxQueueDepth;
  /// Array bound. The real limit is the line size: STATUS and TELEMETRY must
  /// fit one line (§5), checked by addChannel() (7 channels fit).
  static constexpr size_t kMaxChannels = config::kMaxChannels;
  /// SET_TELEMETRY `fields` entries kept (repeats allowed); more → NACK CONFIG.
  static constexpr size_t kMaxTelemetryFields = config::kMaxTelemetryFields;
  /// poll() reads at most this many bytes, so it always returns.
  static constexpr size_t kMaxBytesPerPoll = 8192;
  static constexpr uint32_t kDefaultWatchdogMs = 250;
  static constexpr uint32_t kDefaultMaxTelemetryHz = 500;
  /// CAPABILITIES `features` entries sent, "pid_tuning" included.
  static constexpr size_t kMaxFeatures = 16;

  /// `name`, `board` and `fw` go into HELLO_ACK (`device`, `board`, `fw`).
  /// The strings must outlive the device.
  RoboSimDevice(const char* name, const char* board, const char* fw);
  RoboSimDevice(const RoboSimDevice&) = delete;
  RoboSimDevice& operator=(const RoboSimDevice&) = delete;

  // --- set-up, before begin() --------------------------------------------------
  /// Add the next channel (`ch` = 0, 1, ... in call order). false: begin()
  /// was called, the table is full, STATUS / TELEMETRY wouldn't fit one
  /// line with one more channel, or `info.gains` breaks its rules
  /// (ChannelInfo.h). The channel must outlive the device.
  bool addChannel(IChannel& channel, const ChannelInfo& info = ChannelInfo::defaults());
  /// CAPABILITIES `watchdog_ms` (> 0). Default 250.
  void setWatchdogMs(uint32_t ms);
  /// CAPABILITIES `max_telemetry_hz` (> 0). Default 500.
  void setMaxTelemetryHz(uint32_t hz);
  /// CAPABILITIES `features`. Default {"set_zero"}. The list must outlive the
  /// device. "pid_tuning" is added when a channel lists `gains` (up to
  /// kMaxFeatures in all), and SET_GAINS is answered when it is there.
  void setFeatures(protocol::StringList features);
  /// Start: Channel::begin() on every channel (motors off, SAFETY.md rule 1),
  /// the clock starts (uptime_ms, t_us). false: no channel, or called twice.
  bool begin(ITransport& transport, IBoard& board);

  // --- running -----------------------------------------------------------------
  /// The protocol thread's work, as often as possible (every ≤ 1 ms keeps the
  /// watchdog and telemetry timing to ±1 ms):
  /// 1. read the bytes available and decode them. Messages are queued, except
  ///    STOP, which is handled at once: queued SET_POSITION, SET_VELOCITY and
  ///    ENABLE for the stopped channels are dropped and answered NACK STOPPED;
  /// 2. handle the queued messages in order;
  /// 3. the E-stop input, then faults the channels latched (FAULT, once each);
  /// 4. the watchdog;
  /// 5. one TELEMETRY frame when due.
  void poll();
  /// One control tick of `dt` seconds: Channel::update() on every channel,
  /// under the board lock. Call it at a fixed rate (1 kHz).
  void controlTick(float dt);

  // --- hooks (protocol thread) ---------------------------------------------------
  /// Raise a fault as the hardware would (the PC build's `fault <CODE> <ch>`):
  /// the channel does the fault's §6 action and latches it, and FAULT is sent
  /// at once. `ch` < 0: every channel, one FAULT without `ch`. Not for ESTOP
  /// (that comes from IBoard::estopActive()) or Fault::None.
  /// false: no such channel or fault.
  bool injectFault(Fault code, int ch, const char* msg = nullptr);

  // --- state (protocol thread) ---------------------------------------------------
  size_t channelCount() const { return count_; }
  /// Take the board lock around calls on it if controlTick() runs elsewhere.
  IChannel& channel(size_t i) { return *channels_[i].channel; }
  /// Whether SET_GAINS is answered: `features` lists "pid_tuning", given or
  /// added because a channel lists `gains`.
  bool pidTuning() const;
  /// Whether `features` lists "dual_encoder", given or added because a
  /// channel lists `encoder2` (Phase 7, ROBOSIM_DUAL_ENCODER).
  bool dualEncoder() const;
  /// Whether the `features` given to setFeatures() list `feature`
  /// ("get_gains" and "test_move" turn GET_GAINS and TEST_MOVE on).
  bool hasFeature(const char* feature) const;
  /// The E-stop input as of the last poll().
  bool estopActive() const { return estop_; }
  /// idle / enabled / fault / estop, as STATUS reports it.
  protocol::DeviceState state();
  bool watchdogArmed() const { return watchdog_armed_; }
  uint32_t telemetryRate() const { return telemetry_hz_; }
  uint32_t watchdogMs() const { return watchdog_ms_; }
  /// The encoding of the link: json0 until SET_ENCODING bin1 is ACKed.
  protocol::Encoding encoding() const { return decoder_.encoding(); }
  uint64_t uptimeUs() const;
  const DeviceStats& stats() const { return stats_; }
  const protocol::DecoderStats& decoderStats() const { return decoder_.stats(); }

 private:
  struct Slot {
    IChannel* channel;
    ChannelInfo info;
  };

  // Receive
  void readInput();
  void onMessage(const protocol::HostMessage& m);
  void onDropped(const protocol::DroppedLine& d);
  void enqueue(const protocol::HostMessage& m);
  void handleQueued();
  void handle(const protocol::HostMessage& m);

  // Handlers
  void onHello(const protocol::HostMessage& m);
  void onGetCapabilities(const protocol::HostMessage& m);
  void onGetStatus(const protocol::HostMessage& m);
  void onConfigureJoint(const protocol::HostMessage& m);
  void onEnable(const protocol::HostMessage& m);
  void onDisable(const protocol::HostMessage& m);
  void onSetPosition(const protocol::HostMessage& m);
  void onSetVelocity(const protocol::HostMessage& m);
  void onGetFeedback(const protocol::HostMessage& m);
  void onSetTelemetry(const protocol::HostMessage& m);
  void onStop(const protocol::HostMessage& m);
  void onClearFault(const protocol::HostMessage& m);
  void onSetZero(const protocol::HostMessage& m);
  void onSetGains(const protocol::HostMessage& m);
  void onSetEncoding(const protocol::HostMessage& m);
  void onGetGains(const protocol::HostMessage& m);
  void onTestMove(const protocol::HostMessage& m);

  // Encoding (ADR-0020)
  void useEncoding(protocol::Encoding encoding);
  /// Back to v0: after the watchdog (`newline`: a lone '\n' first, so a
  /// host's v0 decoder starts clean) or for a new TCP client (no newline).
  void backToV0(bool newline);
  /// A new TCP client: a new session, in v0.
  void checkNewClient();

  // Periodic work
  void checkEstop();
  void reportChannelFaults();
  /// TEST_MOVE_DONE for each TEST_MOVE that ended (Phase 7), after the FAULTs.
  void reportTestMoves();
  void checkWatchdog();
  void sendTelemetry();
  void setTelemetry(uint32_t rate_hz, const protocol::TelemetryField* fields, uint8_t count);

  // Faults
  /// Latch `code` on the channels (all when ch < 0) with its §6 action, and
  /// send one FAULT. Under the lock, faults the channels had latched but not
  /// reported yet are reported first; the new latch isn't reported twice.
  void raiseDeviceFault(Fault code, int ch, bool enabled_only, const char* msg);
  /// Collect (under the lock) the channels' unreported faults.
  size_t takeNewFaults(Fault* codes, uint8_t* chans);
  void sendFaults(const Fault* codes, const uint8_t* chans, size_t n);

  // Replies
  bool validChannel(uint16_t re, uint8_t ch);
  bool validChannel(uint16_t re, const protocol::OptionalChannel& ch);
  void sendAck(uint16_t re);
  void sendNack(uint16_t re, const char* code, const char* msg);
  void sendResult(uint16_t re, Result r, size_t ch, Fault fault, const char* limit_msg);
  void sendFault(bool has_ch, uint8_t ch, const char* code, const char* msg);
  void send(size_t length);
  protocol::DeviceState stateLocked() const;
  bool fitsOneLine(size_t channels);

  const char* name_;
  const char* board_name_;
  const char* fw_;
  ITransport* transport_ = nullptr;
  IBoard* board_ = nullptr;
  bool begun_ = false;

  Slot channels_[kMaxChannels] = {};
  size_t count_ = 0;
  uint32_t watchdog_ms_ = kDefaultWatchdogMs;
  uint32_t max_telemetry_hz_ = kDefaultMaxTelemetryHz;
  protocol::StringList features_;

  protocol::Json0Decoder decoder_;
  protocol::Json0Encoder encoder_;

  // Received messages waiting to be handled: a ring.
  protocol::HostMessage queue_[kQueueDepth];
  size_t queue_head_ = 0;
  size_t queue_count_ = 0;

  uint64_t t0_ = 0;   // begin()
  uint64_t now_ = 0;  // this poll()

  uint8_t clients_ = 0;  // ITransport::clients() as last seen (its low byte: enough to see it change)

  bool watchdog_armed_ = false;
  uint64_t last_rx_ = 0;

  bool estop_ = false;

  uint32_t telemetry_hz_ = 0;
  uint8_t telemetry_field_count_ = 0;
  protocol::TelemetryField telemetry_fields_[kMaxTelemetryFields] = {};
  uint64_t telemetry_start_ = 0;
  uint64_t telemetry_n_ = 0;  // frames since telemetry_start_
  double telemetry_values_[config::kTelemetryBufferValues] = {};

  DeviceStats stats_ = {};
};

}  // namespace robosim
