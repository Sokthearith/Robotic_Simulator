// SimCanBus: an in-memory CAN bus for the native tests and native_device, with
// simulated nodes (SimODrive) on it, a frame log, and drop and delay injection.
//
// The host side (the code under test, e.g. ODriveChannel in P5-T11) sees it
// as an ICanBus. Simulated nodes implement SimCanNode and are attached with
// attach(); they answer through sendFromNode().
//
// Time is simulated: advance(dt) moves the bus clock, delivers the frames that
// are due (in the order they were sent, as on a real bus), then steps every
// node by dt. One advance(0.001f) per control tick runs the whole bench.
//
// No heap: the queues and the log are fixed arrays. The object is large
// (about 400 KB, the log), so it is meant for the PC: it compiles everywhere
// (tiny on AVR) but only the native builds make one.
#pragma once

#include <stdint.h>

#include "../can/ICanBus.h"

namespace robosim {

/// A simulated device on a SimCanBus.
class SimCanNode {
 public:
  virtual ~SimCanNode() = default;
  /// A frame from the host reached the node (every node sees every frame).
  virtual void onFrame(const CanFrame& frame) = 0;
  /// Advance the node's own time by `dt` seconds.
  virtual void step(float dt) = 0;
};

class SimCanBus : public ICanBus {
 public:
  /// Who sent a frame.
  enum class Direction : uint8_t {
    HostToNodes,
    NodesToHost,
  };
  /// Which frames a drop or delay setting applies to.
  enum class Applies : uint8_t {
    Both,
    HostToNodes,
    NodesToHost,
  };

  /// One logged frame. `t_us` is when it was sent (bus clock).
  struct LogEntry {
    uint32_t t_us;
    CanFrame frame;
    Direction dir;
    bool dropped;  ///< lost by drop injection: never delivered
  };

  static constexpr uint8_t kMaxNodes = 8;
#if defined(__AVR__)
  // A 16-bit address space can't even declare the PC sizes. Nothing on AVR
  // makes a SimCanBus; these only keep the library compiling there.
  static constexpr uint16_t kQueueSize = 4;
  static constexpr uint16_t kRxSize = 4;
  static constexpr uint32_t kLogSize = 4;
#else
  static constexpr uint16_t kQueueSize = 128;  ///< frames in flight per direction
  static constexpr uint16_t kRxSize = 64;      ///< frames waiting for the host's receive()
  static constexpr uint32_t kLogSize = 16384;  ///< the newest frames are kept
#endif

  SimCanBus() = default;
  SimCanBus(const SimCanBus&) = delete;
  SimCanBus& operator=(const SimCanBus&) = delete;

  /// Add a node (up to kMaxNodes). false: no room.
  bool attach(SimCanNode* node);

  // --- ICanBus (the host side) ------------------------------------------------
  bool begin() override;
  bool send(const CanFrame& frame) override;
  bool receive(CanFrame* frame) override;
  bool healthy() const override { return begun_ && !bus_off_; }
  CanBusStats stats() const override { return stats_; }

  // --- the nodes' side -----------------------------------------------------------
  /// A node puts a frame on the bus (to the host). false: the bus is off, or
  /// the queue is full (counted in nodeDropped()).
  bool sendFromNode(const CanFrame& frame);

  // --- the clock -------------------------------------------------------------------
  /// Move the clock by `dt` seconds: deliver what is due, then step the nodes.
  void advance(float dt);
  uint32_t nowUs() const { return now_us_; }

  // --- fault injection ---------------------------------------------------------------
  /// Frames take `us` microseconds from send to delivery (default 0: delivered
  /// at the next advance()).
  void setDelayUs(uint32_t us, Applies to = Applies::Both);
  /// Lose the next `n` frames sent in that direction.
  void dropNext(uint32_t n, Applies to = Applies::Both);
  /// Lose every `n`-th frame in that direction (0: off).
  void dropEvery(uint32_t n, Applies to = Applies::Both);
  /// Bus off: send() and sendFromNode() fail, healthy() is false.
  void setBusOff(bool off) { bus_off_ = off; }

  // --- the host controller's transmit buffers (optional, P5-T11) ----------------------
  /// A bounded controller, like an MCP2515: `buffers` transmit buffers
  /// (send() refuses when all are full), one frame on the wire every
  /// `frame_us` (frames reach the nodes spread over the tick, the nodes
  /// stepping in between), and with `highest_first` the busy buffer with the
  /// highest number goes first (the MCP2515's rule for equal priorities),
  /// else the oldest. buffers 0 (the default): unbounded, every frame
  /// delivered at the next advance(), in order.
  struct TxModel {
    uint8_t buffers = 0;
    uint32_t frame_us = 0;
    bool highest_first = false;
  };
  static constexpr uint8_t kMaxTxBuffers = 8;
  void setTxModel(const TxModel& model);
  /// Frames waiting in the transmit buffers (always 0 without a TxModel).
  uint8_t txBusy() const;
  /// With a TxModel: true holds every frame in its buffer, as a controller
  /// does when no node acknowledges (every drive unpowered): it retries
  /// forever and nothing leaves.
  void setTxHeld(bool held) { tx_held_ = held; }
  /// With a TxModel: drops the matching frames still in the transmit
  /// buffers (a controller's abort).
  uint8_t dropPending(uint32_t mask, uint32_t match) override;

  // --- the log -------------------------------------------------------------------------
  /// Logged frames (at most kLogSize, the newest), oldest first.
  uint32_t logSize() const { return log_count_ < kLogSize ? log_count_ : kLogSize; }
  const LogEntry& logAt(uint32_t i) const;
  /// Frames logged since the start (may exceed logSize()).
  uint32_t logTotal() const { return log_count_; }
  void clearLog() { log_count_ = 0; }
  /// The share of the bus the logged, not dropped, frames sent in
  /// [from_us, to_us) used at `bitrate` bit/s (cansimple::frameBits, worst-case
  /// stuffing). 0..1 and more when overloaded.
  double busLoad(uint32_t from_us, uint32_t to_us, uint32_t bitrate) const;
  /// Frames nodes couldn't queue.
  uint32_t nodeDropped() const { return node_dropped_; }

 private:
  struct Pending {
    uint32_t due_us;
    CanFrame frame;
  };
  struct Queue {
    Pending items[kQueueSize];
    uint16_t head = 0;
    uint16_t count = 0;
    bool push(const Pending& p);
    bool pop(Pending* p);
    const Pending* front() const { return count ? &items[head] : nullptr; }
  };
  struct Rule {
    uint32_t delay_us = 0;
    uint32_t drop_next = 0;
    uint32_t drop_every = 0;
    uint32_t counter = 0;
  };

  bool lose(Rule& rule);
  void log(const CanFrame& frame, Direction dir, bool dropped);
  void deliver();
  void stepNodes(float dt);
  /// The transmit buffer to send next, or -1.
  int nextTxBuffer() const;
  void transmit(uint8_t buffer);

  SimCanNode* nodes_[kMaxNodes] = {};
  uint8_t node_count_ = 0;
  Queue to_nodes_;
  Queue to_host_;
  CanFrame rx_[kRxSize];
  uint16_t rx_head_ = 0;
  uint16_t rx_count_ = 0;
  Rule host_rule_;
  Rule node_rule_;
  LogEntry log_[kLogSize];
  uint32_t log_count_ = 0;
  uint32_t now_us_ = 0;
  double now_s_frac_ = 0.0;  ///< sub-microsecond remainder of advance()
  CanBusStats stats_{};
  TxModel tx_model_;
  CanFrame tx_frame_[kMaxTxBuffers];
  uint32_t tx_order_[kMaxTxBuffers] = {};  ///< when each was filled (0: free)
  uint32_t tx_seq_ = 0;
  uint32_t wire_free_us_ = 0;
  bool tx_held_ = false;
  uint32_t node_dropped_ = 0;
  bool begun_ = false;
  bool bus_off_ = false;
};

}  // namespace robosim
