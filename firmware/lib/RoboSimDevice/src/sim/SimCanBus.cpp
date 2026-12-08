#include "SimCanBus.h"

#include "../odrive/CanSimple.h"

namespace robosim {

bool SimCanBus::Queue::push(const Pending& p) {
  if (count >= kQueueSize) {
    return false;
  }
  items[(head + count) % kQueueSize] = p;
  ++count;
  return true;
}

bool SimCanBus::Queue::pop(Pending* p) {
  if (count == 0) {
    return false;
  }
  *p = items[head];
  head = static_cast<uint16_t>((head + 1) % kQueueSize);
  --count;
  return true;
}

bool SimCanBus::attach(SimCanNode* node) {
  if (node == nullptr || node_count_ >= kMaxNodes) {
    return false;
  }
  nodes_[node_count_++] = node;
  return true;
}

bool SimCanBus::begin() {
  if (!begun_) {
    begun_ = true;
    stats_ = CanBusStats{};
  }
  return !bus_off_;
}

bool SimCanBus::lose(Rule& rule) {
  ++rule.counter;
  if (rule.drop_next > 0) {
    --rule.drop_next;
    return true;
  }
  return rule.drop_every > 0 && rule.counter % rule.drop_every == 0;
}

void SimCanBus::log(const CanFrame& frame, Direction dir, bool dropped) {
  LogEntry& e = log_[log_count_ % kLogSize];
  e.t_us = now_us_;
  e.frame = frame;
  e.dir = dir;
  e.dropped = dropped;
  ++log_count_;
}

bool SimCanBus::send(const CanFrame& frame) {
  if (!begun_ || bus_off_ || frame.len > 8 || to_nodes_.count >= kQueueSize) {
    ++stats_.tx_dropped;
    return false;
  }
  if (tx_model_.buffers > 0) {
    // Into the lowest free buffer, as an MCP2515 driver picks one; logged
    // when it goes on the wire.
    for (uint8_t i = 0; i < tx_model_.buffers; ++i) {
      if (tx_order_[i] == 0) {
        tx_frame_[i] = frame;
        tx_order_[i] = ++tx_seq_;
        ++stats_.sent;
        return true;
      }
    }
    ++stats_.tx_dropped;
    return false;
  }
  ++stats_.sent;
  const bool dropped = lose(host_rule_);
  log(frame, Direction::HostToNodes, dropped);
  if (!dropped) {
    to_nodes_.push(Pending{now_us_ + host_rule_.delay_us, frame});
  }
  return true;
}

bool SimCanBus::sendFromNode(const CanFrame& frame) {
  if (bus_off_ || frame.len > 8 || to_host_.count >= kQueueSize) {
    ++node_dropped_;
    return false;
  }
  const bool dropped = lose(node_rule_);
  log(frame, Direction::NodesToHost, dropped);
  if (!dropped) {
    to_host_.push(Pending{now_us_ + node_rule_.delay_us, frame});
  }
  return true;
}

bool SimCanBus::receive(CanFrame* frame) {
  if (rx_count_ == 0) {
    return false;
  }
  *frame = rx_[rx_head_];
  rx_head_ = static_cast<uint16_t>((rx_head_ + 1) % kRxSize);
  --rx_count_;
  ++stats_.received;
  return true;
}

void SimCanBus::deliver() {
  Pending p;
  while (to_nodes_.front() != nullptr && to_nodes_.front()->due_us <= now_us_) {
    to_nodes_.pop(&p);
    for (uint8_t i = 0; i < node_count_; ++i) {
      nodes_[i]->onFrame(p.frame);
    }
  }
  while (to_host_.front() != nullptr && to_host_.front()->due_us <= now_us_) {
    to_host_.pop(&p);
    if (!begun_) {
      continue;  // nobody listening: the controller isn't started
    }
    if (rx_count_ >= kRxSize) {
      ++stats_.rx_overruns;
      continue;
    }
    rx_[(rx_head_ + rx_count_) % kRxSize] = p.frame;
    ++rx_count_;
  }
}

void SimCanBus::stepNodes(float dt) {
  for (uint8_t i = 0; i < node_count_; ++i) {
    nodes_[i]->step(dt);
  }
}

void SimCanBus::advance(float dt) {
  if (!(dt > 0.0f)) {
    deliver();
    return;
  }
  now_s_frac_ += static_cast<double>(dt) * 1e6;
  const uint32_t whole = static_cast<uint32_t>(now_s_frac_);
  now_s_frac_ -= whole;
  if (tx_model_.buffers == 0) {
    now_us_ += whole;
    deliver();
    stepNodes(dt);
    return;
  }
  // The transmit buffers drain one frame per frame_us through the tick; the
  // nodes step up to each frame's end, then hear it.
  const uint32_t end = now_us_ + whole;
  float left = dt;
  for (int b = tx_held_ ? -1 : nextTxBuffer(); b >= 0; b = nextTxBuffer()) {
    const uint32_t start = wire_free_us_ > now_us_ ? wire_free_us_ : now_us_;
    const uint32_t done = start + tx_model_.frame_us;
    if (done > end) {
      break;
    }
    float step = static_cast<float>(done - now_us_) * 1e-6f;
    if (step > left) step = left;
    now_us_ = done;
    deliver();
    if (step > 0.0f) {
      stepNodes(step);
      left -= step;
    }
    transmit(static_cast<uint8_t>(b));
    wire_free_us_ = done;
  }
  now_us_ = end;
  deliver();
  if (left > 0.0f) {
    stepNodes(left);
  }
}

void SimCanBus::setTxModel(const TxModel& model) {
  tx_model_ = model;
  if (tx_model_.buffers > kMaxTxBuffers) tx_model_.buffers = kMaxTxBuffers;
  for (uint32_t& o : tx_order_) o = 0;
  wire_free_us_ = now_us_;
}

uint8_t SimCanBus::dropPending(uint32_t mask, uint32_t match) {
  uint8_t n = 0;
  for (uint8_t i = 0; i < tx_model_.buffers; ++i) {
    if (tx_order_[i] != 0 && !tx_frame_[i].extended && (tx_frame_[i].id & mask) == match) {
      tx_order_[i] = 0;
      ++n;
    }
  }
  return n;
}

uint8_t SimCanBus::txBusy() const {
  uint8_t n = 0;
  for (uint8_t i = 0; i < tx_model_.buffers; ++i) n += tx_order_[i] != 0 ? 1 : 0;
  return n;
}

int SimCanBus::nextTxBuffer() const {
  int pick = -1;
  for (int i = 0; i < tx_model_.buffers; ++i) {
    if (tx_order_[i] == 0) continue;
    if (tx_model_.highest_first) {
      pick = i;  // the highest busy one wins
    } else if (pick < 0 || tx_order_[i] < tx_order_[pick]) {
      pick = i;
    }
  }
  return pick;
}

void SimCanBus::transmit(uint8_t buffer) {
  const CanFrame frame = tx_frame_[buffer];
  tx_order_[buffer] = 0;
  const bool dropped = lose(host_rule_);
  log(frame, Direction::HostToNodes, dropped);
  if (!dropped) {
    for (uint8_t i = 0; i < node_count_; ++i) {
      nodes_[i]->onFrame(frame);
    }
  }
}

void SimCanBus::setDelayUs(uint32_t us, Applies to) {
  if (to != Applies::NodesToHost) host_rule_.delay_us = us;
  if (to != Applies::HostToNodes) node_rule_.delay_us = us;
}

void SimCanBus::dropNext(uint32_t n, Applies to) {
  if (to != Applies::NodesToHost) host_rule_.drop_next = n;
  if (to != Applies::HostToNodes) node_rule_.drop_next = n;
}

void SimCanBus::dropEvery(uint32_t n, Applies to) {
  if (to != Applies::NodesToHost) {
    host_rule_.drop_every = n;
    host_rule_.counter = 0;
  }
  if (to != Applies::HostToNodes) {
    node_rule_.drop_every = n;
    node_rule_.counter = 0;
  }
}

const SimCanBus::LogEntry& SimCanBus::logAt(uint32_t i) const {
  const uint32_t first = log_count_ > kLogSize ? log_count_ - kLogSize : 0;
  return log_[(first + i) % kLogSize];
}

double SimCanBus::busLoad(uint32_t from_us, uint32_t to_us, uint32_t bitrate) const {
  if (to_us <= from_us || bitrate == 0) {
    return 0.0;
  }
  uint64_t bits = 0;
  for (uint32_t i = 0; i < logSize(); ++i) {
    const LogEntry& e = logAt(i);
    if (!e.dropped && e.t_us >= from_us && e.t_us < to_us) {
      bits += cansimple::frameBits(e.frame);
    }
  }
  return static_cast<double>(bits) / (static_cast<double>(to_us - from_us) * 1e-6 * bitrate);
}

}  // namespace robosim
