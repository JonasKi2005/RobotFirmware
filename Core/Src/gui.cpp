#include "gui.h"
#include "tmc5240.h"
#include <cstdint>

extern UART_HandleTypeDef hlpuart1;

namespace {
constexpr uint8_t CRC_POLY = 0x07;

/// Abort a transmit that the DMA never finished; 256 bytes need 22 ms.
constexpr uint32_t TX_TIMEOUT_MS = 100;

/**
 * @brief Stores a 32-bit field of a frame, little endian.
 * @param out:   first of the four destination bytes
 * @param value: value to store
 */
void put32(uint8_t *out, uint32_t value) {
  out[0] = static_cast<uint8_t>(value);
  out[1] = static_cast<uint8_t>(value >> 8);
  out[2] = static_cast<uint8_t>(value >> 16);
  out[3] = static_cast<uint8_t>(value >> 24);
}
} // namespace

/* ------------------------------------------------------------------ */
/* Start-up                                                           */
/* ------------------------------------------------------------------ */

bool GuiUartDriver::init(TmcManager &mgr) {
  mgr_ = &mgr;

  rx_head_ = 0;
  rx_tail_ = 0;
  rx_error_ = false;
  frame_len_ = 0;

  tx_head_ = 0;
  tx_tail_ = 0;
  tx_inflight_ = 0;
  tx_done_ = false;
  tx_busy_ = false;

  next_status_ = HAL_GetTick() + STATUS_PERIOD_MS;
  return arm_rx();
}

bool GuiUartDriver::arm_rx() {
  /* Circular DMA: the transfer never completes, the ISR only reports how far
   * the controller has written. The half-transfer interrupt stays enabled —
   * unlike on the TMC bus it is a useful wake-up here, because a host that
   * streams without gaps produces no idle line. */
  return HAL_UARTEx_ReceiveToIdle_DMA(&hlpuart1, rx_buf_, RX_BUF_LEN) == HAL_OK;
}

/* ------------------------------------------------------------------ */
/* Main-loop entry point                                              */
/* ------------------------------------------------------------------ */

void GuiUartDriver::service() {
  if (rx_error_) {
    rx_error_ = false;
    recover_rx();
  }

  drain_rx();
  publish_status();
  pump_tx();
}

/* ------------------------------------------------------------------ */
/* Receive path                                                       */
/* ------------------------------------------------------------------ */

void GuiUartDriver::drain_rx() {
  /* The DMA never stops, so a main loop that stalls for longer than a full
   * buffer takes to fill — 64 bytes, 5.5 ms at 115200 — silently loses the
   * oldest bytes. The parser then resyncs on the next intact frame. */
  const uint16_t head = rx_head_;
  if (head == rx_tail_) {
    return;
  }

  __DMB(); // rx_buf_ was filled by DMA; order the reads after the index

  while (rx_tail_ != head) {
    parse_byte(rx_buf_[rx_tail_]);
    rx_tail_ = static_cast<uint16_t>((rx_tail_ + 1U) & (RX_BUF_LEN - 1U));
  }
}

void GuiUartDriver::parse_byte(uint8_t byte) {
  if (frame_len_ == 0U && byte != CMD_SYNC) {
    return; // still scanning for a header
  }

  frame_[frame_len_++] = byte;
  if (frame_len_ < CMD_LEN) {
    return;
  }

  if (frame_[CMD_LEN - 1U] == gui_crc8(frame_, CMD_LEN - 1U)) {
    handle_frame();
    frame_len_ = 0;
    return;
  }

  /* The sync byte was payload, not a header. Report once per rejected frame
   * and look for the next candidate inside the bytes already buffered. */
  send_event(EVT_BAD_CRC, 0);
  resync();
}

void GuiUartDriver::resync() {
  uint8_t start = 1;
  while (start < CMD_LEN && frame_[start] != CMD_SYNC) {
    ++start;
  }

  frame_len_ = static_cast<uint8_t>(CMD_LEN - start); // 0 when none was found
  for (uint8_t i = 0; i < frame_len_; i++) {
    frame_[i] = frame_[start + i];
  }
}

void GuiUartDriver::handle_frame() {
  const uint8_t node = frame_[1];
  const uint8_t opcode = frame_[2];
  const uint16_t value =
      static_cast<uint16_t>(static_cast<uint16_t>(frame_[3]) |
                            (static_cast<uint16_t>(frame_[4]) << 8));

  if (!TmcManager::valid_node(node)) {
    send_event(EVT_BAD_NODE, node);
    return;
  }

  switch (opcode) {
  case MV:
  case SP:
  case DR:
  case EN:
  case DI:
  case CU:
  case VM:
  case AC:
    break;
  default:
    send_event(EVT_BAD_CMD, opcode);
    return;
  }

  const cmd_t cmd{node, static_cast<CmdType>(opcode), value};
  if (mgr_ != nullptr) {
    mgr_->update(&cmd);
  }
}

void GuiUartDriver::recover_rx() {
  HAL_UART_AbortReceive(&hlpuart1);

  /* The DMA restarts at the beginning of the buffer, and whatever was in
   * flight when the error hit cannot be trusted. */
  rx_head_ = 0;
  rx_tail_ = 0;
  frame_len_ = 0;

  arm_rx();
  send_event(EVT_UART_ERROR, 0);
}

/* ------------------------------------------------------------------ */
/* Transmit path                                                      */
/* ------------------------------------------------------------------ */

void GuiUartDriver::publish_status() {
  if (mgr_ == nullptr) {
    return;
  }
  if (static_cast<int32_t>(HAL_GetTick() - next_status_) < 0) {
    return;
  }

  /* Absolute, not incremental: a late pass must not make the next rounds
   * bunch up to catch the schedule back up. */
  next_status_ = HAL_GetTick() + STATUS_PERIOD_MS;

  /* Tell the host how much it missed before feeding it more. */
  if (dropped_ != reported_dropped_) {
    const uint32_t lost = dropped_ - reported_dropped_;
    if (send_event(EVT_TX_OVERRUN,
                   lost > 255U ? 255U : static_cast<uint8_t>(lost))) {
      reported_dropped_ = dropped_;
    }
  }

  uint8_t frame[STATUS_LEN];
  for (uint8_t node = 0; node < DRV_COUNT; node++) {
    build_status(node, frame);
    if (!queue(frame, STATUS_LEN)) {
      break; // ring full, drop the rest of this round instead of half frames
    }
  }
}

void GuiUartDriver::build_status(uint8_t node, uint8_t *out) const {
  const tmc5240_t &drv = mgr_->state(node);

  uint8_t flags = 0;
  if (drv.direction) {
    flags |= FLAG_DIRECTION;
  }
  if (drv.should_stop) {
    flags |= FLAG_STOPPING;
  }
  if (drv.vzero) {
    flags |= FLAG_VZERO;
  }
  if (drv.position_reached) {
    flags |= FLAG_POSITION_REACHED;
  }
  if (drv.velocity_reached) {
    flags |= FLAG_VELOCITY_REACHED;
  }
  if (drv.enabled) {
    flags |= FLAG_ENABLED;
  }
  if (drv.fault) {
    flags |= FLAG_FAULT;
  }
  if (drv.comm_ok) {
    flags |= FLAG_COMM_OK;
  }

  out[0] = STATUS_SYNC;
  out[1] = node;
  out[2] = flags;
  put32(&out[3], static_cast<uint32_t>(drv.XACTUAL));
  put32(&out[7], drv.DRV_STATUS);
  put32(&out[11], drv.RAMP_STAT);
  out[STATUS_LEN - 1U] = gui_crc8(out, STATUS_LEN - 1U);
}

bool GuiUartDriver::send_event(uint8_t code, uint8_t detail) {
  uint8_t frame[EVENT_LEN];

  frame[0] = EVENT_SYNC;
  frame[1] = code;
  frame[2] = detail;
  frame[EVENT_LEN - 1U] = gui_crc8(frame, EVENT_LEN - 1U);

  return queue(frame, EVENT_LEN);
}

bool GuiUartDriver::queue(const uint8_t *data, uint8_t len) {
  /* tx_tail_ only moves in pump_tx(), i.e. in this same context, so the free
   * count cannot shrink under us. */
  const uint16_t used = static_cast<uint16_t>(tx_head_ - tx_tail_);
  if (static_cast<uint16_t>(TX_BUF_LEN - used) < len) {
    ++dropped_;
    return false;
  }

  for (uint8_t i = 0; i < len; i++) {
    tx_buf_[(tx_head_ + i) & (TX_BUF_LEN - 1U)] = data[i];
  }
  tx_head_ = static_cast<uint16_t>(tx_head_ + len); // publish last
  return true;
}

void GuiUartDriver::pump_tx() {
  if (tx_busy_) {
    if (tx_done_) {
      tx_done_ = false;
      tx_tail_ = static_cast<uint16_t>(tx_tail_ + tx_inflight_);
      tx_inflight_ = 0;
      tx_busy_ = false;
    } else if (static_cast<int32_t>(HAL_GetTick() - tx_deadline_) >= 0) {
      /* The DMA stalled. Throw the transfer away rather than wedging the link
       * for good — the next status round replaces the lost frames. */
      HAL_UART_AbortTransmit(&hlpuart1);
      tx_tail_ = static_cast<uint16_t>(tx_tail_ + tx_inflight_);
      tx_inflight_ = 0;
      tx_busy_ = false;
      ++dropped_;
    } else {
      return; // still on the wire
    }
  }

  const uint16_t count = static_cast<uint16_t>(tx_head_ - tx_tail_);
  if (count == 0U) {
    return;
  }

  /* The DMA needs one contiguous block, so a wrap is sent as two transfers. */
  const uint16_t start = tx_tail_ & (TX_BUF_LEN - 1U);
  uint16_t chunk = static_cast<uint16_t>(TX_BUF_LEN - start);
  if (chunk > count) {
    chunk = count;
  }

  if (HAL_UART_Transmit_DMA(&hlpuart1, &tx_buf_[start], chunk) != HAL_OK) {
    return; // busy or not ready, retry next pass
  }

  tx_inflight_ = chunk;
  tx_deadline_ = HAL_GetTick() + TX_TIMEOUT_MS;
  tx_busy_ = true;
}

/* ------------------------------------------------------------------ */
/* ISR callbacks                                                      */
/* ------------------------------------------------------------------ */

void GuiUartDriver::on_Rx_event(uint16_t pos) {
  /* In circular mode the HAL reports the absolute write position, and passes
   * RX_BUF_LEN instead of 0 when the buffer has just wrapped. */
  rx_head_ = static_cast<uint16_t>(pos & (RX_BUF_LEN - 1U));
}

void GuiUartDriver::on_Tx_event() { tx_done_ = true; }

void GuiUartDriver::on_error_event() {
  /* Aborting here would run inside the ISR that is still unwinding the error;
   * service() restarts reception instead. */
  rx_error_ = true;
}

/* ------------------------------------------------------------------ */
/* CRC                                                                */
/* ------------------------------------------------------------------ */

uint8_t GuiUartDriver::gui_crc8(const uint8_t *data, uint8_t len) {
  uint8_t crc = 0;
  for (uint8_t i = 0; i < len; i++) {
    uint8_t b = data[i];
    for (uint8_t j = 0; j < 8; j++) {
      if ((crc >> 7) ^ (b & 0x01U)) {
        crc = static_cast<uint8_t>((crc << 1) ^ CRC_POLY);
      } else {
        crc = static_cast<uint8_t>(crc << 1);
      }
      b >>= 1;
    }
  }
  return crc;
}
