#include "tmc_uart_driver.h"
#include <cstddef>
#include <cstdint>

extern UART_HandleTypeDef huart1;

namespace {
constexpr uint8_t SYNC = 0x05;
constexpr uint8_t WRITE_FLAG = 0x80;
constexpr uint8_t MASTER_ADDR = 0xFF;
constexpr uint8_t CRC_POLY = 0x07;
constexpr uint32_t TIMEOUT_MS = 5;
} // namespace

/* ------------------------------------------------------------------ */
/* Queue                                                              */
/* ------------------------------------------------------------------ */

bool TmcUartDriver::submit(const TmcRequest &r) {
  if (static_cast<uint8_t>(tail_ - head_) >= QUEUE_LEN) {
    ++dropped_;
    return false;
  }
  queue_[tail_ & (QUEUE_LEN - 1U)] = r;
  tail_ = static_cast<uint8_t>(tail_ + 1U); // publish last
  return true;
}

void TmcUartDriver::complete(bool ok, uint32_t value) {
  // Copy out and pop *before* the callback: it may submit() again, and a full
  // queue would otherwise overwrite the slot while the callback still reads it.
  const TmcRequest done = queue_[head_ & (QUEUE_LEN - 1U)];
  head_ = static_cast<uint8_t>(head_ + 1U);
  busy_ = false;

  if (done.cb != nullptr) {
    done.cb(done.ctx, ok, value, done.node);
  }
}

/* ------------------------------------------------------------------ */
/* Main-loop entry point                                              */
/* ------------------------------------------------------------------ */

void TmcUartDriver::service() {
  poll(); // fails the transfer if the deadline has passed

  if (!busy_) {
    if (head_ == tail_)
      return; // nothing queued

    const TmcRequest &r = queue_[head_ & (QUEUE_LEN - 1U)];
    const HAL_StatusTypeDef st = r.is_read
                                     ? start_read(r.node, r.reg)
                                     : start_write(r.node, r.reg, r.value);
    if (st != HAL_OK) {
      complete(false, 0U); // could not even start — report and move on
      return;
    }
    busy_ = true;
    return; // give the transfer a pass to make progress
  }

  switch (state_) {
  case State::uart_done: {
    __DMB(); // rx_buf_ was filled by DMA; order the reads after the flag
    uint32_t value = 0U;
    bool ok = true;
    if (queue_[head_ & (QUEUE_LEN - 1U)].is_read) {
      ok = take_reply(&value); // also returns the state machine to idle
    } else {
      reset();
    }
    complete(ok, value);
    break;
  }

  case State::uart_error:
    reset();
    complete(false, 0U);
    break;

  default:
    break; // uart_tx / uart_rx: still in flight
  }
}

/* ------------------------------------------------------------------ */
/* Blocking helpers (start-up configuration only)                     */
/* ------------------------------------------------------------------ */

bool TmcUartDriver::write_blocking(uint8_t node, TmcReg reg, uint32_t data) {
  if (busy_)
    return false;
  if (start_write(node, reg, data) != HAL_OK)
    return false;

  State s;
  do {
    poll();
    s = state_;
  } while (s == State::uart_rx || s == State::uart_tx);

  reset();
  return s == State::uart_done;
}

bool TmcUartDriver::read_blocking(uint8_t node, TmcReg reg,
                                  uint32_t *data_out) {
  if (busy_)
    return false;
  if (start_read(node, reg) != HAL_OK)
    return false;

  State s;
  do {
    poll();
    s = state_;
  } while (s == State::uart_tx || s == State::uart_rx);

  if (s == State::uart_error) {
    reset();
    return false;
  }

  __DMB();
  return take_reply(data_out);
}

/* ------------------------------------------------------------------ */
/* Transfer plumbing                                                  */
/* ------------------------------------------------------------------ */

bool TmcUartDriver::take_reply(uint32_t *out) {
  if (state_ != State::uart_done)
    return false;

  const bool ok =
      (rx_len_ == DATAGRAM_LEN) && (rx_buf_[0] == SYNC) &&
      (rx_buf_[1] == MASTER_ADDR) &&
      (rx_buf_[DATAGRAM_LEN - 1U] == tmc_crc8(rx_buf_, DATAGRAM_LEN - 1U));

  if (ok && out != nullptr) {
    *out = (static_cast<uint32_t>(rx_buf_[3]) << 24) |
           (static_cast<uint32_t>(rx_buf_[4]) << 16) |
           (static_cast<uint32_t>(rx_buf_[5]) << 8) |
           static_cast<uint32_t>(rx_buf_[6]);
  }

  state_ = State::uart_idle;
  return ok;
}

void TmcUartDriver::on_Tx_event() {
  if (!expect_reply_) {
    HAL_HalfDuplex_EnableReceiver(&huart1);
    state_ = State::uart_done;
    return;
  }

  state_ = State::uart_rx;
  HAL_HalfDuplex_EnableReceiver(&huart1);
  HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rx_buf_, DATAGRAM_LEN);
  __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);
}

void TmcUartDriver::on_Rx_event(uint16_t size) {
  rx_len_ = size;
  state_ = (size == DATAGRAM_LEN) ? State::uart_done : State::uart_error;
}

void TmcUartDriver::on_error_event() {
  HAL_UART_Abort(&huart1);
  state_ = State::uart_error;
}

void TmcUartDriver::reset() { state_ = State::uart_idle; }

void TmcUartDriver::poll() {
  const State s = state_;
  if (s != State::uart_tx && s != State::uart_rx)
    return;

  if (static_cast<int32_t>(HAL_GetTick() - deadline_) < 0)
    return;

  HAL_UART_Abort(&huart1);
  state_ = State::uart_error;
}

HAL_StatusTypeDef TmcUartDriver::start_read(uint8_t node, TmcReg reg) {
  if (state_ != State::uart_idle)
    return HAL_BUSY;

  tx_buf_[0] = SYNC;
  tx_buf_[1] = node;
  tx_buf_[2] = static_cast<uint8_t>(reg) & 0x7FU;
  tx_buf_[3] = tmc_crc8(tx_buf_, READ_REQUEST_LEN - 1U);

  begin(true);

  HAL_HalfDuplex_EnableTransmitter(&huart1);
  const HAL_StatusTypeDef st =
      HAL_UART_Transmit_DMA(&huart1, tx_buf_, READ_REQUEST_LEN);
  if (st != HAL_OK)
    state_ = State::uart_idle;
  return st;
}

HAL_StatusTypeDef TmcUartDriver::start_write(uint8_t node, TmcReg reg,
                                             uint32_t data) {
  if (state_ != State::uart_idle)
    return HAL_BUSY;

  tx_buf_[0] = SYNC;
  tx_buf_[1] = node;
  tx_buf_[2] = static_cast<uint8_t>(reg) | WRITE_FLAG;
  tx_buf_[3] = static_cast<uint8_t>(data >> 24);
  tx_buf_[4] = static_cast<uint8_t>(data >> 16);
  tx_buf_[5] = static_cast<uint8_t>(data >> 8);
  tx_buf_[6] = static_cast<uint8_t>(data);
  tx_buf_[7] = tmc_crc8(tx_buf_, DATAGRAM_LEN - 1U);

  begin(false);

  HAL_HalfDuplex_EnableTransmitter(&huart1);
  const HAL_StatusTypeDef st =
      HAL_UART_Transmit_DMA(&huart1, tx_buf_, DATAGRAM_LEN);
  if (st != HAL_OK)
    state_ = State::uart_idle;
  return st;
}

void TmcUartDriver::begin(bool reply_expected) {
  rx_len_ = 0;
  expect_reply_ = reply_expected;
  deadline_ = HAL_GetTick() + TIMEOUT_MS;
  state_ = State::uart_tx;
}

uint8_t TmcUartDriver::tmc_crc8(const uint8_t *data, uint8_t len) {
  uint8_t crc = 0;
  for (size_t i = 0; i < len; i++) {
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