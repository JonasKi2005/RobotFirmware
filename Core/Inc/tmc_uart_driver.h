#ifndef TMC_UART_DRIVER_H
#define TMC_UART_DRIVER_H

#include "main.h"
#include <cstdint>

enum class TmcReg : uint8_t {
  GCONF = 0x00,
  GSTAT = 0x01,
  IFCNT = 0x02,
  NODECONF = 0x03,
  IOIN = 0x04,
  X_COMPARE = 0x05,
  X_COMPARE_REPEAT = 0x06,
  DRV_CONF = 0x0A,
  GLOBAL_SCALER = 0x0B,
  IHOLD_IRUN = 0x10,
  TPOWERDOWN = 0x11,
  TSTEP = 0x12,
  TPWMTHRS = 0x13,
  TCOOLTHRS = 0x14,
  THIGH = 0x15,
  RAMPMODE = 0x20,
  XACTUAL = 0x21,
  VACTUAL = 0x22,
  VSTART = 0x23,
  A1 = 0x24,
  V1 = 0x25,
  AMAX = 0x26,
  VMAX = 0x27,
  DMAX = 0x28,
  TVMAX = 0x29,
  D1 = 0x2A,
  VSTOP = 0x2B,
  TZEROWAIT = 0x2C,
  XTARGET = 0x2D,
  V2 = 0x2E,
  A2 = 0x2F,
  D2 = 0x30,
  VDCMIN = 0x33,
  SW_MODE = 0x34,
  RAMP_STAT = 0x35,
  XLATCH = 0x36,
  ENCMODE = 0x38,
  X_ENC = 0x39,
  ENC_CONST = 0x3A,
  ENC_STATUS = 0x3B,
  ENC_LATCH = 0x3C,
  ENC_DEVIATION = 0x3D,
  VIRTUAL_STOP_L = 0x3E,
  VIRTUAL_STOP_R = 0x3F,
  ADC_VSUPPLY_AIN = 0x50,
  ADC_TEMP = 0x51,
  OTW_OV_VTH = 0x52,
  MSLUT_0 = 0x60,
  MSLUT_1 = 0x61,
  MSLUT_2 = 0x62,
  MSLUT_3 = 0x63,
  MSLUT_4 = 0x64,
  MSLUT_5 = 0x65,
  MSLUT_6 = 0x66,
  MSLUT_7 = 0x67,
  MSLUTSEL = 0x68,
  MSLUTSTART = 0x69,
  MSCNT = 0x6A,
  MSCURACT = 0x6B,
  CHOPCONF = 0x6C,
  COOLCONF = 0x6D,
  DCCTRL = 0x6E,
  DRV_STATUS = 0x6F,
  PWMCONF = 0x70,
  PWM_SCALE = 0x71,
  PWM_AUTO = 0x72,
  SG4_THRS = 0x74,
  SG4_RESULT = 0x75,
  SG4_IND = 0x76,
};

/**
 * @brief Completion callback for a submitted request.
 *
 * Invoked from service(), i.e. main-loop context, never from an ISR.
 * It is safe to submit() a follow-up request from inside a callback.
 *
 * @param ctx:   opaque pointer supplied with the request
 * @param ok:    true if the transaction completed and (for reads) the reply
 *               passed the sync/address/CRC check
 * @param value: register contents for a read, 0 for a write or on failure
 * @param node:  node address the request was addressed to
 */
using TmcCallback = void (*)(void *ctx, bool ok, uint32_t value, uint8_t node);

struct TmcRequest {
  uint8_t node = 0;
  TmcReg reg = TmcReg::GCONF;
  uint32_t value = 0; ///< payload for a write, ignored for a read
  bool is_read = false;
  TmcCallback cb = nullptr;
  void *ctx = nullptr;
};

class TmcUartDriver {
public:
  static constexpr uint8_t MAX_DRV = 6;

  static TmcUartDriver &instance() {
    static TmcUartDriver inst;
    return inst;
  }

  TmcUartDriver(const TmcUartDriver &) = delete;
  TmcUartDriver &operator=(const TmcUartDriver &) = delete;
  TmcUartDriver(TmcUartDriver &&) = delete;
  TmcUartDriver &operator=(TmcUartDriver &&) = delete;

  /**
   * @brief Enqueue a request.
   *
   * @return true:  queued
   * @return false: queue full, request dropped (see dropped())
   * @attention Call from main-loop context only unless you add a critical
   *            section — see the note on concurrency in service().
   */
  bool submit(const TmcRequest &r);

  /// Convenience wrapper for a read request.
  bool submit_read(uint8_t node, TmcReg reg, TmcCallback cb, void *ctx) {
    return submit(TmcRequest{node, reg, 0U, true, cb, ctx});
  }

  /// Convenience wrapper for a write request.
  bool submit_write(uint8_t node, TmcReg reg, uint32_t value,
                    TmcCallback cb = nullptr, void *ctx = nullptr) {
    return submit(TmcRequest{node, reg, value, false, cb, ctx});
  }

  /**
   * @brief Drives the transaction state machine. Call every main-loop pass.
   *
   * Starts the next queued request when the bus is free, checks for timeouts,
   * and fires the completion callback of a finished transaction.
   */
  void service();

  /// Number of requests currently queued, including the one in flight.
  uint8_t pending() const { return static_cast<uint8_t>(tail_ - head_); }

  /// True when nothing is queued and no transaction is in flight.
  bool idle() const { return (head_ == tail_) && !busy_; }

  /// Requests rejected because the queue was full, since power-up.
  uint32_t dropped() const { return dropped_; }

  /**
   * @brief Callback function for a receive event
   * @param size: bytes received
   */
  void on_Rx_event(uint16_t size);

  /// Callback function for a transmit-complete event
  void on_Tx_event();

  /// Callback function for an error event
  void on_error_event();

  /**
   * @brief Blocking write.
   * @return true on success
   * @attention Busy-waits until the transfer completes. Intended for start-up
   *            configuration only; fails immediately if the queued path is
   *            active.
   */
  bool write_blocking(uint8_t node, TmcReg reg, uint32_t data);

  /**
   * @brief Blocking read.
   * @param out_data: destination for the register contents
   * @return true on success
   * @attention Busy-waits until the full reply is received. Intended for
   *            start-up configuration only; fails immediately if the queued
   *            path is active.
   */
  bool read_blocking(uint8_t node, TmcReg reg, uint32_t *out_data);

private:
  static constexpr uint8_t DATAGRAM_LEN = 8;
  static constexpr uint8_t READ_REQUEST_LEN = 4;
  static constexpr uint8_t QUEUE_LEN = 32;

  static_assert(QUEUE_LEN != 0U && (QUEUE_LEN & (QUEUE_LEN - 1U)) == 0U,
                "QUEUE_LEN must be a power of two");
  static_assert(256U % QUEUE_LEN == 0U,
                "QUEUE_LEN must divide the range of the uint8_t indices");

  enum class State : uint8_t {
    uart_tx,
    uart_rx,
    uart_error,
    uart_idle,
    uart_done
  };

  /// Written by the ISR callbacks, read by service().
  volatile State state_ = State::uart_idle;
  volatile uint16_t rx_len_ = 0;
  volatile bool expect_reply_ = false;

  uint8_t rx_buf_[DATAGRAM_LEN] = {};
  uint8_t tx_buf_[DATAGRAM_LEN] = {};
  uint32_t deadline_ = 0;

  /// True while a request from the queue is on the wire.
  bool busy_ = false;

  TmcRequest queue_[QUEUE_LEN] = {};
  uint8_t head_ = 0; ///< free-running consume counter, masked when indexing
  uint8_t tail_ = 0; ///< free-running produce counter, masked when indexing
  uint32_t dropped_ = 0;

  TmcUartDriver() = default;

  /// CRC-8 (poly 0x07, LSB-first) over the first len bytes.
  static uint8_t tmc_crc8(const uint8_t *data, uint8_t len);

  /// Aborts the transfer and flags an error once the deadline has passed.
  void poll();

  /// Arms rx_len_, expect_reply_ and the deadline for a new transfer.
  void begin(bool reply_expected);

  /// Returns the state machine to idle.
  void reset();

  /// Validates the reply in rx_buf_ and extracts the payload.
  bool take_reply(uint32_t *out);

  /// Pops the head request and invokes its callback.
  void complete(bool ok, uint32_t value);

  HAL_StatusTypeDef start_read(uint8_t node, TmcReg reg);
  HAL_StatusTypeDef start_write(uint8_t node, TmcReg reg, uint32_t data);
};

#endif /* TMC_UART_DRIVER_H */