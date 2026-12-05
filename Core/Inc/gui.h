#ifndef GUI_H
#define GUI_H

#include "main.h"
#include "tmc5240.h"
#include <cstdint>

/**
 * Laptop link (LPUART1, 115200 8N1). All multi-byte fields are little endian
 * so the host can unpack them with a single struct format. The CRC is the same
 * CRC-8 the TMC bus uses (poly 0x07, LSB first) over every byte before it.
 *
 *   host -> mcu, 6 bytes                    struct.unpack('<BBBHB')
 *     A5 | node | cmd | val_lo | val_hi | crc8
 *     cmd: 01 MV  02 SP  03 DR  04 EN  05 DI
 *          06 CU (IRUN | IHOLD<<8)  07 VM (VMAX/8)  08 AC (accel)
 *          (see CmdType)
 *
 *   mcu -> host, 16 bytes, one per driver    struct.unpack('<BBBiIIB')
 *     5A | node | flags | xactual[4] | drv_status[4] | ramp_stat[4] | crc8
 *     flags: see GuiFlag
 *
 *   mcu -> host, 4 bytes, on notable events  struct.unpack('<BBBB')
 *     5B | code | detail | crc8
 *     code: see GuiEvent
 *
 * A status frame for every driver is pushed every STATUS_PERIOD_MS whether or
 * not anything changed, so the host only ever reads — it never has to poll.
 * Frames are self-delimiting: a receiver that lost sync scans for the next
 * sync byte and re-checks the CRC.
 */

/// Bits in the flags byte of a status frame.
enum GuiFlag : uint8_t {
  FLAG_DIRECTION = 0x01,        ///< set: the next MV counts down
  FLAG_STOPPING = 0x02,         ///< a stop is requested but not confirmed yet
  FLAG_VZERO = 0x04,            ///< the driver reports zero velocity
  FLAG_POSITION_REACHED = 0x08, ///< XACTUAL == XTARGET
  FLAG_VELOCITY_REACHED = 0x10, ///< the ramp is at VMAX
  FLAG_ENABLED = 0x20,          ///< chopper on (CHOPCONF.TOFF != 0)
  FLAG_FAULT = 0x40,            ///< over-temperature or short in DRV_STATUS
  FLAG_COMM_OK = 0x80,          ///< clear: this driver stopped answering
};

/// Codes in the code byte of an event frame.
enum GuiEvent : uint8_t {
  EVT_READY = 0x01,       ///< detail: bitmask of configured drivers (bit n =
                          ///< node n), sent at boot and every 2 s
  EVT_INIT_FAILED = 0x02, ///< unused since init skips absent drivers
  EVT_BAD_CRC = 0x10,     ///< detail: 0, a command frame was discarded
  EVT_BAD_NODE = 0x11,    ///< detail: the rejected node address
  EVT_BAD_CMD = 0x12,     ///< detail: the rejected opcode
  EVT_TX_OVERRUN = 0x13,  ///< detail: frames the link had to drop
  EVT_UART_ERROR = 0x14,  ///< detail: 0, reception was restarted
};

/**
 * @brief The laptop side of the firmware.
 *
 * Parses command frames out of the circular RX DMA buffer, hands them to
 * TmcManager as cmd_t, and streams the manager's shadow state back as status
 * frames. Talks to nothing below the manager. service() must be called every
 * main-loop pass.
 */
class GuiUartDriver {
public:
  static GuiUartDriver &instance() {
    static GuiUartDriver inst;
    return inst;
  }

  GuiUartDriver(const GuiUartDriver &) = delete;
  GuiUartDriver &operator=(const GuiUartDriver &) = delete;
  GuiUartDriver(GuiUartDriver &&) = delete;
  GuiUartDriver &operator=(GuiUartDriver &&) = delete;

  /**
   * @brief Binds the manager and starts reception.
   *
   * @param mgr: manager every parsed command is forwarded to
   * @return true:  the circular RX DMA is running
   * @return false: HAL refused to start reception, the link stays deaf
   */
  bool init(TmcManager &mgr);

  /**
   * @brief Drives the link. Call every main-loop pass.
   *
   * Parses whatever the RX DMA has delivered, emits the periodic status
   * frames, keeps the TX DMA fed and recovers reception after a UART error.
   */
  void service();

  /**
   * @brief Queues an event frame.
   *
   * @param code:   one of GuiEvent
   * @param detail: code-specific byte, 0 when unused
   * @return true:  queued
   * @return false: TX ring full, frame dropped (see dropped())
   */
  bool send_event(uint8_t code, uint8_t detail);

  /// Frames dropped because the TX ring was full, since power-up.
  uint32_t dropped() const { return dropped_; }

  /**
   * @brief Callback function for a receive event
   * @param pos: write position of the circular DMA inside the RX buffer
   * @attention Called from the LPUART1 / DMA ISR.
   */
  void on_Rx_event(uint16_t pos);

  /// Callback function for a transmit-complete event
  void on_Tx_event();

  /// Callback function for an error event
  void on_error_event();

private:
  static constexpr uint8_t CMD_SYNC = 0xA5;
  static constexpr uint8_t CMD_LEN = 6;
  static constexpr uint8_t STATUS_SYNC = 0x5A;
  static constexpr uint8_t STATUS_LEN = 16;
  static constexpr uint8_t EVENT_SYNC = 0x5B;
  static constexpr uint8_t EVENT_LEN = 4;

  /// One status frame per driver at this interval, i.e. 20 Hz per driver.
  static constexpr uint32_t STATUS_PERIOD_MS = 50;

  static constexpr uint16_t RX_BUF_LEN = 64;
  static constexpr uint16_t TX_BUF_LEN = 256;

  static_assert(RX_BUF_LEN != 0U && (RX_BUF_LEN & (RX_BUF_LEN - 1U)) == 0U,
                "RX_BUF_LEN must be a power of two");
  static_assert(TX_BUF_LEN != 0U && (TX_BUF_LEN & (TX_BUF_LEN - 1U)) == 0U,
                "TX_BUF_LEN must be a power of two");
  static_assert(65536U % TX_BUF_LEN == 0U,
                "TX_BUF_LEN must divide the range of the uint16_t indices");
  static_assert(TX_BUF_LEN >= DRV_COUNT * STATUS_LEN,
                "TX_BUF_LEN must hold a full round of status frames");

  TmcManager *mgr_ = nullptr;

  /// Written by DMA, read by service().
  uint8_t rx_buf_[RX_BUF_LEN] = {};
  /// Write position published by the ISR; ahead of rx_tail_ by the new bytes.
  volatile uint16_t rx_head_ = 0;
  volatile bool rx_error_ = false;
  uint16_t rx_tail_ = 0;

  /// Frame under reassembly; also the resync window after a bad CRC.
  uint8_t frame_[CMD_LEN] = {};
  uint8_t frame_len_ = 0;

  uint8_t tx_buf_[TX_BUF_LEN] = {};
  uint16_t tx_head_ = 0;     ///< free-running produce counter, masked to index
  uint16_t tx_tail_ = 0;     ///< free-running consume counter, masked to index
  uint16_t tx_inflight_ = 0; ///< bytes handed to the TX DMA
  uint32_t tx_deadline_ = 0;
  volatile bool tx_done_ = false;
  bool tx_busy_ = false;

  uint32_t next_status_ = 0;
  uint32_t dropped_ = 0;
  uint32_t reported_dropped_ = 0; ///< value of dropped_ the host was told

  GuiUartDriver() = default;

  /// CRC-8 (poly 0x07, LSB-first) over the first len bytes.
  static uint8_t gui_crc8(const uint8_t *data, uint8_t len);

  /// (Re)starts the circular reception into rx_buf_.
  bool arm_rx();

  /// Restarts reception and drops the half-parsed frame after a UART error.
  void recover_rx();

  /// Feeds everything the DMA has written since the last pass to the parser.
  void drain_rx();

  /// Byte-wise frame assembler, resyncs itself on a bad CRC.
  void parse_byte(uint8_t byte);

  /// Drops the leading byte of frame_ and rescans the rest for a sync byte.
  void resync();

  /// Turns a validated frame into a cmd_t and hands it to the manager.
  void handle_frame();

  /// Queues one status frame per driver once the interval has elapsed.
  void publish_status();

  /// Serialises the shadow state of one driver into a status frame.
  void build_status(uint8_t node, uint8_t *out) const;

  /// Copies a whole frame into the TX ring, or nothing if it does not fit.
  bool queue(const uint8_t *data, uint8_t len);

  /// Starts a TX DMA over the next contiguous run of queued bytes.
  void pump_tx();
};

#endif
