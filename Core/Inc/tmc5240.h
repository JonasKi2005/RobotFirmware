#ifndef TMC5240_H
#define TMC5240_H

#include "tmc_uart_driver.h"
#include <array>
#include <cstdint>

constexpr std::size_t DRV_COUNT = 6;

/**
 * @brief Command opcodes the manager understands.
 *
 * The numeric values double as the opcode byte on the laptop link, so the
 * host-side GUI must use the same numbers — see the protocol block in gui.h.
 */
enum CmdType : uint8_t {
  MV = 0x01, ///< relative move by `value` microsteps, sign taken from direction
  SP = 0x02, ///< soft stop: pull XTARGET to the current XACTUAL
  DR = 0x03, ///< flip the direction the next MV is applied in
  EN = 0x04, ///< energise: restore CHOPCONF.TOFF and clear GSTAT
  DI = 0x05, ///< de-energise: CHOPCONF.TOFF = 0, the motor freewheels
  CU = 0x06, ///< currents: value bits 0..4 = IRUN, bits 8..12 = IHOLD (0..31);
             ///< also sets CURRENT_RANGE 2 + GLOBALSCALER 171, so with
             ///< R_REF 12.1k: I_rms = 1.4025 * (CS+1)/32
  VM = 0x07, ///< ramp speed: VMAX = value * 8 (0 = no motion)
  AC = 0x08, ///< ramp acceleration: A1 = AMAX = D1 = DMAX = value (min. 1)
};

typedef struct {
  uint8_t node;
  CmdType type;
  uint16_t value;
} cmd_t;

/**
 * @brief Shadow copy of one driver.
 *
 * Register fields keep their datasheet names. They are refreshed by the
 * background poll in service(), so they lag the silicon by up to one poll
 * cycle; the booleans below them are decoded from the same reads.
 */
typedef struct {
  uint8_t address;
  int32_t XACTUAL;     ///< last polled position
  int32_t XTARGET;     ///< target the driver has acknowledged
  int32_t new_XTARGET; ///< target of the write currently in flight
  uint32_t DRV_STATUS;
  uint32_t RAMP_STAT;
  uint32_t CHOPCONF; ///< configured value; TOFF is masked out on DI
  bool direction;    ///< false: MV counts up, true: MV counts down
  bool should_stop;  ///< stop requested, not yet confirmed by the driver
  bool vzero;
  bool position_reached;
  bool velocity_reached;
  bool enabled; ///< false while TOFF is cleared
  bool comm_ok; ///< last transaction with this node succeeded
  bool fault;   ///< over-temperature or short detected in DRV_STATUS
} tmc5240_t;

/**
 * @brief Middle layer between the laptop link and the TMC5240 bus.
 *
 * Owns the shadow state of all six drivers. Commands go in through update(),
 * register traffic goes out through TmcUartDriver — nothing above this class
 * touches the drivers directly, and this class knows nothing about the laptop
 * link. service() must be called every main-loop pass.
 */
class TmcManager {
public:
  static TmcManager &instance() {
    static TmcManager inst;
    return inst;
  }

  TmcManager(const TmcManager &) = delete;
  TmcManager &operator=(const TmcManager &) = delete;
  TmcManager(TmcManager &&) = delete;
  TmcManager &operator=(TmcManager &&) = delete;

  /**
   * @brief Writes the start-up configuration to every driver that answers.
   *
   * Uses the blocking path of TmcUartDriver and verifies each driver's IFCNT
   * delta, so a silently dropped datagram is caught. A driver that does not
   * answer or loses a write is skipped and marked absent; the others are
   * still configured. The shared DRV_ENN output stage is switched on as soon
   * as at least one driver came up — otherwise a single missing board (e.g.
   * during bring-up with one board on the bus) would keep every motor off.
   *
   * @return bitmask of configured drivers, bit n = node n (0x3F = all six)
   * @attention Blocks for roughly 300 ms. Call once, before the main loop.
   *            Boards plugged in later are only picked up after a reset.
   */
  uint8_t init();

  /**
   * @brief Applies a command from the laptop.
   *
   * Never blocks: the resulting register writes are queued on TmcUartDriver
   * and confirmed asynchronously. Commands for an out-of-range node are
   * ignored.
   *
   * @param cmd: command to apply, must not be nullptr
   */
  void update(const cmd_t *cmd);

  /**
   * @brief Drives the background work. Call every main-loop pass.
   *
   * Re-issues any stop that has not been confirmed yet and keeps one poll
   * transaction in flight, cycling XACTUAL / DRV_STATUS / RAMP_STAT across all
   * nodes so the shadow state stays fresh.
   */
  void service();

  /**
   * @brief Read-only access to the shadow state of one driver.
   * @param node: driver index, clamped to the last driver when out of range
   */
  const tmc5240_t &state(uint8_t node) const {
    return drivers_[node < DRV_COUNT ? node : DRV_COUNT - 1U];
  }

  /// True when `node` addresses one of the drivers on the bus.
  static bool valid_node(uint8_t node) {
    return node < static_cast<uint8_t>(DRV_COUNT);
  }

  /// Bitmask of drivers configured by init(), bit n = node n.
  uint8_t present_mask() const { return present_mask_; }

  /// True when `node` was configured by init() and takes commands.
  bool present(uint8_t node) const {
    return valid_node(node) && (present_mask_ & (1U << node)) != 0U;
  }

  /// Transactions that failed or could not be queued, over all nodes.
  uint32_t comm_errors() const { return comm_errors_; }

private:
  /// Registers the background poll cycles through, in order.
  static constexpr uint8_t POLL_LEN = 3;

  std::array<tmc5240_t, DRV_COUNT> drivers_{};

  uint8_t poll_node_ = 0;     ///< node the next poll is addressed to
  uint8_t poll_idx_ = 0;      ///< index into the poll register list
  bool poll_pending_ = false; ///< a poll transaction is queued or in flight
  uint8_t stop_pending_ = 0;  ///< bitmask of nodes with a stop chain running
  uint8_t present_mask_ = 0;  ///< drivers configured by init()
  uint32_t comm_errors_ = 0;

  TmcManager() = default;

  /// Translates one command into register writes and shadow updates.
  void process_command(const cmd_t &cmd);

  /// Switches the shared DRV_ENN output stage on (active low).
  void enable();

  /// Writes and verifies the init sequence of one driver.
  bool configure(uint8_t drv);

  /// Queues the next poll read if the bus queue has room.
  void start_poll();

  /// Steps the poll cursor to the next register, wrapping to the next node.
  void advance_poll();

  /// Starts an XACTUAL read for every node that still wants to stop.
  void service_stops();

  /// Queues a plain register write; counts a full queue as a comm error.
  bool queue_write(uint8_t node, TmcReg reg, uint32_t value);

  /// Queues an XTARGET write and remembers the value as unconfirmed.
  bool write_target(uint8_t node, int32_t target);

  /// Writes CHOPCONF with or without TOFF and tracks the enabled flag.
  void set_enabled(uint8_t node, bool on);

  /// Stores a completed poll read into the shadow state.
  void finish_poll(bool ok, uint32_t value, uint8_t node);

  /// Turns the XACTUAL of a stop request into the matching XTARGET write.
  void finish_stop(bool ok, uint32_t value, uint8_t node);

  /// Confirms or reverts a pending XTARGET write.
  void finish_target(bool ok, uint8_t node);

  /// Counts a failed write; the shadow state is corrected by the next poll.
  void finish_write(bool ok, uint8_t node);

  /* Trampolines matching TmcCallback. `ctx` is always the manager. */

  /// TmcCallback trampoline for a poll read.
  static void on_poll_done(void *ctx, bool ok, uint32_t value, uint8_t node);

  /// TmcCallback trampoline for the XACTUAL read of a stop request.
  static void on_stop_read(void *ctx, bool ok, uint32_t value, uint8_t node);

  /// TmcCallback trampoline for an XTARGET write.
  static void on_target_done(void *ctx, bool ok, uint32_t value, uint8_t node);

  /// TmcCallback trampoline for a fire-and-forget write.
  static void on_write_done(void *ctx, bool ok, uint32_t value, uint8_t node);
};
#endif
