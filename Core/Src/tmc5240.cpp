#include "tmc5240.h"
#include "main.h"
#include "tmc_uart_driver.h"
#include <array>
#include <cstddef>
#include <cstdint>

struct InitWrite {
  TmcReg reg;
  uint32_t value;
};

namespace {
/* DRV_STATUS (0x6F) bits worth reporting. otpw (26) is only a warning and
 * ola/olb (29/30) read as open load at standstill, so neither counts as a
 * fault here. */
constexpr uint32_t DRV_STATUS_S2VSA = 1U << 12; // datasheet: bit 12 = phase A
constexpr uint32_t DRV_STATUS_S2VSB = 1U << 13; // datasheet: bit 13 = phase B
constexpr uint32_t DRV_STATUS_OT = 1U << 25;
constexpr uint32_t DRV_STATUS_S2GA = 1U << 27;
constexpr uint32_t DRV_STATUS_S2GB = 1U << 28;
constexpr uint32_t DRV_STATUS_FAULT = DRV_STATUS_S2VSB | DRV_STATUS_S2VSA |
                                      DRV_STATUS_OT | DRV_STATUS_S2GA |
                                      DRV_STATUS_S2GB;

/* RAMP_STAT (0x35) bits the GUI shows. */
constexpr uint32_t RAMP_STAT_VELOCITY_REACHED = 1U << 8;
constexpr uint32_t RAMP_STAT_POSITION_REACHED = 1U << 9;
constexpr uint32_t RAMP_STAT_VZERO = 1U << 10;

constexpr uint32_t CHOPCONF_TOFF_MASK = 0xFU;
constexpr uint32_t GSTAT_CLEAR_ALL = 0x1FU;

/// Registers the background poll walks through for every node.
constexpr std::array<TmcReg, 3> POLL_REGS = {
    TmcReg::XACTUAL,
    TmcReg::DRV_STATUS,
    TmcReg::RAMP_STAT,
};
} // namespace

constexpr uint32_t drv_conf_val(uint32_t slope, uint32_t range) {
  return ((slope & 0x3u) << 4) | (range & 0x3u);
}

constexpr uint32_t ihold_irun_val(uint32_t irun, uint32_t ihold,
                                  uint32_t iholddelay, uint32_t irundelay) {
  return (irundelay & 0xFu) << 24 | (iholddelay & 0xFu) << 16 |
         (irun & 0x1Fu) << 8 | (ihold & 0x1Fu);
}

constexpr uint32_t chopconf_val(uint32_t toff, uint32_t hstrt, uint32_t hend,
                                uint32_t tbl, uint32_t mres, uint32_t intpol) {
  return (intpol & 0x1u) << 28 | (mres & 0xFu) << 24 | (0x4u << 20) |
         (tbl & 0x3u) << 15 | (hend & 0xFu) << 7 | (hstrt & 0x7u) << 4 |
         (toff & 0xFu);
}

constexpr std::size_t INIT_LEN = 24;

constexpr std::array<InitWrite, 4> COMMON_HEAD = {{
    {TmcReg::NODECONF, 0x00000200}, // SENDDELAY=2, NODEADDR=0 (straps add 0..5)
    {TmcReg::GCONF, 0x00000000},    // set 0x10 per axis once direction is known
    {TmcReg::XACTUAL, 0x00000000},
    {TmcReg::XTARGET, 0x00000000},
}};

constexpr std::array<InitWrite, 2> COMMON_TAIL = {{
    {TmcReg::TPOWERDOWN, 255},
    {TmcReg::OTW_OV_VTH, 0x0B920A70}, // OT 120 C, OV 26.0 V
}};

/* Bring-up currents. Range 01 + R_REF 12.1k -> 1.4025 A RMS full scale.
 * I_rms = 1.4025 * (GLOBALSCALER/256) * (IRUN+1)/32
 *
 *   J3..J6  gs=180, irun=16 -> 0.52 A run / 0.28 A hold   (17HS4401, 1.7 A
 * rated) J1,J2   gs=180, irun=10 -> 0.34 A run / 0.18 A hold   (winding not yet
 * measured)
 *
 * Production, after thermal validation: gs=0 (=256), irun=31, ihold=15
 *                                       -> 1.40 A run / 0.70 A hold
 */
/* VMAX 20000 -> ~15 k microsteps/s at fCLK 12.5 MHz (v = VMAX * fCLK / 2^24),
 * i.e. ~0.3 motor rev/s at MRES 256: slow and safe for bring-up. With the
 * reset value VMAX = 0 the ramp generator never leaves XACTUAL. */
constexpr std::array<InitWrite, 14> RAMP_BRINGUP = {{
    {TmcReg::VSTART, 0},
    {TmcReg::VSTOP, 100},
    {TmcReg::V1, 0}, // collapses to a trapezoid
    {TmcReg::V2, 0},
    {TmcReg::A1, 1000},
    {TmcReg::A2, 1000},
    {TmcReg::AMAX, 1000},
    {TmcReg::D1, 1000}, // must never be 0
    {TmcReg::D2, 1000},
    {TmcReg::DMAX, 1000},
    {TmcReg::TZEROWAIT, 0},
    {TmcReg::TVMAX, 0},
    {TmcReg::RAMPMODE, 0}, // positioning mode: XTARGET drives the ramp
    {TmcReg::VMAX, 20000}, // reset value is 0 = no motion at all
}};

constexpr std::array<InitWrite, INIT_LEN>
make_driver_init(uint32_t drv_conf_range, uint32_t global_scaler, uint32_t irun,
                 uint32_t ihold, uint32_t iholddelay, uint32_t irundelay,
                 uint32_t toff, uint32_t hstrt, uint32_t hend, uint32_t tbl,
                 uint32_t mres, uint32_t intpol) {
  std::array<InitWrite, INIT_LEN> out{};
  std::size_t i = 0;

  for (auto &w : COMMON_HEAD)
    out[i++] = w;

  out[i++] = {TmcReg::DRV_CONF, drv_conf_val(0, drv_conf_range)};
  out[i++] = {TmcReg::GLOBAL_SCALER, global_scaler};
  out[i++] = {TmcReg::IHOLD_IRUN,
              ihold_irun_val(irun, ihold, iholddelay, irundelay)};

  for (auto &w : COMMON_TAIL)
    out[i++] = w;
  for (auto &w : RAMP_BRINGUP)
    out[i++] = w;

  out[i++] = {TmcReg::CHOPCONF,
              chopconf_val(toff, hstrt, hend, tbl, mres, intpol)};

  return out;
}

/* SpreadCycle chopper: TOFF 3, HSTRT 4, HEND 1, TBL 2 are the datasheet's
 * starting values. The earlier HSTRT 0 / HEND 0 left almost no hysteresis:
 * loud at standstill and the current could not follow at speed, which cost
 * most of the torque above a few motor rev/s. */
constexpr std::array<std::array<InitWrite, INIT_LEN>, DRV_COUNT> init_seq = {{
    // driver 0 : J1 base rotation, 0.4 Nm + 1:10
    make_driver_init(/*range*/ 1, /*gs*/ 180, /*irun*/ 10, /*ihold*/ 5,
                     /*iholddelay*/ 6, /*irundelay*/ 4,
                     /*toff*/ 3, /*hstrt*/ 4, /*hend*/ 1, /*tbl*/ 2, /*mres*/ 0,
                     /*intpol*/ 1),

    // driver 1 : J2 shoulder pitch, 0.7 Nm + 1:50
    make_driver_init(1, 180, 10, 5, 6, 4, 3, 4, 1, 2, 0, 1),

    // driver 2 : J3 elbow pitch, 17HS4401 + 20:1
    make_driver_init(1, 180, 16, 8, 6, 4, 3, 4, 1, 2, 0, 1),

    // driver 3 : J4 forearm roll, 17HS4401 + 20:1
    make_driver_init(1, 180, 16, 8, 6, 4, 3, 4, 1, 2, 0, 1),

    // driver 4 : J5 wrist pitch, 17HS4401 + 20:1
    make_driver_init(1, 180, 16, 8, 6, 4, 3, 4, 1, 2, 0, 1),

    // driver 5 : J6 wrist roll, 17HS4401 + 20:1
    make_driver_init(1, 180, 16, 8, 6, 4, 3, 4, 1, 2, 0, 1),
}};

/**
 * @brief Looks a register up in a driver's init sequence.
 *
 * Lets the manager keep the configured CHOPCONF without repeating the value:
 * the init table stays the single source of truth.
 *
 * @param seq: init sequence of one driver
 * @param reg: register to look for
 * @return the configured value, 0 when the register is not written at init
 */
constexpr uint32_t init_value_of(const std::array<InitWrite, INIT_LEN> &seq,
                                 TmcReg reg) {
  uint32_t value = 0;
  for (auto &w : seq) {
    if (w.reg == reg)
      value = w.value;
  }
  return value;
}

/* ------------------------------------------------------------------ */
/* Start-up                                                           */
/* ------------------------------------------------------------------ */

uint8_t TmcManager::init() {
  present_mask_ = 0;

  for (uint8_t drv = 0; drv < DRV_COUNT; drv++) {
    tmc5240_t &state = drivers_[drv];
    state.address = drv;

    if (!configure(drv)) {
      /* Missing or flaky board: leave it out instead of giving up on the
       * whole bus. Commands for it are ignored, the poll skips it. */
      state.comm_ok = false;
      state.enabled = false;
      continue;
    }

    present_mask_ |= static_cast<uint8_t>(1U << drv);

    /* The shadow now matches what was just written: XACTUAL and XTARGET are
     * both zeroed by COMMON_HEAD and the chopper runs with the configured
     * TOFF. */
    state.XACTUAL = 0;
    state.XTARGET = 0;
    state.new_XTARGET = 0;
    state.CHOPCONF = init_value_of(init_seq[drv], TmcReg::CHOPCONF);
    state.enabled = true;
    state.comm_ok = true;
  }

  /* Start the background poll on the first driver that is actually there. */
  for (uint8_t drv = 0; drv < DRV_COUNT; drv++) {
    if (present(drv)) {
      poll_node_ = drv;
      break;
    }
  }
  poll_idx_ = 0;

  if (present_mask_ != 0U) {
    enable();
  }
  return present_mask_;
}

bool TmcManager::configure(uint8_t drv) {
  TmcUartDriver &bus = TmcUartDriver::instance();

  /* IFCNT counts accepted writes and wraps at 255; reads don't touch it. */
  uint32_t ifcnt_before = 0;
  if (!bus.read_blocking(drv, TmcReg::IFCNT, &ifcnt_before)) {
    return false;
  }

  for (std::size_t j = 0; j < INIT_LEN; j++) {
    if (!bus.write_blocking(drv, init_seq[drv][j].reg,
                            init_seq[drv][j].value)) {
      return false;
    }
  }

  uint32_t ifcnt_after = 0;
  if (!bus.read_blocking(drv, TmcReg::IFCNT, &ifcnt_after)) {
    return false;
  }

  /* 8-bit wrapping subtraction. A short delta means a datagram was dropped
   * silently — the board is on reset defaults for whichever write was lost.
   */
  if (static_cast<uint8_t>((ifcnt_after - ifcnt_before) & 0xFFu) !=
      static_cast<uint8_t>(INIT_LEN)) {
    return false;
  }

  /* vm_uvlo, register_reset and uv_cp are set after every power-up by
   * design. Clear them or every later poll reads as a fault. GSTAT is
   * write-1-to-clear on the 5240 — worth confirming in the datasheet. */
  return bus.write_blocking(drv, TmcReg::GSTAT, GSTAT_CLEAR_ALL);
}

void TmcManager::enable() {
  /* One open-drain pin feeds the ENN input of all six boards, so this is an
   * all-or-nothing switch; per-driver gating goes through CHOPCONF.TOFF. */
  HAL_GPIO_WritePin(DRV_ENN_GPIO_Port, DRV_ENN_Pin, GPIO_PIN_RESET);
}

/* ------------------------------------------------------------------ */
/* Commands from the laptop                                           */
/* ------------------------------------------------------------------ */

void TmcManager::update(const cmd_t *cmd) {
  /* Absent drivers would only produce timeouts — and a stop request for one
   * could never be confirmed, so it would be retried forever. */
  if (cmd == nullptr || !present(cmd->node)) {
    return;
  }
  this->process_command(*cmd);
}

void TmcManager::process_command(const cmd_t &cmd) {
  tmc5240_t &drv = this->drivers_[cmd.node];

  switch (cmd.type) {
  case MV: {
    /* Relative to the newest target, not to XACTUAL: chaining moves must add
     * up even while earlier ones are still running. new_XTARGET (not the
     * acknowledged XTARGET) because the host splits large moves into several
     * MV frames that arrive before the first write is confirmed; basing each
     * on XTARGET would silently drop all but the last chunk. On a failed
     * write finish_target() rolls new_XTARGET back to the acknowledged one. */
    const int32_t delta = drv.direction ? -static_cast<int32_t>(cmd.value)
                                        : static_cast<int32_t>(cmd.value);
    drv.should_stop = false; // a new move overrides a stop that never landed
    write_target(cmd.node, drv.new_XTARGET + delta);
    break;
  }

  case SP:
    /* Handled by service_stops(): stopping needs a fresh XACTUAL, and the
     * request has to survive a dropped datagram. */
    drv.should_stop = true;
    break;

  case DR:
    drv.direction = !drv.direction;
    break;

  case EN:
    set_enabled(cmd.node, true);
    break;

  case DI:
    set_enabled(cmd.node, false);
    break;

  case CU: {
    /* CURRENT_RANGE 2 (3 A peak, 2.10 A RMS with R_REF 12.1k) scaled down by
     * GLOBALSCALER 171 gives the same 1.4025 A RMS full scale as range 1 at
     * GLOBALSCALER 256, so I_rms = 1.4025 * (CS+1)/32 still holds. The point
     * is the short detector: its threshold follows CURRENT_RANGE, and at
     * 1.4 A RMS (2 A peak) range 1 tripped s2vsb on chopper peaks. The
     * delays stay as in the init table (IHOLDDELAY 6, IRUNDELAY 4). */
    const uint32_t irun = cmd.value & 0x1Fu;
    const uint32_t ihold = (cmd.value >> 8) & 0x1Fu;
    queue_write(cmd.node, TmcReg::DRV_CONF, drv_conf_val(0, 2));
    queue_write(cmd.node, TmcReg::GLOBAL_SCALER, 171);
    queue_write(cmd.node, TmcReg::IHOLD_IRUN, ihold_irun_val(irun, ihold, 6, 4));
    break;
  }

  case VM:
    /* Takes effect immediately, also on a ramp that is already running. */
    queue_write(cmd.node, TmcReg::VMAX, static_cast<uint32_t>(cmd.value) << 3);
    break;

  case AC: {
    /* V1 = 0, so the ramp is a plain trapezoid on AMAX / DMAX; A1 and D1 are
     * written too so the profile stays consistent if V1 is ever set. D1 and
     * DMAX must never be 0. */
    const uint32_t a = cmd.value == 0U ? 1U : cmd.value;
    queue_write(cmd.node, TmcReg::A1, a);
    queue_write(cmd.node, TmcReg::AMAX, a);
    queue_write(cmd.node, TmcReg::D1, a);
    queue_write(cmd.node, TmcReg::DMAX, a);
    break;
  }
  }
}

bool TmcManager::queue_write(uint8_t node, TmcReg reg, uint32_t value) {
  if (!TmcUartDriver::instance().submit_write(node, reg, value,
                                              &TmcManager::on_write_done, this)) {
    drivers_[node].comm_ok = false;
    ++comm_errors_;
    return false;
  }
  return true;
}

bool TmcManager::write_target(uint8_t node, int32_t target) {
  tmc5240_t &drv = this->drivers_[node];
  drv.new_XTARGET = target;

  if (!TmcUartDriver::instance().submit_write(
          node, TmcReg::XTARGET, static_cast<uint32_t>(target),
          &TmcManager::on_target_done, this)) {
    /* The bus queue is full — the driver never learns about this target, so
     * the shadow has to fall back to the last acknowledged one. */
    drv.new_XTARGET = drv.XTARGET;
    drv.comm_ok = false;
    ++comm_errors_;
    return false;
  }
  return true;
}

void TmcManager::set_enabled(uint8_t node, bool on) {
  tmc5240_t &drv = this->drivers_[node];

  /* Clearing TOFF switches the chopper off, which is the only per-driver way
   * to release a motor — DRV_ENN is shared by all six. */
  const uint32_t chopconf =
      on ? drv.CHOPCONF : (drv.CHOPCONF & ~CHOPCONF_TOFF_MASK);

  if (!TmcUartDriver::instance().submit_write(
          node, TmcReg::CHOPCONF, chopconf, &TmcManager::on_write_done, this)) {
    drv.comm_ok = false;
    ++comm_errors_;
    return;
  }
  drv.enabled = on;

  if (on) {
    /* Re-energising after a fault is pointless while GSTAT still latches it. */
    TmcUartDriver::instance().submit_write(node, TmcReg::GSTAT, GSTAT_CLEAR_ALL,
                                           &TmcManager::on_write_done, this);
  }
}

/* ------------------------------------------------------------------ */
/* Main-loop entry point                                              */
/* ------------------------------------------------------------------ */

void TmcManager::service() {
  service_stops();

  if (!poll_pending_) {
    start_poll();
  }
}

void TmcManager::service_stops() {
  for (uint8_t node = 0; node < DRV_COUNT; node++) {
    const uint8_t bit = static_cast<uint8_t>(1U << node);
    if (!drivers_[node].should_stop || (stop_pending_ & bit) != 0U) {
      continue;
    }

    /* The polled XACTUAL can be tens of milliseconds old and the motor keeps
     * stepping meanwhile, so a stop always reads its own copy. */
    if (TmcUartDriver::instance().submit_read(
            node, TmcReg::XACTUAL, &TmcManager::on_stop_read, this)) {
      stop_pending_ |= bit;
    }
  }
}

void TmcManager::start_poll() {
  if (present_mask_ == 0U) {
    return; // nothing on the bus answered at init
  }
  if (!TmcUartDriver::instance().submit_read(poll_node_, POLL_REGS[poll_idx_],
                                             &TmcManager::on_poll_done, this)) {
    return; // bus queue full, try again next pass
  }
  poll_pending_ = true;
}

void TmcManager::advance_poll() {
  poll_idx_ = static_cast<uint8_t>(poll_idx_ + 1U);
  if (poll_idx_ < POLL_LEN) {
    return;
  }
  poll_idx_ = 0;

  /* Next present node; absent ones would cost a 5 ms timeout per read. */
  for (uint8_t i = 0; i < DRV_COUNT; i++) {
    poll_node_ = static_cast<uint8_t>(poll_node_ + 1U);
    if (poll_node_ >= DRV_COUNT) {
      poll_node_ = 0;
    }
    if (present(poll_node_)) {
      return;
    }
  }
}

/* ------------------------------------------------------------------ */
/* Transaction completions (main-loop context, from service())        */
/* ------------------------------------------------------------------ */

void TmcManager::finish_poll(bool ok, uint32_t value, uint8_t node) {
  if (valid_node(node)) {
    tmc5240_t &drv = drivers_[node];
    drv.comm_ok = ok;

    if (ok) {
      /* poll_idx_ still points at the register that was requested: only one
       * poll is ever in flight. */
      switch (POLL_REGS[poll_idx_]) {
      case TmcReg::XACTUAL:
        drv.XACTUAL = static_cast<int32_t>(value);
        break;

      case TmcReg::DRV_STATUS:
        drv.DRV_STATUS = value;
        drv.fault = (value & DRV_STATUS_FAULT) != 0U;
        break;

      case TmcReg::RAMP_STAT:
        drv.RAMP_STAT = value;
        drv.velocity_reached = (value & RAMP_STAT_VELOCITY_REACHED) != 0U;
        drv.position_reached = (value & RAMP_STAT_POSITION_REACHED) != 0U;
        drv.vzero = (value & RAMP_STAT_VZERO) != 0U;
        break;

      default:
        break;
      }
    } else {
      ++comm_errors_;
    }
  }

  advance_poll();
  poll_pending_ = false;
}

void TmcManager::finish_stop(bool ok, uint32_t value, uint8_t node) {
  if (!valid_node(node)) {
    return;
  }
  tmc5240_t &drv = drivers_[node];
  const uint8_t bit = static_cast<uint8_t>(1U << node);

  if (!ok) {
    ++comm_errors_;
    drv.comm_ok = false;
    stop_pending_ &= static_cast<uint8_t>(~bit); // service_stops() retries
    return;
  }

  drv.comm_ok = true;
  drv.XACTUAL = static_cast<int32_t>(value);

  /* Parking XTARGET on the current position makes the ramp generator brake
   * with DMAX/D1 instead of dropping the step pulses. should_stop is cleared
   * by finish_target() once the driver has taken the write. */
  if (!write_target(node, static_cast<int32_t>(value))) {
    stop_pending_ &= static_cast<uint8_t>(~bit);
  }
}

void TmcManager::finish_target(bool ok, uint8_t node) {
  if (!valid_node(node)) {
    return;
  }
  tmc5240_t &drv = drivers_[node];

  if (ok) {
    drv.XTARGET = drv.new_XTARGET;
    drv.should_stop = false;
    drv.comm_ok = true;
  } else {
    ++comm_errors_;
    drv.comm_ok = false;
    drv.new_XTARGET = drv.XTARGET; // the driver never saw the new target
  }

  /* Ends the stop chain for this node, if one was running. */
  stop_pending_ &= static_cast<uint8_t>(~(1U << node));
}

void TmcManager::finish_write(bool ok, uint8_t node) {
  if (!valid_node(node)) {
    return;
  }
  drivers_[node].comm_ok = ok;
  if (!ok) {
    ++comm_errors_;
  }
}

/* ------------------------------------------------------------------ */
/* TmcCallback trampolines                                            */
/* ------------------------------------------------------------------ */

void TmcManager::on_poll_done(void *ctx, bool ok, uint32_t value,
                              uint8_t node) {
  static_cast<TmcManager *>(ctx)->finish_poll(ok, value, node);
}

void TmcManager::on_stop_read(void *ctx, bool ok, uint32_t value,
                              uint8_t node) {
  static_cast<TmcManager *>(ctx)->finish_stop(ok, value, node);
}

void TmcManager::on_target_done(void *ctx, bool ok, uint32_t value,
                                uint8_t node) {
  (void)value; // writes carry no payload back
  static_cast<TmcManager *>(ctx)->finish_target(ok, node);
}

void TmcManager::on_write_done(void *ctx, bool ok, uint32_t value,
                               uint8_t node) {
  (void)value;
  static_cast<TmcManager *>(ctx)->finish_write(ok, node);
}
