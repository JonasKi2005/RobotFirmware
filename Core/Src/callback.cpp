#include "gui.h"
#include "tmc5240.h"
#include "tmc_uart_driver.h"

extern "C" {

/**
 * @brief HAL transmit-complete callback.
 *
 * USART1 is the half-duplex TMC bus, LPUART1 the laptop link whose TX
 * runs on a plain (non-circular) DMA channel, so this fires once per
 * queued block.
 *
 * @param huart: peripheral that finished transmitting
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == USART1) {
    TmcUartDriver::instance().on_Tx_event();
  } else if (huart->Instance == LPUART1) {
    GuiUartDriver::instance().on_Tx_event();
  }
}

/**
 * @brief HAL receive-event callback (idle line, half and full transfer).
 *
 * On LPUART1 the RX DMA is circular and never completes, so Size is the
 * controller's current write position inside the buffer rather than a
 * length. The TMC bus uses a one-shot transfer and gets a real length.
 *
 * @param huart: peripheral that received data
 * @param Size:  bytes received (USART1) / write position (LPUART1)
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
  if (huart->Instance == USART1) {
    TmcUartDriver::instance().on_Rx_event(Size);
  } else if (huart->Instance == LPUART1) {
    GuiUartDriver::instance().on_Rx_event(Size);
  }
}

/**
 * @brief HAL error callback.
 * @param huart: peripheral that reported the error
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == USART1) {
    TmcUartDriver::instance().on_error_event();
  } else if (huart->Instance == LPUART1) {
    GuiUartDriver::instance().on_error_event();
  }
}

/**
 * @brief Brings the application up. Call once from main(), after the
 *        CubeMX init functions.
 *
 * Starts listening on the laptop link first so the host sees the outcome
 * of the driver configuration, then configures all six TMC5240 over the
 * blocking path — which takes roughly 300 ms.
 */
namespace {
/// Repeat interval of the EVT_READY frame. The first one goes out at boot,
/// usually before the host has opened the port, so it would otherwise be lost.
constexpr uint32_t READY_REPEAT_MS = 2000;
uint32_t next_ready = 0;
} // namespace

void app_init(void) {
  GuiUartDriver &gui = GuiUartDriver::instance();
  TmcManager &tmc = TmcManager::instance();

  gui.init(tmc);

  gui.send_event(EVT_READY, tmc.init());
  next_ready = HAL_GetTick() + READY_REPEAT_MS;
}

/**
 * @brief Runs one pass of the application. Call from the main loop.
 *
 * Order matters: the bus state machine first so finished transactions
 * fire their callbacks, then the manager which queues the follow-up
 * traffic, then the link which reports the state the manager just
 * refreshed.
 */
void app_service(void) {
  TmcUartDriver::instance().service();
  TmcManager::instance().service();
  GuiUartDriver::instance().service();

  if (static_cast<int32_t>(HAL_GetTick() - next_ready) >= 0) {
    next_ready += READY_REPEAT_MS;
    GuiUartDriver::instance().send_event(
        EVT_READY, TmcManager::instance().present_mask());
  }
}
}
