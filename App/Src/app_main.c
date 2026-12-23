/*
Application Test Code for STM32F103CBTx Dev Board Using UART 2 (UART 1 damaged, verified with oscilloscope)
1000000 Baud rate. No parity. 1 stop bit. 8-bit word length.

Wiring mode: select via STM32_UART_SetHalfDuplex() below:
  Half-duplex (enabled=1): direct servo wiring. Servo DATA -> PA2 (TX pin). STM32 HDSEL
    mode shares the TX pin for both directions, with PA2 in AF open-drain.
    Pull-up testing is documented in docs/hardware-validation.md.
  Full-duplex (enabled=0): Waveshare Bus Servo Adapter. Adapter converts the STM32
    full-duplex UART to the servo's single-wire half-duplex protocol.
*/

#include "sts_protocol.h"
#include "sts_servo.h"
#include "sts_registers.h"
#include "sts_servo_cmd.h"
#include "sts_ports_stm32.h"
#include "main.h"
#include <stdint.h>
#include "Hw_Tests.h"
#include "SEGGER_RTT.h"

/* Stress runs at start-up. A build can set another count, for example a short bench run. */
#ifndef APP_STRESS_RUN_COUNT
#define APP_STRESS_RUN_COUNT 200U
#endif

extern UART_HandleTypeDef huart2;

/* Prints every scan ping; waits 10 ms after each one that found nothing. */
static void scan_report(uint8_t id, sts_result_t result, void *ctx) {
    (void)ctx;
    uint8_t hit = (result == STS_OK || result == STS_ERR_HARDWARE) ? 1U : 0U;
    SEGGER_RTT_printf(0, "   ID %d: err=%d%s\n", (int)id, (int)result,
                      (hit == 0U && result != STS_ERR_TIMEOUT) ? ", not a valid reply" : "");
    if (hit == 0U) {
        HAL_Delay(10);
    }
}

void AppMain(void) {

static sts_bus_t servo_bus = {0};
static sts_servo_t servo_1 = {0};

  STS_Bus_Init(&servo_bus, &huart2, STM32_UART_Transmit, STM32_UART_Receive, STS_GetTick_ms);
  servo_bus.flush_rx    = STM32_UART_FlushRx;
  servo_bus.max_read_retries = 1U;  /* one retry per ping, so one corrupted or lost reply does not hide the servo */
  STM32_UART_SetHalfDuplex(&huart2, 1);  /* 1 = direct wiring (half-duplex), 0 = Waveshare adapter */

  /* ID scan: a servo counts only when its ping returns OK or HARDWARE. */
  SEGGER_RTT_printf(0, ">> Scanning IDs 1-15...\n");
  uint8_t found_id = 0U;
  sts_result_t scan_res = STS_Bus_Scan(&servo_bus, 1U, 15U, scan_report, NULL, &found_id);
  if (scan_res != STS_OK) {
      if (scan_res == STS_ERR_TIMEOUT) {
          SEGGER_RTT_printf(0, ">> No reply on IDs 1-15. Check wiring and power.\n");
      } else {
          SEGGER_RTT_printf(0, ">> No valid reply on IDs 1-15 (last err=%d). See the results above.\n", (int)scan_res);
      }
      while (1) { HAL_Delay(1000); }
  }
  SEGGER_RTT_printf(0, ">> Servo found at ID %d\n", (int)found_id);

  servo_bus.max_read_retries = 2U;
  STS_Servo_Init(&servo_1, &servo_bus, found_id);

  /* The stress run never starts on a servo that did not acknowledge torque on. */
  sts_result_t torque_res = STS_SetTorqueEnable(&servo_1, 1);
  if (torque_res != STS_OK) {
      SEGGER_RTT_printf(0, ">> Torque enable failed (err=%d). Stress run not started.\n", (int)torque_res);
      while (1) { HAL_Delay(1000); }
  }
  HAL_Delay(50);

  STS_RunStressTest(&servo_1, APP_STRESS_RUN_COUNT);

}
