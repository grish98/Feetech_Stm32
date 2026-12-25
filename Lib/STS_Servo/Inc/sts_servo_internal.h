#pragma once

#include "sts_servo.h"

/** @brief STS_Read8 that also accepts a reply flagging a fault: STS_OK whenever a value was read, STS_ERR_MALFORMED if a
 * flagged reply holds no readable value. */
sts_result_t sts_read8_any_status(sts_servo_t *servo, uint8_t reg_addr, uint8_t *value_out);

/** @brief Acceleration, goal and speed limit in one write (0x29 to 0x2F), so the servo gets all of them or none. The goal
 * time between them (0x2C) is written as 0. One attempt, like every write. */
sts_result_t sts_write_move(sts_servo_t *servo, uint8_t acceleration, uint16_t goal, uint16_t speed_limit);

/** @brief Writes len bytes (1 or 2) without the checks of STS_Write8 and STS_Write16: reaches the ID and the lock too. One
 * attempt, like every write. */
sts_result_t sts_write_register(sts_servo_t *servo, uint8_t reg_addr, uint16_t value, uint8_t len, uint32_t timeout_ms);

/** @brief To be called before every write to a setting that must not be saved: STS_OK if the servo's lock is closed, or if
 * it was open and has been closed. A broadcast closes it without an answer. */
sts_result_t sts_close_lock(sts_servo_t *servo);

/** @brief STS_OK if the servo answers and torque is off, STS_ERR_TORQUE_ON if it is on. Refuses a broadcast handle. */
sts_result_t sts_check_torque_off(sts_servo_t *servo);

/** @brief STS_SaveSetting without its argument checks: saves the ID too. len is 1 or 2 bytes. */
sts_result_t sts_save(sts_servo_t *servo, uint8_t reg_addr, uint16_t value, uint8_t len);

#ifdef UNIT_TESTING
sts_result_t sts_execute_command(sts_servo_t *servo, const sts_cmd_t *cmd);
sts_result_t sts_execute_read(sts_servo_t *servo, const sts_cmd_t *cmd);
#endif
