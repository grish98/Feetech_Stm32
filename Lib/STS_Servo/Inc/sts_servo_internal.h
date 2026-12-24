#pragma once

#include "sts_servo.h"

/** @brief STS_Read8 that also accepts a reply flagging a fault: STS_OK whenever a value was read, STS_ERR_MALFORMED if a
 * flagged reply holds no readable value. */
sts_result_t sts_read8_any_status(sts_servo_t *servo, uint8_t reg_addr, uint8_t *value_out);

/** @brief Acceleration, goal and speed limit in one write (0x29 to 0x2F), so the servo gets all of them or none. The goal
 * time between them (0x2C) is written as 0. One attempt, like every write. */
sts_result_t sts_write_move(sts_servo_t *servo, uint8_t acceleration, uint16_t goal, uint16_t speed_limit);

#ifdef UNIT_TESTING
sts_result_t sts_execute_command(sts_servo_t *servo, const sts_cmd_t *cmd);
sts_result_t sts_execute_read(sts_servo_t *servo, const sts_cmd_t *cmd);
#endif
