#pragma once

#include "sts_servo.h"

/** @brief STS_Read8 that also accepts a reply flagging a fault: STS_OK whenever a value was read, STS_ERR_MALFORMED if a
 * flagged reply holds no readable value. */
sts_result_t sts_read8_any_status(sts_servo_t *servo, uint8_t reg_addr, uint8_t *value_out);

#ifdef UNIT_TESTING
sts_result_t sts_execute_command(sts_servo_t *servo, const sts_cmd_t *cmd);
sts_result_t sts_execute_read(sts_servo_t *servo, const sts_cmd_t *cmd);
#endif
