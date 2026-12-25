/**
 ******************************************************************************
 * @file           : sts_servo_cmd.c
 * @brief          : STS Servo Command Implementation
 * @author         : Grisham Balloo
 ******************************************************************************
 * @details
 * Implements the high-level command set for Feetech STS servo control,
 * built on top of the STS_Write8, STS_Write16, STS_Read8, and STS_Read16
 * register access primitives.
 *
 * All commands are stateless and route through the service layer command
 * engine  no direct protocol framing occurs at this level.
 *
 * @attention
 * Copyright (c) 2026 Grisham Balloo. All rights reserved.
 ******************************************************************************
 */
#include "sts_servo_cmd.h"
#include "sts_servo.h"
#include "sts_registers.h"
#include "sts_servo_internal.h"

/* In speed and PWM mode torque on starts the motor with the goal still in the servo, so that goal goes to 0 first. */
static sts_result_t torque_on(sts_servo_t *servo, uint8_t verified) {
    uint8_t mode = 0xFFU;   /* no valid mode */
    sts_result_t res = sts_read8_any_status(servo, STS_REG_OPERATION_MODE, &mode);
    if (res != STS_OK) {
        return res;
    }
    if (mode > (uint8_t)STS_MODE_STEP) {
        return STS_ERR_MODE;
    }

    if (mode == (uint8_t)STS_MODE_SPEED || mode == (uint8_t)STS_MODE_PWM) {
        uint8_t goal_reg = (mode == (uint8_t)STS_MODE_SPEED) ? STS_REG_GOAL_SPEED : STS_REG_GOAL_PWM;
        res = (verified != 0U) ? STS_Write16Verified(servo, goal_reg, 0U) : STS_Write16(servo, goal_reg, 0U);
        /* A fault flag does not mean the 0 was refused: go on, and return the torque write's result. */
        if (res != STS_OK && res != STS_ERR_HARDWARE) {
            return res;
        }
    }

    return (verified != 0U) ? STS_Write8Verified(servo, STS_REG_TORQUE_ENABLE, STS_TORQUE_ENABLE)
                            : STS_Write8(servo, STS_REG_TORQUE_ENABLE, STS_TORQUE_ENABLE);
}

sts_result_t STS_SetTorqueEnable(sts_servo_t *servo, uint32_t enable) {
    if (servo == NULL) {
        return STS_ERR_NULL_PTR;
    }
    if (enable > 1U) {
        return STS_ERR_INVALID_PARAM;
    }

    if (enable == 0U) {
        return STS_Write8(servo, STS_REG_TORQUE_ENABLE, STS_TORQUE_DISABLE);
    }
    return torque_on(servo, 0U);
}

sts_result_t STS_SetOperatingMode(sts_servo_t *servo, uint32_t mode) {
    if (servo == NULL) {
        return STS_ERR_NULL_PTR;
    }

    if (mode > STS_MODE_STEP) {
        return STS_ERR_INVALID_PARAM;
    }

    /* In PWM mode the next torque on starts the motor with whatever 0x2C holds. */
    if (mode == (uint32_t)STS_MODE_PWM) {
        sts_result_t res = STS_Write16(servo, STS_REG_GOAL_PWM, 0U);
        /* A fault flag does not mean the 0 was refused: go on, and return the mode write's result. */
        if (res != STS_OK && res != STS_ERR_HARDWARE) {
            return res;
        }
    }

    return STS_Write8(servo, STS_REG_OPERATION_MODE, (uint8_t)mode);
}

/* The casts below turn the two names into the 0 that the registers want. In a 16-bit variable they become 0, which is refused. */
_Static_assert((uint16_t)STS_SPEED_NO_LIMIT == 0U && (uint16_t)STS_ACCEL_NO_RAMP == 0U, "no limit and no ramp are 0 in the servo");
_Static_assert(STS_SPEED_NO_LIMIT != STS_ACCEL_NO_RAMP, "limit and ramp swapped must be refused, not run without a limit");

/* 0 is refused: a limit left out by mistake must not become a move at full speed. */
static uint8_t limits_are_valid(uint32_t speed_limit, uint32_t acceleration) {
    uint8_t speed_ok = (speed_limit == STS_SPEED_NO_LIMIT || (speed_limit != 0U && speed_limit <= STS_MAX_SPEED)) ? 1U : 0U;
    uint8_t accel_ok = (acceleration == STS_ACCEL_NO_RAMP || (acceleration != 0U && acceleration <= STS_MAX_ACCELERATION)) ? 1U : 0U;
    return (speed_ok != 0U && accel_ok != 0U) ? 1U : 0U;
}

/* In speed mode this write turns the wheel, and in position mode a step is a place: the servo has to be in the right mode. */
static sts_result_t move_in_mode(sts_servo_t *servo, sts_operating_mode_t needed, uint16_t goal, uint32_t speed_limit,
                                 uint32_t acceleration) {
    uint8_t mode = 0xFFU;   /* no valid mode */
    sts_result_t res = sts_read8_any_status(servo, STS_REG_OPERATION_MODE, &mode);
    if (res != STS_OK) {
        return res;
    }
    if (mode != (uint8_t)needed) {
        return STS_ERR_MODE;
    }
    return sts_write_move(servo, (uint8_t)acceleration, goal, (uint16_t)speed_limit);
}

sts_result_t STS_SetTargetPosition(sts_servo_t *servo, uint32_t position, uint32_t speed_limit, uint32_t acceleration) {
    if (servo == NULL) {
        return STS_ERR_NULL_PTR;
    }
    if (position > STS_MAX_POSITION || limits_are_valid(speed_limit, acceleration) == 0U) {
        return STS_ERR_INVALID_PARAM;
    }

    return move_in_mode(servo, STS_MODE_POSITION, (uint16_t)position, speed_limit, acceleration);
}

sts_result_t STS_GetPresentPosition(sts_servo_t *servo, uint16_t *position_out) {
    if (servo == NULL || position_out == NULL) {
        return STS_ERR_NULL_PTR;
    }
    return STS_Read16(servo, STS_REG_PRESENT_POSITION, position_out);
}

/* Only the two enum values: anything else would be truncated into the direction bit. */
static uint8_t direction_is_valid(uint32_t dir) {
    return (dir <= (uint32_t)STS_DIR_CW) ? 1U : 0U;
}

sts_result_t STS_SetTargetSpeed(sts_servo_t *servo, uint32_t speed, uint32_t dir) {
    if (servo == NULL) {
        return STS_ERR_NULL_PTR;
    }

    if ((speed > STS_MAX_SPEED && speed != STS_SPEED_NO_LIMIT) || direction_is_valid(dir) == 0U) {
        return STS_ERR_INVALID_PARAM;
    }

    uint16_t reg_val = (uint16_t)speed | ((uint16_t)dir * STS_SPEED_DIRECTION_BIT);
    return STS_Write16(servo, STS_REG_GOAL_SPEED, reg_val);
}

sts_result_t STS_GetPresentSpeed(sts_servo_t *servo, int16_t *speed_out) {
    if (servo == NULL || speed_out == NULL) {
        return STS_ERR_NULL_PTR;
    }
    uint16_t raw_val = 0U;
    sts_result_t res = STS_Read16(servo, STS_REG_PRESENT_SPEED, &raw_val);

    if (res == STS_OK) {
        /* Encoder runs at 2× position resolution; divide raw ticks/s by 2 to get steps/s. */
        int16_t true_speed = (int16_t)((raw_val & STS_SPEED_MAGNITUDE_MASK) / 2U);
        if (raw_val & STS_SPEED_DIRECTION_BIT) {
            *speed_out = -true_speed;
        } else {
            *speed_out = true_speed;
        }
    }
    return res;
}

sts_result_t STS_SetTargetAcceleration(sts_servo_t *servo, uint32_t acceleration) {
    if (servo == NULL) {
        return STS_ERR_NULL_PTR;
    }
    if (acceleration > STS_MAX_ACCELERATION && acceleration != STS_ACCEL_NO_RAMP) {
        return STS_ERR_INVALID_PARAM;
    }
    return STS_Write8(servo, STS_REG_ACCELERATION, (uint8_t)acceleration);
}

sts_result_t STS_SetTargetPWM(sts_servo_t *servo, uint32_t pwm, uint32_t dir) {
    if (servo == NULL) {
        return STS_ERR_NULL_PTR;
    }

    if (pwm > STS_MAX_PWM || direction_is_valid(dir) == 0U) {
        return STS_ERR_INVALID_PARAM;
    }

    /* The PWM direction bit is set for CCW, unlike the speed and step bit. A stop is always plain 0. */
    uint16_t dir_bit = (dir == (uint32_t)STS_DIR_CCW && pwm != 0U) ? STS_PWM_DIRECTION_BIT : 0U;
    return STS_Write16(servo, STS_REG_GOAL_PWM, (uint16_t)(pwm | dir_bit));
}

sts_result_t STS_SetTargetStep(sts_servo_t *servo, uint32_t steps, uint32_t dir, uint32_t speed_limit, uint32_t acceleration) {
    if (servo == NULL) {
        return STS_ERR_NULL_PTR;
    }

    if (steps > STS_MAX_STEP || direction_is_valid(dir) == 0U || limits_are_valid(speed_limit, acceleration) == 0U) {
        return STS_ERR_INVALID_PARAM;
    }

    uint16_t reg_val = (uint16_t)steps | ((uint16_t)dir * STS_SPEED_DIRECTION_BIT);
    return move_in_mode(servo, STS_MODE_STEP, reg_val, speed_limit, acceleration);
}

sts_result_t STS_SetTorqueLimit(sts_servo_t *servo, uint32_t limit) {
    if (servo == NULL) {
        return STS_ERR_NULL_PTR;
    }
    if (limit > STS_MAX_TORQUE) {
        return STS_ERR_INVALID_PARAM;
    }
    return STS_Write16(servo, STS_REG_TORQUE_LIMIT, (uint16_t)limit);
}

sts_result_t STS_GetPresentLoad(sts_servo_t *servo, int16_t *load_out) {
    if (servo == NULL || load_out == NULL) {
        return STS_ERR_NULL_PTR;
    }

    uint16_t raw_load = 0U;
    sts_result_t res = STS_Read16(servo, STS_REG_PRESENT_LOAD, &raw_load);

    if (res == STS_OK) {
        int16_t magnitude = (int16_t)(raw_load & STS_LOAD_MAGNITUDE_MASK);

        if (raw_load & STS_LOAD_DIRECTION_BIT) {
            *load_out = magnitude;
        } else {
            *load_out = -magnitude;
        }
    }
    return res;
}

sts_result_t STS_GetPresentVoltage(sts_servo_t *servo, uint8_t *voltage_out) {
    if (servo == NULL || voltage_out == NULL) {
        return STS_ERR_NULL_PTR;
    }
    return STS_Read8(servo, STS_REG_PRESENT_VOLTAGE, voltage_out);
}

sts_result_t STS_GetPresentTemperature(sts_servo_t *servo, uint8_t *temp_out) {
    if (servo == NULL || temp_out == NULL) {
        return STS_ERR_NULL_PTR;
    }
    return STS_Read8(servo, STS_REG_PRESENT_TEMP, temp_out);
}

sts_result_t STS_GetMovingStatus(sts_servo_t *servo, uint8_t *status_out) {
    if (servo == NULL || status_out == NULL) {
        return STS_ERR_NULL_PTR;
    }
    return STS_Read8(servo, STS_REG_MOVING_FLAG, status_out);
}

/* --- ID --- */

#define ID_FREE_PINGS 2U   /**< Pings at a new ID that have to stay without an answer */
#define ID_FIND_TRIES 6U   /**< 3 at each of the two IDs */

/* Anything but silence means that somebody is there. Asked twice, in case one answer gets lost. */
static uint8_t id_is_free(const sts_servo_t *servo, uint8_t id) {
    sts_servo_t probe = *servo;
    probe.id = id;
    for (uint32_t n = 0U; n < ID_FREE_PINGS; n++) {
        if (STS_servo_ping(&probe) != STS_ERR_TIMEOUT) {
            return 0U;
        }
    }
    return 1U;
}

/* Points the handle at the ID that answers, asking each in turn. */
static sts_result_t find_servo(sts_servo_t *servo, uint8_t first_id, uint8_t second_id) {
    sts_servo_t probe = *servo;
    sts_result_t res = STS_ERR_TIMEOUT;
    for (uint32_t n = 0U; n < ID_FIND_TRIES; n++) {
        uint8_t id = 0U;
        probe.id = ((n % 2U) == 0U) ? first_id : second_id;
        /* No ping: a late answer to the ID write, sent from the old ID, would pass for the answer to one. */
        res = sts_read8_any_status(&probe, STS_REG_ID, &id);
        if (res == STS_OK) {
            servo->id = probe.id;
            break;
        }
    }
    return res;
}

/* The servo uses the new ID after this, but has not saved it. */
static sts_result_t change_id(sts_servo_t *servo, uint8_t new_id) {
    const uint8_t old_id = servo->id;
    sts_result_t res = sts_check_torque_off(servo);   /* Shows as well that the servo is at its old ID */
    if (res != STS_OK) {
        return res;
    }
    if (id_is_free(servo, new_id) == 0U) {
        return STS_ERR_ID_IN_USE;
    }
    res = sts_close_lock(servo);
    if (res != STS_OK) {
        return res;
    }
    res = sts_write_register(servo, STS_REG_ID, new_id, STS_DATA_LEN_8BIT, STS_DEFAULT_TIMEOUT_MS);
    if (res == STS_ERR_CLOCK) {
        return res;
    }

    /* The answer to the write may be lost, so the servo is asked where it is now. */
    res = find_servo(servo, new_id, old_id);
    if (res != STS_OK) {
        return res;
    }
    return (servo->id == new_id) ? STS_OK : STS_ERR_VERIFY;
}

sts_result_t STS_SetID(sts_servo_t *servo, uint32_t new_id) {
    if (servo == NULL) {
        return STS_ERR_NULL_PTR;
    }
    /* A broadcast handle would renumber every servo on the bus. */
    if (new_id >= STS_ID_BROADCAST_SYNC || servo->id >= STS_ID_BROADCAST_SYNC) {
        return STS_ERR_INVALID_PARAM;
    }

    const uint8_t old_id = servo->id;
    sts_result_t res = (new_id != old_id) ? change_id(servo, (uint8_t)new_id) : STS_OK;
    if (res != STS_OK) {
        return res;
    }

    res = sts_save(servo, STS_REG_ID, (uint16_t)new_id, STS_DATA_LEN_8BIT);
    if (res != STS_OK && new_id != old_id) {
        /* A servo that has lost power in between is back at its old ID. */
        (void)find_servo(servo, (uint8_t)new_id, old_id);
    }
    return res;
}

/* --- Verified writes --- */

/* Confirmed (with or without a fault flag), a caller error or a stopped clock: nothing to gain from a re-send. */
static uint8_t verify_is_final(sts_result_t res) {
    return (res == STS_OK || res == STS_ERR_HARDWARE || res == STS_ERR_NULL_PTR || res == STS_ERR_INVALID_PARAM ||
            res == STS_ERR_CLOCK) ? 1U : 0U;
}

/* Absolute register: a second identical write gives the same final state, so one re-send is safe. */
static sts_result_t verify8_resend_once(sts_servo_t *servo, uint8_t reg, uint8_t value) {
    sts_result_t res = STS_Write8Verified(servo, reg, value);
    if (verify_is_final(res) == 0U) {
        res = STS_Write8Verified(servo, reg, value);
    }
    return res;
}

static sts_result_t verify16_resend_once(sts_servo_t *servo, uint8_t reg, uint16_t value) {
    sts_result_t res = STS_Write16Verified(servo, reg, value);
    if (verify_is_final(res) == 0U) {
        res = STS_Write16Verified(servo, reg, value);
    }
    return res;
}

sts_result_t STS_SetTorqueEnableVerified(sts_servo_t *servo, uint32_t enable) {
    if (servo == NULL) {
        return STS_ERR_NULL_PTR;
    }
    if (enable > 1U) {
        return STS_ERR_INVALID_PARAM;
    }
    if (enable == 0U) {
        return verify8_resend_once(servo, STS_REG_TORQUE_ENABLE, STS_TORQUE_DISABLE);
    }
    /* The second try starts with the mode again: a servo that restarted in between has its power-up mode and goal. */
    sts_result_t res = torque_on(servo, 1U);
    if (verify_is_final(res) == 0U) {
        res = torque_on(servo, 1U);
    }
    return res;
}

sts_result_t STS_SetOperatingModeVerified(sts_servo_t *servo, uint32_t mode) {
    if (servo == NULL) {
        return STS_ERR_NULL_PTR;
    }
    if (mode > STS_MODE_STEP) {
        return STS_ERR_INVALID_PARAM;
    }

    if (mode == (uint32_t)STS_MODE_PWM) {
        sts_result_t res = verify16_resend_once(servo, STS_REG_GOAL_PWM, 0U);
        if (res != STS_OK && res != STS_ERR_HARDWARE) {
            return res;
        }
    }
    return verify8_resend_once(servo, STS_REG_OPERATION_MODE, (uint8_t)mode);
}

sts_result_t STS_SetTorqueLimitVerified(sts_servo_t *servo, uint32_t limit) {
    if (servo == NULL) {
        return STS_ERR_NULL_PTR;
    }
    if (limit > STS_MAX_TORQUE) {
        return STS_ERR_INVALID_PARAM;
    }
    return verify16_resend_once(servo, STS_REG_TORQUE_LIMIT, (uint16_t)limit);
}
