#include "Hw_utils.h"
#include "sts_servo_cmd.h"
#include "sts_servo.h"
#include "stm32f1xx_hal.h"
#include <stdlib.h>
#include <math.h>

sts_test_report_t test_report  = {0};
telem_sample_t    telem_buf[TELEM_MAX_SAMPLES];
uint16_t          telem_count  = 0U;

#define TEARDOWN_TARGET_POS  2048
#define HOMING_TOLERANCE     ((int)POS_TOLERANCE)
#define TEARDOWN_TIMEOUT_MS  5000
#define POLL_INTERVAL_MS     20

void Telem_Reset(void) {
    telem_count = 0U;
}

void Telem_Record(int16_t load, uint16_t pos) {
    if (telem_count < TELEM_MAX_SAMPLES) {
        telem_buf[telem_count].load = load;
        telem_buf[telem_count].pos  = pos;
        telem_count++;
    }
}

load_stats_t Telem_ComputeStats(void) {
    load_stats_t s = {0};
    if (telem_count == 0U) {
        return s;
    }

    s.n = telem_count;

    int32_t sum  = 0;
    int16_t peak = 0;
    for (uint16_t i = 0U; i < telem_count; i++) {
        int16_t v = telem_buf[i].load;
        sum += v;
        if (abs(v) > abs(peak)) { peak = v; }
    }
    s.mean = (int16_t)(sum / (int32_t)telem_count);
    s.peak = peak;

    float var = 0.0f;
    for (uint16_t i = 0U; i < telem_count; i++) {
        float diff = (float)telem_buf[i].load - (float)s.mean;
        var += diff * diff;
    }
    s.stddev = (uint16_t)sqrtf(var / (float)telem_count);

    return s;
}

sts_result_t Hw_ClearRegister16(sts_servo_t *servo, uint8_t reg_addr) {
    sts_result_t res = STS_ERR_HARDWARE;
    for (uint8_t i = 0U; i < 3U; i++) {
        uint16_t rb = 0xFFFFU;
        res = STS_Write16(servo, reg_addr, 0U);
        if (res == STS_OK) {
            res = STS_Read16(servo, reg_addr, &rb);
        }
        if (res == STS_OK) {
            if (rb == 0U) { return STS_OK; }
            res = STS_ERR_HARDWARE; /* written and read, but not 0 */
        }
    }
    return res;
}

/* Keeps the first failure of a teardown step and says which step it was. */
static void teardown_note(sts_result_t *first_err, sts_result_t res, const char *what) {
    if (res != STS_OK) {
        SEGGER_RTT_printf(0, "Teardown: %s failed (Err: %d)\n", what, (int)res);
        if (*first_err == STS_OK) { *first_err = res; }
    }
}

sts_result_t STS_Setup(sts_servo_t *servo) {
    SEGGER_RTT_WriteString(0, "--- Homing Servo (Setup) ---\n");

    /* A board that restarts between the mode changes of test 45 leaves speed mode behind. */
    uint8_t mode = 0xFFU;
    sts_result_t res = STS_Read8(servo, STS_REG_OPERATION_MODE, &mode);
    if (res == STS_OK && mode != (uint8_t)STS_MODE_POSITION) {
        SEGGER_RTT_printf(0, "Servo was in mode %d, selecting position mode\n", (int)mode);
        res = STS_SetOperatingModeVerified(servo, STS_MODE_POSITION);
        HAL_Delay(POLL_INTERVAL_MS);
    }
    if (res != STS_OK) { return res; }

    uint16_t current_pos;
    if (STS_GetPresentPosition(servo, &current_pos) == STS_OK) {
        if (abs(current_pos - TEARDOWN_TARGET_POS) <= HOMING_TOLERANCE) {
            SEGGER_RTT_WriteString(0, "Servo already at home position. Skipping move.\n");
            return STS_OK;
        }
    }

    res = STS_SetTargetPosition(servo, TEARDOWN_TARGET_POS, STS_SPEED_NO_LIMIT, STS_ACCEL_NO_RAMP);
    if (res != STS_OK) { return res; }

    uint32_t start_time     = HAL_GetTick();
    uint8_t  target_reached = 0;
    while ((HAL_GetTick() - start_time) < 2000U) {
        if (STS_GetPresentPosition(servo, &current_pos) == STS_OK) {
            if (abs(current_pos - TEARDOWN_TARGET_POS) <= HOMING_TOLERANCE) {
                target_reached = 1;
                break;
            }
        }
        HAL_Delay(10U);
    }

    if (target_reached) {
        SEGGER_RTT_WriteString(0, "Setup homing successful.\n");
        return STS_OK;
    }
    SEGGER_RTT_WriteString(0, "CRITICAL: Setup homing TIMEOUT! Servo jammed?\n");
    return STS_ERR_TIMEOUT;
}

sts_result_t STS_Teardown(sts_servo_t *servo) {
    if (servo->is_online != STS_ONLINE) { return STS_ERR_HARDWARE; }

    SEGGER_RTT_WriteString(0, "--- Hardware Teardown ---\n");

    /* The servo's RAM registers survive STM32 resets as long as servo power is on. Every move
     * brings its own limit and ramp, and the goal sent alone in the torque test uses values from
     * the same run, so of these only an old torque limit can reach the next run. Every step is
     * attempted; the first failure fails the teardown. */
    sts_result_t first_err = STS_OK;
    teardown_note(&first_err, Hw_ClearRegister16(servo, STS_REG_GOAL_TIME), "clearing goal time");
    teardown_note(&first_err, Hw_ClearRegister16(servo, STS_REG_GOAL_SPEED), "clearing goal speed");
    teardown_note(&first_err, STS_SetTorqueLimit(servo, STS_MAX_TORQUE), "restoring the torque limit");
    teardown_note(&first_err, STS_SetTargetAcceleration(servo, ACCEL_DEFAULT), "restoring the acceleration");
    teardown_note(&first_err, STS_SetTargetPosition(servo, TEARDOWN_TARGET_POS, STS_SPEED_NO_LIMIT, STS_ACCEL_NO_RAMP),
                  "the homing move command");

    uint32_t start_time     = HAL_GetTick();
    uint8_t  target_reached = 0;
    while ((HAL_GetTick() - start_time) < TEARDOWN_TIMEOUT_MS) {
        uint16_t current_pos;
        if (STS_GetPresentPosition(servo, &current_pos) == STS_OK) {
            test_report.pos = current_pos;
            if (abs(current_pos - TEARDOWN_TARGET_POS) <= HOMING_TOLERANCE) {
                target_reached = 1;
                break;
            }
        }
        HAL_Delay(POLL_INTERVAL_MS);
    }

    if (target_reached) {
        SEGGER_RTT_WriteString(0, "Teardown homing successful.\n");
        return first_err;
    }

    SEGGER_RTT_printf(0, "CRITICAL: Teardown homing TIMEOUT or STUCK! (pos=%d, target=%d)\n",
                      (int)test_report.pos, TEARDOWN_TARGET_POS);
    sts_result_t off_res = STS_SetTorqueEnable(servo, 0);
    if (off_res != STS_OK) {
        SEGGER_RTT_printf(0, "CRITICAL: torque off failed (Err: %d). Servo may still be driving.\n", (int)off_res);
    }
    return (first_err != STS_OK) ? first_err : STS_ERR_TIMEOUT;
}
