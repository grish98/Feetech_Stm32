#include "Hw_Tests.h"
#include "Hw_utils.h"
#include "stm32f1xx_hal.h"
#include "sts_protocol.h"
#include "sts_servo.h"
#include "SEGGER_RTT.h"
#include <stdint.h>
#include <string.h>
#include "sts_servo_cmd.h"
#include "sts_registers.h"

#define TARGET_POS_TEST        3000U
#define START_POS_OFFSET       1000U

#define VOLT_MIN               90U
#define VOLT_MAX               130U
#define TEMP_MAX               80U

#define TEST_TORQUE_LIMIT      800U
#define HOLDING_LOAD_MAX       300
#define HOLDING_LOAD_MIN      -300

#define DELAY_POST_MOVE        50U
#define DELAY_UART             2U
#define DELAY_POLL_INTERVAL    10U
#define TEST_MOVE_TIMEOUT      4000U
#define TEST_ACCEL_MOVE_TIMEOUT 8000U
#define TEST_SPEED_TIMEOUT     7000U

#define TORQUE_OFF 0U
#define TORQUE_ON  1U

/* Failure IDs of calls a test group depends on. Like the quiescence gates (33 to 35),
 * they are counted only when they fail. */
#define TEST_ID_PREP_POS       41U
#define TEST_ID_PREP_SPEED     42U
#define TEST_ID_PREP_ACCEL     43U
#define TEST_ID_PREP_MOVING    44U

#define TARGET_TEST_SPEED      1000U  // steps/s
#define MIN_SPEED              750U   // steps/s; below target to tolerate ramp-up averaging
#define MAX_SPEED_MARGIN       150U   // upper bound = target + margin; catches moves that run without the limit
#define TARGET_SLOW_ACCEL      10U    // lower register value = slower ramp on STS servos
/* Written before a timed move, which brings other values: if these stay in force, the test fails. */
#define OLD_TEST_SPEED         2000U
#define OLD_ACCEL              STS_MAX_ACCELERATION
#define MIN_SLOW_MOVE_TIME_MS  1500U  // 2000-step move (1000 to 3000): measured 2607 to 2630 ms with accel=10 and 427 ms with accel=0; threshold sits midway
#define ACCEL_TRACE_SAMPLES    20U    // one sample per ACCEL_TRACE_PERIOD_MS covers the 8 s move timeout
#define ACCEL_TRACE_PERIOD_MS  500U
#define ACCEL_SLOW_MOVE_MS     3500U  // the move takes about 2610 ms; much longer ones are traced
#define MODE_CHANGE_COMMANDS   2U     // the lock read and the mode written; more if the lock was open
#define MIN_TORQUE_OFF_MOVE    1000U  // steps in 500 ms; measured 1980 to 1985, and 112 to 473 when the servo had dropped a write before it
#define MOVING_TEST_TARGET     2000U  // mid-range stop position; avoids overshoot at the edge (position 0)


static sts_result_t Test_Ping(sts_servo_t *servo) {
    SEGGER_RTT_WriteString(0, "--- Ping Test ---\n");

    sts_result_t res = STS_servo_ping(servo);

    TEST_ASSERT(res == STS_OK, 1, res, "Ping failed!");
    TEST_ASSERT(servo->is_online == STS_ONLINE, 2, STS_ERR_HARDWARE, "Servo not online!");
    return res;
}

static sts_result_t Test_Sensors(sts_servo_t *servo) {
    SEGGER_RTT_WriteString(0, "--- Sensor Protocol Validation ---\n");
    sts_result_t res;

    res = STS_GetPresentVoltage(servo, &test_report.volt);
    TEST_ASSERT(res == STS_OK, 3, res, "UART Rx Failed: Could not read voltage");

    res = STS_GetPresentTemperature(servo, &test_report.temp);
    TEST_ASSERT(res == STS_OK, 4, res, "UART Rx Failed: Could not read temperature");

    SEGGER_RTT_printf(0, ">> Telemetry - Voltage: %d (0.1V), Temp: %d C\n", test_report.volt, test_report.temp);

    TEST_ASSERT(test_report.volt >= VOLT_MIN && test_report.volt <= VOLT_MAX, 5, STS_ERR_HARDWARE, "Voltage out of safe operating range");
    TEST_ASSERT(test_report.temp <= TEMP_MAX, 6, STS_ERR_HARDWARE, "Temperature out of safe operating range");

    return STS_OK;
}

static sts_result_t WaitServoQuiescent(sts_servo_t *servo, const char *label) {
    uint8_t  mv  = 0U;
    int16_t  spd = 0;
    int16_t  ld  = 0;
    uint16_t gs  = 0xFFFFU;
    sts_result_t r_mv  = STS_GetMovingStatus(servo, &mv);
    sts_result_t r_spd = STS_GetPresentSpeed(servo, &spd);
    sts_result_t r_ld  = STS_GetPresentLoad(servo, &ld);
    sts_result_t r_gs  = STS_Read16(servo, STS_REG_GOAL_SPEED, &gs);
    SEGGER_RTT_printf(0, ">> Pre-move [%s]: moving=%d  speed=%d  load=%d  goal_speed=%d\n",
                      label, mv, spd, ld, gs);
    if (r_mv != STS_OK || r_spd != STS_OK || r_ld != STS_OK || r_gs != STS_OK) {
        SEGGER_RTT_printf(0, ">> Pre-move [%s]: read failed (results %d %d %d %d)\n",
                          label, (int)r_mv, (int)r_spd, (int)r_ld, (int)r_gs);
        if (r_mv != STS_OK)  { return r_mv; }
        if (r_spd != STS_OK) { return r_spd; }
        if (r_ld != STS_OK)  { return r_ld; }
        return r_gs;
    }
    if (mv != 0U) {
        test_report.quiescence_waits++;
        uint32_t wait_start = HAL_GetTick();
        while ((HAL_GetTick() - wait_start) < 2000U) {
            HAL_Delay(20U);
            uint8_t now = 1U;   /* a servo that flags a fault does not count as at rest */
            if (STS_GetMovingStatus(servo, &now) == STS_OK && now == 0U) { mv = 0U; break; }
        }
        uint32_t waited_ms = HAL_GetTick() - wait_start;
        SEGGER_RTT_printf(0, ">> Waited %lums for quiescence%s\n",
                          waited_ms, (mv != 0U) ? " — TIMEOUT (servo still moving)" : "");
        if (mv != 0U) {
            return STS_ERR_TIMEOUT;
        }
    }
    return STS_OK;
}

/* Compares both registers with the limit and ramp of the last move; 0 is no limit or no ramp. */
static sts_result_t CheckMoveSettings(sts_servo_t *servo, const char *label, uint16_t limit, uint8_t ramp) {
    uint16_t limit_rb = 0xFFFFU;
    uint8_t  ramp_rb  = 0xFFU;
    sts_result_t r_limit = STS_Read16(servo, STS_REG_GOAL_SPEED, &limit_rb);
    sts_result_t r_ramp  = STS_Read8(servo, STS_REG_ACCELERATION, &ramp_rb);
    SEGGER_RTT_printf(0, ">> Move [%s]: limit=%d (expected %d)  ramp=%d (expected %d)\n",
                      label, (int)limit_rb, (int)limit, (int)ramp_rb, (int)ramp);
    if (r_limit != STS_OK) { return r_limit; }
    if (r_ramp != STS_OK)  { return r_ramp; }
    return (limit_rb == limit && ramp_rb == ramp) ? STS_OK : STS_ERR_HARDWARE;
}

/* Selects a mode as an application does. The driver has to check the lock each time: with it open the servo would save the mode. */
static sts_result_t CheckModeChange(sts_servo_t *servo, uint32_t mode) {
    uint32_t before = servo->bus->total_transactions;
    sts_result_t res = STS_SetOperatingMode(servo, mode);
    uint32_t commands = servo->bus->total_transactions - before;
    uint8_t mode_rb = 0xFFU;
    uint8_t lock_rb = 0xFFU;
    sts_result_t r_mode = STS_Read8(servo, STS_REG_OPERATION_MODE, &mode_rb);
    sts_result_t r_lock = STS_Read8(servo, STS_REG_SETTINGS_LOCK, &lock_rb);
    SEGGER_RTT_printf(0, ">> Mode change to %d: result %d, %d commands  mode=%d (read result %d)  lock=%d (read result %d)\n",
                      (int)mode, (int)res, (int)commands, (int)mode_rb, (int)r_mode, (int)lock_rb, (int)r_lock);
    if (res != STS_OK)    { return res; }
    if (r_mode != STS_OK) { return r_mode; }
    if (r_lock != STS_OK) { return r_lock; }
    return (commands == MODE_CHANGE_COMMANDS && mode_rb == mode && lock_rb == STS_LOCK_CLOSED) ? STS_OK : STS_ERR_HARDWARE;
}

static sts_result_t Test_Pos(sts_servo_t *servo) {
    SEGGER_RTT_WriteString(0, "--- Position Control Validation ---\n");

    PREP_CHECK(Hw_ClearRegister16(servo, STS_REG_GOAL_TIME), TEST_ID_PREP_POS, "Goal time not cleared");
    PREP_CHECK(Hw_ClearRegister16(servo, STS_REG_GOAL_SPEED), TEST_ID_PREP_POS, "Goal speed not cleared");
    PREP_CHECK(STS_SetTargetAcceleration(servo, ACCEL_DEFAULT), TEST_ID_PREP_POS, "Acceleration write failed");
    HAL_Delay(50U);

    Telem_Reset();

    PREP_CHECK(STS_SetTargetPosition(servo, START_POS_OFFSET, STS_SPEED_NO_LIMIT, STS_ACCEL_NO_RAMP), TEST_ID_PREP_POS,
               "Move to start failed");
    uint32_t settle_elapsed = 0U;
    {
        uint32_t settle_start = HAL_GetTick();
        uint16_t settle_pos   = 0xFFFFU;
        do {
            HAL_Delay(20U);
            STS_GetPresentPosition(servo, &settle_pos);
        } while (settle_pos > (START_POS_OFFSET + POS_TOLERANCE) &&
                 (HAL_GetTick() - settle_start) < 5000U);
        settle_elapsed = HAL_GetTick() - settle_start;
    }
    uint16_t pos_after_settle = 0U;
    PREP_CHECK(STS_GetPresentPosition(servo, &pos_after_settle), TEST_ID_PREP_POS, "Position read after settle failed");
    SEGGER_RTT_printf(0, ">> Settle: final=%d  elapsed=%dms  (target ~%d)\n",
                      pos_after_settle, settle_elapsed, START_POS_OFFSET);
    HAL_Delay(50U);

    PREP_CHECK(STS_SetTorqueLimit(servo, TEST_TORQUE_LIMIT), TEST_ID_PREP_POS, "Torque limit write failed");
    uint16_t torque_rb = 0U;
    sts_result_t torque_rb_res = STS_Read16(servo, STS_REG_TORQUE_LIMIT, &torque_rb);
    SEGGER_RTT_printf(0, ">> Torque Limit: commanded=%d, readback=%d\n", TEST_TORQUE_LIMIT, torque_rb);
    sts_result_t torque_rb_err = (torque_rb_res != STS_OK) ? torque_rb_res : STS_ERR_HARDWARE;
    TEST_ASSERT(torque_rb_res == STS_OK && torque_rb == TEST_TORQUE_LIMIT, 38, torque_rb_err,
                "Torque limit did not read back as written");

    ASSERT_QUIESCENT(servo, "Pos", 33);

    sts_result_t res = STS_SetTargetPosition(servo, TARGET_POS_TEST, STS_SPEED_NO_LIMIT, STS_ACCEL_NO_RAMP);
    TEST_ASSERT(res == STS_OK, 7, res, "Tx Failed: Move Command");
    HAL_Delay(100U);

    UART_HandleTypeDef *huart = (UART_HandleTypeDef *)servo->bus->port_handle;

    uint32_t start_time         = HAL_GetTick();
    uint8_t  target_reached     = 0;
    uint8_t  consecutive_errors = 0;
    int16_t  current_load       = 0;
    sts_result_t loop_res       = STS_OK;

    while ((HAL_GetTick() - start_time) < TEST_MOVE_TIMEOUT) {
        loop_res = STS_GetPresentPosition(servo, &test_report.pos);

        if (loop_res != STS_OK) {
            consecutive_errors++;
            if (consecutive_errors == 1U) {
                uint32_t err = HAL_UART_GetError(huart);
                SEGGER_RTT_printf(0, ">> Test 8 Loop Error. HAL Error Code: 0x%08X\n", err);
            }
            if (consecutive_errors >= 5U) { break; }
            HAL_Delay(50U);
            continue;
        }
        consecutive_errors = 0U;

        HAL_Delay(DELAY_UART);

        if (STS_GetPresentLoad(servo, &current_load) == STS_OK) {
            Telem_Record(current_load, test_report.pos);
        }

        if (test_report.pos >= (TARGET_POS_TEST - POS_TOLERANCE) &&
            test_report.pos <= (TARGET_POS_TEST + POS_TOLERANCE)) {
            uint16_t confirm_pos = 0U;
            if (STS_GetPresentPosition(servo, &confirm_pos) == STS_OK &&
                confirm_pos >= (TARGET_POS_TEST - POS_TOLERANCE) &&
                confirm_pos <= (TARGET_POS_TEST + POS_TOLERANCE)) {
                target_reached = 1;
                break;
            }
        }

        HAL_Delay(DELAY_POLL_INTERVAL);
    }

    TEST_ASSERT(loop_res == STS_OK, 8, loop_res, "UART Rx Failed: Bus died during polling");
    TEST_ASSERT(target_reached, 9, STS_ERR_TIMEOUT, "Servo failed to reach commanded state");

    HAL_Delay(DELAY_POST_MOVE);
    sts_result_t hold_res = STS_GetPresentLoad(servo, &test_report.holding_load);

    load_stats_t ls = Telem_ComputeStats();
    SEGGER_RTT_printf(0, ">> Load Profile:  n=%-3d  mean=%-5d  peak=%-5d  stddev=%d\n",
                      ls.n, ls.mean, ls.peak, ls.stddev);
    SEGGER_RTT_printf(0, ">> Holding Load:  %d\n", test_report.holding_load);

    TEST_ASSERT(ls.n >= 1U && abs(ls.peak) <= TEST_TORQUE_LIMIT, 10, STS_ERR_HARDWARE,
                "No load sample taken, or peak load above the torque limit");
    sts_result_t hold_err = (hold_res != STS_OK) ? hold_res : STS_ERR_HARDWARE;
    TEST_ASSERT(hold_res == STS_OK &&
                test_report.holding_load >= HOLDING_LOAD_MIN &&
                test_report.holding_load <= HOLDING_LOAD_MAX, 11, hold_err,
                "Holding load unreadable or out of the expected range");

    PREP_CHECK(STS_SetTorqueLimit(servo, STS_MAX_TORQUE), TEST_ID_PREP_POS, "Torque limit restore failed");
    return STS_OK;
}

static sts_result_t Test_Speed(sts_servo_t *servo) {
    SEGGER_RTT_WriteString(0, "--- Speed Profiling Validation ---\n");

    PREP_CHECK(STS_Write16(servo, STS_REG_GOAL_TIME,  0U), TEST_ID_PREP_SPEED, "Goal time write failed");
    PREP_CHECK(STS_Write16(servo, STS_REG_GOAL_SPEED, 0U), TEST_ID_PREP_SPEED, "Goal speed write failed");
    PREP_CHECK(STS_SetTargetAcceleration(servo, ACCEL_DEFAULT), TEST_ID_PREP_SPEED, "Acceleration write failed");

    PREP_CHECK(STS_SetTargetPosition(servo, START_POS_OFFSET, STS_SPEED_NO_LIMIT, STS_ACCEL_NO_RAMP), TEST_ID_PREP_SPEED,
               "Move to start failed");
    {
        uint32_t settle_start = HAL_GetTick();
        uint16_t settle_pos   = TARGET_POS_TEST;
        do {
            HAL_Delay(20U);
            STS_GetPresentPosition(servo, &settle_pos);
        } while (settle_pos > (START_POS_OFFSET + POS_TOLERANCE) &&
                 (HAL_GetTick() - settle_start) < 5000U);
    }

    ASSERT_QUIESCENT(servo, "Speed", 34);

    uint16_t start_pos = 0;
    PREP_CHECK(STS_GetPresentPosition(servo, &start_pos), TEST_ID_PREP_SPEED, "Start position read failed");
    SEGGER_RTT_printf(0, ">> Start Pos: %d (should be ~%d)\n", start_pos, START_POS_OFFSET);

    PREP_CHECK(STS_SetTargetSpeed(servo, OLD_TEST_SPEED, STS_DIR_CCW), TEST_ID_PREP_SPEED,
               "Goal speed write failed");
    PREP_CHECK(STS_SetTargetAcceleration(servo, TARGET_SLOW_ACCEL), TEST_ID_PREP_SPEED, "Acceleration write failed");

    uint16_t goal_speed_rb = 0U;
    sts_result_t speed_rb_res = STS_Read16(servo, STS_REG_GOAL_SPEED, &goal_speed_rb);
    SEGGER_RTT_printf(0, ">> Goal Speed: commanded=%d, readback=%d (steps/s)\n",
                      OLD_TEST_SPEED, goal_speed_rb);
    sts_result_t speed_rb_err = (speed_rb_res != STS_OK) ? speed_rb_res : STS_ERR_HARDWARE;
    TEST_ASSERT(speed_rb_res == STS_OK && goal_speed_rb == OLD_TEST_SPEED, 39, speed_rb_err,
                "Goal speed did not read back as written");

    sts_result_t res = STS_SetTargetPosition(servo, TARGET_POS_TEST, TARGET_TEST_SPEED, STS_ACCEL_NO_RAMP);
    TEST_ASSERT(res == STS_OK, 12, res, "UART Tx Failed: Speed Move Command");

    res = CheckMoveSettings(servo, "Speed", TARGET_TEST_SPEED, 0U);
    TEST_ASSERT(res == STS_OK, 40, res, "Limit or ramp of the move wrong, or not readable");

    uint32_t start_time         = HAL_GetTick();
    uint8_t  target_reached     = 0;
    uint8_t  consecutive_errors = 0;
    uint8_t  total_errors       = 0;
    sts_result_t loop_res       = STS_OK;

    while ((HAL_GetTick() - start_time) < TEST_SPEED_TIMEOUT) {
        loop_res = STS_GetPresentPosition(servo, &test_report.pos);
        if (loop_res != STS_OK) {
            consecutive_errors++;
            total_errors++;
            if (consecutive_errors >= 5U) break;
            HAL_Delay(50U);
            continue;
        }
        consecutive_errors = 0U;

        if (test_report.pos >= (TARGET_POS_TEST - POS_TOLERANCE) &&
            test_report.pos <= (TARGET_POS_TEST + POS_TOLERANCE)) {
            /* Require a second read to confirm — a single corrupt byte can land pos
             * inside the target window without the servo being there */
            uint16_t confirm_pos = 0U;
            if (STS_GetPresentPosition(servo, &confirm_pos) == STS_OK &&
                confirm_pos >= (TARGET_POS_TEST - POS_TOLERANCE) &&
                confirm_pos <= (TARGET_POS_TEST + POS_TOLERANCE)) {
                target_reached = 1;
                break;
            }
            total_errors++;
        }
        HAL_Delay(DELAY_POLL_INTERVAL);
    }

    uint32_t end_time = HAL_GetTick();

    sts_result_t speed_clear_res = STS_SetTargetSpeed(servo, 0, STS_DIR_CCW);

    TEST_ASSERT(loop_res == STS_OK, 13, loop_res, "UART Rx Failed: Bus dead (5 consecutive failures)");
    TEST_ASSERT(target_reached, 14, STS_ERR_TIMEOUT, "Servo failed to reach commanded state");
    TEST_REQUIRE(speed_clear_res == STS_OK, TEST_ID_PREP_SPEED, speed_clear_res, "Goal speed clear after the move failed");

    uint32_t total_time_ms = end_time - start_time;
    if (total_time_ms == 0) {
        total_time_ms = 1;
    }
    int32_t distance    = abs((int32_t)test_report.pos - (int32_t)start_pos);
    float actual_speed  = ((float)distance / (float)total_time_ms) * 1000.0f;

    SEGGER_RTT_printf(0, ">> Avg Speed:    %d steps/s  (limit: %d, max: %d, uart_errors: %d)\n",
                      (int)actual_speed, TARGET_TEST_SPEED, STS_MAX_SPEED, total_errors);

    TEST_ASSERT((int)actual_speed >= (int)MIN_SPEED &&
                (int)actual_speed <= (int)(TARGET_TEST_SPEED + MAX_SPEED_MARGIN),
                15, STS_ERR_HARDWARE,
                "Avg speed outside expected range");

    return STS_OK;
}

static sts_result_t Test_Accel(sts_servo_t *servo) {
    SEGGER_RTT_WriteString(0, "--- Acceleration Command Validation ---\n");

    PREP_CHECK(STS_Write16(servo, STS_REG_GOAL_TIME,  0U), TEST_ID_PREP_ACCEL, "Goal time write failed");
    PREP_CHECK(STS_Write16(servo, STS_REG_GOAL_SPEED, 0U), TEST_ID_PREP_ACCEL, "Goal speed write failed");
    PREP_CHECK(STS_SetTargetPosition(servo, START_POS_OFFSET, STS_SPEED_NO_LIMIT, STS_ACCEL_NO_RAMP), TEST_ID_PREP_ACCEL,
               "Move to start failed");
    {
        uint32_t settle_start = HAL_GetTick();
        uint16_t settle_pos   = TARGET_POS_TEST;
        do {
            HAL_Delay(20U);
            STS_GetPresentPosition(servo, &settle_pos);
        } while (settle_pos > (START_POS_OFFSET + POS_TOLERANCE) &&
                 (HAL_GetTick() - settle_start) < 5000U);
    }
    HAL_Delay(50U);
    ASSERT_QUIESCENT(servo, "Accel", 35);

    uint16_t accel_start_pos = 0xFFFFU;
    PREP_CHECK(STS_GetPresentPosition(servo, &accel_start_pos), TEST_ID_PREP_ACCEL, "Start position read failed");
    SEGGER_RTT_printf(0, ">> Accel Start Pos: %d (should be ~%d)\n", accel_start_pos, START_POS_OFFSET);

    PREP_CHECK(STS_SetTargetSpeed(servo, TARGET_TEST_SPEED, STS_DIR_CCW), TEST_ID_PREP_ACCEL, "Goal speed write failed");
    sts_result_t res = STS_SetTargetAcceleration(servo, OLD_ACCEL);
    TEST_ASSERT(res == STS_OK, 16, res, "UART Tx Failed: Accel Command");

    uint8_t hardware_accel_state = 0;
    res = STS_Read8(servo, STS_REG_ACCELERATION, &hardware_accel_state);
    TEST_ASSERT(res == STS_OK, 17, res, "UART Rx Failed: Accel Readback");

    SEGGER_RTT_printf(0, ">> Hardware Accel Register: %d\n", hardware_accel_state);
    TEST_ASSERT(hardware_accel_state == OLD_ACCEL, 18, STS_ERR_HARDWARE, "Hardware rejected Acceleration write!");

    /* The move brings no limit, so the ramp alone sets the time: about 2610 ms with ramp 10,
     * 427 ms without a ramp. About 2790 ms means it ran with a limit of 1000. */
    PREP_CHECK(STS_SetTargetPosition(servo, TARGET_POS_TEST, STS_SPEED_NO_LIMIT, TARGET_SLOW_ACCEL), TEST_ID_PREP_ACCEL,
               "Move command failed");
    PREP_CHECK(CheckMoveSettings(servo, "Accel", 0U, TARGET_SLOW_ACCEL), TEST_ID_PREP_ACCEL,
               "Limit or ramp of the move wrong, or not readable");

    uint32_t start_time           = HAL_GetTick();
    uint8_t  target_reached_accel = 0;
    uint8_t  consecutive_errors   = 0;
    uint16_t trace_ms[ACCEL_TRACE_SAMPLES];
    uint16_t trace_pos[ACCEL_TRACE_SAMPLES];
    int16_t  trace_load[ACCEL_TRACE_SAMPLES];
    uint8_t  trace_n = 0U;

    while (1) {
        res = STS_GetPresentPosition(servo, &test_report.pos);
        if (res != STS_OK) {
            consecutive_errors++;
            if (consecutive_errors >= 5U) { break; }
            HAL_Delay(50U);
            continue;
        }
        consecutive_errors = 0U;

        uint32_t elapsed_ms = HAL_GetTick() - start_time;
        if (trace_n < ACCEL_TRACE_SAMPLES && elapsed_ms >= ((uint32_t)trace_n * ACCEL_TRACE_PERIOD_MS)) {
            int16_t trace_ld = 0;
            (void)STS_GetPresentLoad(servo, &trace_ld);
            trace_ms[trace_n]   = (uint16_t)elapsed_ms;
            trace_pos[trace_n]  = test_report.pos;
            trace_load[trace_n] = trace_ld;
            trace_n++;
        }

        if (test_report.pos >= (TARGET_POS_TEST - POS_TOLERANCE) &&
            test_report.pos <= (TARGET_POS_TEST + POS_TOLERANCE)) {
            target_reached_accel = 1;
            break;
        }

        if ((HAL_GetTick() - start_time) > TEST_ACCEL_MOVE_TIMEOUT) { break; }
        HAL_Delay(DELAY_POLL_INTERVAL);
    }

    uint32_t total_move_time = HAL_GetTick() - start_time;

    uint8_t accel_post_move = 0U;
    sts_result_t accel_post_res = STS_Read8(servo, STS_REG_ACCELERATION, &accel_post_move);

    SEGGER_RTT_printf(0, ">> Telemetry - Accel Move Time: %d ms\n", total_move_time);
    SEGGER_RTT_printf(0, ">> Accel reg post-move: %d (expected %d)\n", accel_post_move, TARGET_SLOW_ACCEL);
    if (accel_post_res != STS_OK) {
        SEGGER_RTT_printf(0, ">> Accel reg post-move read failed (Err: %d); the value above is not a reading\n",
                          (int)accel_post_res);
    }

    /* A move that timed out or ran slow: show how it went and the state the servo ended in. */
    if (target_reached_accel == 0U || total_move_time > ACCEL_SLOW_MOVE_MS) {
        for (uint8_t i = 0U; i < trace_n; i++) {
            SEGGER_RTT_printf(0, ">> Accel trace: t=%dms pos=%d load=%d\n",
                              (int)trace_ms[i], (int)trace_pos[i], (int)trace_load[i]);
            HAL_Delay(5U); /* lets the debug probe drain the 1 KB log buffer */
        }
        uint16_t end_pos = 0xFFFFU;
        uint16_t end_goal = 0xFFFFU;
        int16_t  end_load = 0;
        int16_t  end_speed = 0;
        uint8_t  end_moving = 0xFFU;
        uint8_t  end_torque = 0xFFU;
        uint8_t  end_status = 0xFFU;
        sts_result_t r_pos    = STS_GetPresentPosition(servo, &end_pos);
        sts_result_t r_goal   = STS_Read16(servo, STS_REG_GOAL_POSITION, &end_goal);
        sts_result_t r_load   = STS_GetPresentLoad(servo, &end_load);
        sts_result_t r_speed  = STS_GetPresentSpeed(servo, &end_speed);
        sts_result_t r_moving = STS_GetMovingStatus(servo, &end_moving);
        sts_result_t r_torque = STS_Read8(servo, STS_REG_TORQUE_ENABLE, &end_torque);
        sts_result_t r_status = STS_Read8(servo, STS_REG_STATUS_ERROR, &end_status);
        SEGGER_RTT_printf(0, ">> Accel end state: pos=%d goal=%d load=%d speed=%d\n",
                          (int)end_pos, (int)end_goal, (int)end_load, (int)end_speed);
        SEGGER_RTT_printf(0, ">> Accel end state: moving=%d torque=%d status=0x%02X\n",
                          (int)end_moving, (int)end_torque, (unsigned int)end_status);
        SEGGER_RTT_printf(0, ">> Accel end state read results: %d %d %d %d %d %d %d (0 = read OK)\n",
                          (int)r_pos, (int)r_goal, (int)r_load, (int)r_speed,
                          (int)r_moving, (int)r_torque, (int)r_status);
    }

    TEST_ASSERT(target_reached_accel, 19, STS_ERR_TIMEOUT, "Accel move timed out — servo did not reach target");
    TEST_REQUIRE(accel_post_res == STS_OK, TEST_ID_PREP_ACCEL, accel_post_res, "Acceleration read after the move failed");

    /* Test 20 has one outcome: the move started from the start position and took at least the slow-ramp time. */
    uint8_t start_valid = (accel_start_pos >= (START_POS_OFFSET - POS_TOLERANCE) &&
                           accel_start_pos <= (START_POS_OFFSET + POS_TOLERANCE)) ? 1U : 0U;
    uint8_t slow_enough = (total_move_time >= MIN_SLOW_MOVE_TIME_MS) ? 1U : 0U;
    if (start_valid == 0U) {
        SEGGER_RTT_printf(0, ">> Test 20: move started at %d, outside the start tolerance, so its time proves nothing\n",
                          accel_start_pos);
    } else if (slow_enough == 0U) {
        SEGGER_RTT_printf(0, ">> Test 20: move took %dms, below the %dms a slow ramp needs (accel_post=%d)\n",
                          total_move_time, MIN_SLOW_MOVE_TIME_MS, accel_post_move);
    }
    TEST_ASSERT(start_valid == 1U && slow_enough == 1U, 20, STS_ERR_HARDWARE,
                "Slow accel move not shown: bad start position or move too fast");

    PREP_CHECK(STS_SetTargetAcceleration(servo, ACCEL_DEFAULT), TEST_ID_PREP_ACCEL, "Acceleration restore failed");
    return STS_OK;
}

static sts_result_t Test_Torque(sts_servo_t *servo) {
    SEGGER_RTT_WriteString(0, "--- Torque State Machine Validation ---\n");

    sts_result_t res = STS_SetTorqueEnable(servo, TORQUE_OFF);
    TEST_ASSERT(res == STS_OK, 21, res, "UART Tx Failed: Disable Torque");

    HAL_Delay(50);

    int16_t disabled_load = 0;
    res = STS_GetPresentLoad(servo, &disabled_load);
    TEST_ASSERT(res == STS_OK, 22, res, "UART Rx Failed: Load Read");

    TEST_ASSERT(disabled_load == 0, 23, STS_ERR_HARDWARE, "Protocol fault: Load not 0 when disabled");

    uint16_t pos_before_cmd = 0xFFFFU;
    sts_result_t before_res = STS_GetPresentPosition(servo, &pos_before_cmd);

    /* The goal alone, as a program sends it in a fast stream of goals. */
    res = STS_Write16(servo, STS_REG_GOAL_POSITION, START_POS_OFFSET);
    TEST_ASSERT(res == STS_OK, 24, res, "UART Tx Failed: Move Command");
    HAL_Delay(500);

    res = STS_GetPresentPosition(servo, &test_report.pos);
    uint8_t torque_after_cmd = 0xFFU;
    sts_result_t torque_res = STS_Read8(servo, STS_REG_TORQUE_ENABLE, &torque_after_cmd);
    SEGGER_RTT_printf(0, ">> Torque-off move: before=%d (read result %d)  after 500ms=%d  goal=%d\n",
                      (int)pos_before_cmd, (int)before_res, (int)test_report.pos, START_POS_OFFSET);
    SEGGER_RTT_printf(0, ">> Torque-off move: torque enable now reads %d (read result %d)\n",
                      (int)torque_after_cmd, (int)torque_res);
    TEST_ASSERT(res == STS_OK, 25, res, "UART Rx Failed: Position Read");
    /* Measured on this servo: a goal write turns torque back on and the servo moves. */
    uint16_t moved = (pos_before_cmd > test_report.pos) ? (uint16_t)(pos_before_cmd - test_report.pos)
                                                        : (uint16_t)(test_report.pos - pos_before_cmd);
    sts_result_t reads_res = (before_res != STS_OK) ? before_res : torque_res;
    TEST_ASSERT(reads_res == STS_OK && torque_after_cmd == TORQUE_ON && moved > MIN_TORQUE_OFF_MOVE, 26,
                (reads_res != STS_OK) ? reads_res : STS_ERR_HARDWARE,
                "Goal write with torque off did not turn torque on, or the servo moved too slowly");

    /* Not before test 26: a mode change clears limit and ramp, which would hide a dropped write from it. */
    PREP_CHECK(STS_SetTorqueEnableVerified(servo, TORQUE_OFF), 45, "Torque off before the mode change failed");
    HAL_Delay(50);

    /* With torque off no mode can start the motor. */
    sts_result_t away_res = CheckModeChange(servo, STS_MODE_SPEED);
    sts_result_t back_res = CheckModeChange(servo, STS_MODE_POSITION);
    if (back_res != STS_OK) {
        (void)STS_SetOperatingModeVerified(servo, STS_MODE_POSITION); /* the teardown and the next run need it */
    }
    HAL_Delay(DELAY_POLL_INTERVAL);
    res = (away_res != STS_OK) ? away_res : back_res;
    TEST_ASSERT(res == STS_OK, 45, res, "Mode change failed, or the lock was open, not checked or not closed");

    res = STS_SetTorqueEnable(servo, TORQUE_ON);
    TEST_ASSERT(res == STS_OK, 27, res, "UART Tx Failed: Re-enable Torque");

    return STS_OK;
}

static sts_result_t Test_MovingStatus(sts_servo_t *servo) {
    SEGGER_RTT_WriteString(0, "--- Moving Status Validation ---\n");

    PREP_CHECK(STS_Write16(servo, STS_REG_GOAL_TIME,  0U), TEST_ID_PREP_MOVING, "Goal time write failed");
    PREP_CHECK(STS_Write16(servo, STS_REG_GOAL_SPEED, 0U), TEST_ID_PREP_MOVING, "Goal speed write failed");
    PREP_CHECK(STS_SetTargetAcceleration(servo, ACCEL_DEFAULT), TEST_ID_PREP_MOVING, "Acceleration write failed");

    sts_result_t res = STS_SetTargetPosition(servo, MOVING_TEST_TARGET, STS_SPEED_NO_LIMIT, STS_ACCEL_NO_RAMP);
    TEST_ASSERT(res == STS_OK, 28, res, "UART Tx Failed: MovingStatus move command");

    HAL_Delay(100);

    uint8_t moving = 0;
    res = STS_GetMovingStatus(servo, &moving);
    TEST_ASSERT(res == STS_OK, 29, res, "UART Rx Failed: Moving status read (moving)");
    TEST_ASSERT(moving == 1, 30, STS_ERR_HARDWARE, "Moving flag not set during active move");

    /* Poll until mv==0 . */
    uint8_t  moving_stopped = 0U;
    uint32_t start_time     = HAL_GetTick();
    while ((HAL_GetTick() - start_time) < TEST_MOVE_TIMEOUT) {
        uint8_t mv = 1U;
        if (STS_GetMovingStatus(servo, &mv) == STS_OK && mv == 0U) {
            moving_stopped = 1U;
            break;
        }
        HAL_Delay(DELAY_POLL_INTERVAL);
    }

    TEST_ASSERT(moving_stopped, 31, STS_ERR_TIMEOUT, "Moving status: servo did not stop within timeout");

    /* Test 32: 200ms after mv==0, confirm the flag is still clear AND position is
     * within tolerance.  The settle delay absorbs any final micro-corrections that
     * briefly re-assert mv==1 immediately after the first mv==0 is seen. */
    HAL_Delay(200U);
    uint16_t final_pos = 0U;
    res = STS_GetMovingStatus(servo, &moving);
    sts_result_t final_res = STS_GetPresentPosition(servo, &final_pos);
    SEGGER_RTT_printf(0, ">> Final pos after settle: %u (target ~%u)\n", final_pos, MOVING_TEST_TARGET);
    sts_result_t settle_res = (res != STS_OK) ? res : final_res;
    TEST_ASSERT(settle_res == STS_OK && moving == 0U &&
                final_pos >= (MOVING_TEST_TARGET - POS_TOLERANCE) &&
                final_pos <= (MOVING_TEST_TARGET + POS_TOLERANCE),
                32, (settle_res != STS_OK) ? settle_res : STS_ERR_HARDWARE, "Moving flag not cleared or position out of tolerance after settling");

    return STS_OK;
}

uint8_t STS_RunIntegrationTests(sts_servo_t *servo) {
    sts_result_t phase_res = STS_OK;

    memset(&test_report, 0, sizeof(sts_test_report_t));
    SEGGER_RTT_WriteString(0, "\n\n=== STARTING INTEGRATION TESTS ===\n");

    if (Test_Ping(servo) != STS_OK) {
        SEGGER_RTT_WriteString(0, "CRITICAL: Ping failed. Aborting further tests.\n");
        goto test_end;
    }

    if (Test_Sensors(servo) != STS_OK) {
        SEGGER_RTT_WriteString(0, "CRITICAL: Sensor Tests Failed. Aborting further tests.\n");
        goto test_end;
    }

    phase_res = STS_Setup(servo);
#ifdef HW_FORCE_SETUP_FAILURE
    // cppcheck-suppress redundantAssignment ; the forced-failure build overrides the result on purpose
    phase_res = STS_ERR_TIMEOUT; /* bench check of the run accounting: report the setup as failed */
#endif
    // cppcheck-suppress knownConditionTrueFalse ; true only in the forced-failure build
    if (phase_res != STS_OK) {
        HwReport_Fail(&test_report, HW_TEST_ID_SETUP, phase_res);
        SEGGER_RTT_WriteString(0, "CRITICAL: Setup homing failed. Aborting further tests.\n");
        goto test_end;
    }

    if (Test_Pos(servo) != STS_OK) {
        SEGGER_RTT_WriteString(0, "CRITICAL: Position tests failed.\n");
        goto test_end;
    }

    if (Test_Speed(servo) != STS_OK) {
        SEGGER_RTT_WriteString(0, "CRITICAL: Speed tests failed.\n");
        goto test_end;
    }

    if (Test_Accel(servo) != STS_OK) {
        SEGGER_RTT_WriteString(0, "CRITICAL: Acceleration tests failed.\n");
        goto test_end;
    }

    if (Test_Torque(servo) != STS_OK) {
        SEGGER_RTT_WriteString(0, "CRITICAL: Torque tests failed.\n");
        goto test_end;
    }

    if (Test_MovingStatus(servo) != STS_OK) {
        SEGGER_RTT_WriteString(0, "CRITICAL: Moving status tests failed.\n");
        goto test_end;
    }

test_end:
    phase_res = STS_Teardown(servo);
#ifdef HW_FORCE_TEARDOWN_FAILURE
    // cppcheck-suppress redundantAssignment ; the forced-failure build overrides the result on purpose
    phase_res = STS_ERR_TIMEOUT; /* bench check of the run accounting: report the teardown as failed */
#endif
    // cppcheck-suppress knownConditionTrueFalse ; true only in the forced-failure build
    if (phase_res != STS_OK) {
        HwReport_TeardownFail(&test_report, phase_res);
        SEGGER_RTT_WriteString(0, "\n>> NOTE: Hardware left in an UNSAFE state.\n");
    }

    SEGGER_RTT_printf(0, "\n=== TEST SUITE COMPLETE ===\n");
    SEGGER_RTT_printf(0, "Passed: %d / %d\n", test_report.tests_passed, test_report.total_test_run);

    hw_run_outcome_t outcome = HwReport_ClassifyRun(&test_report);
    if (test_report.tests_failed > 0U) {
        SEGGER_RTT_printf(0, ">> STATUS: FAILED (Last Error ID: %d)\n\n", test_report.last_failed_test_id);
    } else if (outcome == HW_RUN_FAILED) {
        SEGGER_RTT_printf(0, ">> STATUS: FAILED (incomplete: %d of %d tests ran)\n\n",
                          test_report.total_test_run, (int)HW_TESTS_PER_RUN);
    } else {
        SEGGER_RTT_printf(0, ">> STATUS: ALL TESTS PASSED!\n\n");
    }

    return (outcome == HW_RUN_FAILED) ? 1U : 0U;
}

/* Prints the servo's stored control settings as raw bytes, one register per line. */
static void PrintServoControlSettings(sts_servo_t *servo) {
    static const uint8_t addrs[] = {
        0x10U, 0x11U,                       /* maximum torque, low and high byte */
        0x15U, 0x16U, 0x17U,                /* position loop P, D and I gain */
        0x18U, 0x19U,                       /* minimum start-up force */
        0x1AU, 0x1BU,                       /* dead zone, each direction */
        0x1CU, 0x1DU, 0x1EU,                /* protection current, angular resolution */
        0x21U, 0x22U, 0x23U, 0x24U,         /* mode, protective torque, protection time, overload torque */
        0x25U, 0x26U, 0x27U                 /* speed loop P, over-current time, speed loop I */
    };
    SEGGER_RTT_WriteString(0, "--- Servo control settings (raw register bytes) ---\n");
    for (uint8_t i = 0U; i < (uint8_t)sizeof(addrs); i++) {
        uint8_t value = 0U;
        sts_result_t res = STS_Read8(servo, addrs[i], &value);
        SEGGER_RTT_printf(0, ">> Reg 0x%02X = %d (read result %d)\n",
                          (unsigned int)addrs[i], (int)value, (int)res);
        HAL_Delay(5U); /* lets the debug probe drain the 1 KB log buffer */
    }
}

void STS_RunStressTest(sts_servo_t *servo, uint32_t iterations) {
    hw_stress_totals_t totals = {0};

    PrintServoControlSettings(servo);

    /* Bus counters never reset; capture baseline so the summary shows deltas
     * for this stress run only, even if the bus was used before. */
    uint32_t base_tx   = servo->bus->total_transactions;
    uint32_t base_ret  = servo->bus->total_retries;
    uint32_t base_save = servo->bus->retry_saves;
    uint32_t base_hard = servo->bus->hard_failures;

    for (uint32_t i = 0U; i < iterations; i++) {
        SEGGER_RTT_printf(0, "\n>>> STRESS RUN %lu / %lu <<<\n", i + 1UL, iterations);

        STS_RunIntegrationTests(servo);
        HwReport_Accumulate(&totals, &test_report);

        HAL_Delay(500U);
    }

    uint32_t total_tx   = servo->bus->total_transactions - base_tx;
    uint32_t total_ret  = servo->bus->total_retries      - base_ret;
    uint32_t total_save = servo->bus->retry_saves        - base_save;
    uint32_t total_hard = servo->bus->hard_failures      - base_hard;

    uint32_t total_pass = totals.run_pass_clean + totals.run_pass_skip;

    SEGGER_RTT_printf(0, "\n======= STRESS TEST SUMMARY (%lu runs) =======\n", iterations);
    SEGGER_RTT_printf(0, "Pass (clean):      %lu\n", totals.run_pass_clean);
    SEGGER_RTT_printf(0, "Pass (skipped):    %lu  (%lu skipped tests total)\n",
                      totals.run_pass_skip, totals.total_skips);
    SEGGER_RTT_printf(0, "Fail:              %lu\n", totals.run_fail);
    SEGGER_RTT_printf(0, "Incomplete:        %lu  (failed runs with no counted failure)\n", totals.run_incomplete);
    SEGGER_RTT_printf(0, "Quiescence waits:  %lu  (gate was load-bearing this many times)\n",
                      totals.total_quiescence_waits);
    SEGGER_RTT_printf(0, "Pass rate:     %lu%%  (%lu / %lu)\n",
                      HwReport_PassRatePercent(total_pass, iterations), total_pass, iterations);
    SEGGER_RTT_printf(0, "Tests passed:  %lu / %lu\n", totals.tests_passed, iterations * HW_TESTS_PER_RUN);

    SEGGER_RTT_printf(0, "--- UART bus counters ---\n");
    SEGGER_RTT_printf(0, "Transactions:  %lu\n", total_tx);
    if (total_ret > 0U) {
        SEGGER_RTT_printf(0, "Retries:       %lu  (1 per %lu tx)\n",
                          total_ret, total_tx / total_ret);
        SEGGER_RTT_printf(0, "Retry saves:   %lu  (%lu%%)\n",
                          total_save, (total_save * 100UL) / total_ret);
    } else {
        SEGGER_RTT_printf(0, "Retries:       0\n");
        SEGGER_RTT_printf(0, "Retry saves:   0\n");
    }
    SEGGER_RTT_printf(0, "Hard failures: %lu\n", total_hard);

    SEGGER_RTT_printf(0, "--- Test failures ---\n");
    uint8_t any = 0U;
    for (uint8_t t = 1U; t <= HW_REPORT_MAX_TEST_ID; t++) {
        if (totals.fail_counts[t] > 0U) {
            SEGGER_RTT_printf(0, "  Test %2d: %u\n", (int)t, (unsigned int)totals.fail_counts[t]);
            any = 1U;
        }
    }
    if (any == 0U) {
        SEGGER_RTT_printf(0, "  (none)\n");
    } else {
        SEGGER_RTT_printf(0, "  IDs 33 to 35: quiescence gates. 36: setup. 37: teardown.\n");
        SEGGER_RTT_printf(0, "  IDs 41 to 44: a call the position, speed, acceleration or moving test depends on.\n");
    }
    SEGGER_RTT_printf(0, "==============================================\n");
}
