#pragma once

#include <stdint.h>
#include "sts_protocol.h"
#include "sts_servo.h"
#include "SEGGER_RTT.h"
#include "Hw_report.h"

#define TELEM_MAX_SAMPLES  512U
#define ACCEL_DEFAULT      0U
/* Steps from a goal that count as reached, for test moves and homing.
 * See "Position tolerance" in docs/hardware-validation.md. */
#define POS_TOLERANCE      25U

typedef struct {
    int16_t  load;
    uint16_t pos;
} telem_sample_t;

typedef struct {
    int16_t  mean;
    int16_t  peak;
    uint16_t stddev;
    uint16_t n;
} load_stats_t;

extern sts_test_report_t test_report;

extern telem_sample_t telem_buf[TELEM_MAX_SAMPLES];
extern uint16_t       telem_count;

void         Telem_Reset(void);
void         Telem_Record(int16_t load, uint16_t pos);
load_stats_t Telem_ComputeStats(void);

/* Fails the run under test_id when the condition is false. Counts nothing when it holds. */
#define TEST_REQUIRE(condition, test_id, error_code, error_msg) \
    do { \
        if (!(condition)) { \
            HwReport_Fail(&test_report, (test_id), (error_code)); \
            SEGGER_RTT_printf(0, "FAIL Test %d: %s (Error: %d)\n", (int)(test_id), error_msg, (int)(error_code)); \
            return error_code; \
        } \
    } while(0)

/* Runs one driver call a test depends on and fails the run under test_id if it does not return STS_OK. */
#define PREP_CHECK(call, test_id, what) \
    do { \
        sts_result_t prep_res_ = (call); \
        TEST_REQUIRE(prep_res_ == STS_OK, (test_id), prep_res_, what); \
    } while(0)

#define ASSERT_QUIESCENT(servo, label, test_id) \
    do { \
        sts_result_t gate_res_ = WaitServoQuiescent((servo), (label)); \
        TEST_REQUIRE(gate_res_ == STS_OK, (test_id), gate_res_, "servo not at rest before the move, or its state unreadable"); \
    } while(0)

#define TEST_ASSERT(condition, test_id, error_code, error_msg) \
    do { \
        if (condition) { \
            HwReport_Pass(&test_report); \
            SEGGER_RTT_printf(0, "Pass Test %d\n", test_id); \
        } else { \
            HwReport_Fail(&test_report, (test_id), (error_code)); \
            SEGGER_RTT_printf(0, "FAIL Test %d: %s (Error: %d)\n", test_id, error_msg, error_code); \
            return error_code; \
        } \
    } while(0)

sts_result_t STS_Setup(sts_servo_t *servo);
sts_result_t STS_Teardown(sts_servo_t *servo);

/** Writes 0 to a 16-bit register and reads it back, up to 3 tries. STS_OK only once it reads 0. */
sts_result_t Hw_ClearRegister16(sts_servo_t *servo, uint8_t reg_addr);
