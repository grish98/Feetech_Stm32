/**
 * @file    Hw_report.h
 * @brief   Run accounting for the on-target suite: test counters, run outcome and stress totals.
 * @note    Uses no HAL, RTT or port header, so the host tests can exercise it.
 */
#pragma once

#include <stdint.h>
#include "sts_protocol.h"

#define HW_TESTS_PER_RUN       35U  /**< Numbered tests a complete run executes */
#define HW_TEST_ID_SETUP       36U  /**< Failed-run ID of a failed setup */
#define HW_TEST_ID_TEARDOWN    37U  /**< Failed-run ID of a failed teardown */
#define HW_REPORT_MAX_TEST_ID  44U  /**< Highest test ID a failed run is attributed to */

typedef struct {
    uint8_t total_test_run;
    uint8_t tests_passed;
    uint8_t tests_failed;
    uint8_t tests_skipped;        /**< EMI/settle events; not passes, not failures */
    uint8_t quiescence_waits;     /**< Times WaitServoQuiescent blocked (gate was load-bearing) */

    uint8_t last_failed_test_id;
    sts_result_t last_error_code;

    uint16_t pos;
    int16_t  holding_load;
    uint8_t  temp;
    uint8_t  volt;
} sts_test_report_t;

/** Outcome of one run of the suite. */
typedef enum {
    HW_RUN_PASS_CLEAN = 0, /**< No failure and no skip */
    HW_RUN_PASS_SKIPPED,   /**< No failure, at least one skip */
    HW_RUN_FAILED          /**< At least one failure, or not exactly HW_TESTS_PER_RUN tests executed */
} hw_run_outcome_t;

/** Totals over the runs of one stress test. */
typedef struct {
    uint32_t run_pass_clean;
    uint32_t run_pass_skip;
    uint32_t run_fail;
    uint32_t run_incomplete;         /**< Failed runs with no counted failure: the test count was wrong */
    uint32_t total_skips;
    uint32_t total_quiescence_waits;
    uint32_t tests_passed;           /**< Passed tests over all runs */
    uint16_t fail_counts[HW_REPORT_MAX_TEST_ID + 1U]; /**< Failed runs by test ID; index 0 is unused */
} hw_stress_totals_t;

/** Counts one executed test that passed. */
void HwReport_Pass(sts_test_report_t *report);

/** Counts one executed test that failed and records its ID and error code. */
void HwReport_Fail(sts_test_report_t *report, uint8_t test_id, sts_result_t error_code);

/** Counts one executed test that was skipped. */
void HwReport_Skip(sts_test_report_t *report);

/** Counts a failed teardown. The run keeps the ID and code of an earlier failure if it has one. */
void HwReport_TeardownFail(sts_test_report_t *report, sts_result_t error_code);

/** Classifies a finished run from its report. */
hw_run_outcome_t HwReport_ClassifyRun(const sts_test_report_t *report);

/** Adds one finished run to the stress totals. */
void HwReport_Accumulate(hw_stress_totals_t *totals, const sts_test_report_t *report);

/** Whole-number percentage of the runs that passed, rounded down; 0 when there are no runs. */
uint32_t HwReport_PassRatePercent(uint32_t passed_runs, uint32_t runs);
