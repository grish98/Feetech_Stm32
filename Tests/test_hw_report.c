/**
 ******************************************************************************
 * @file           : test_hw_report.c
 * @brief          : Unit Tests for the Hardware Suite's Run Accounting
 * @author         : Grisham Balloo
 * @date           : 2026-11-15
 ******************************************************************************
 * @details
 * The on-target suite counts its tests, classifies each run and totals a
 * stress campaign through Hw_report.c. These tests drive those functions
 * with hand-built reports. The counter and totals checks compare the whole
 * struct, so a write to a field the function should leave alone fails the test.
 *
 * @see Hardware_Tests/Hw_report.h for the functions under test.
 *
 * @attention
 * Copyright (c) 2026 Grisham Balloo. All rights reserved.
 ******************************************************************************
 */
#include "unity.h"
#include "Hw_report.h"
#include "test_hw_report.h"
#include <stdint.h>
#include <string.h>

#define TESTS_PER_RUN     35U     /* the suite's numbered tests */
#define SHORT_RUN_TESTS   6U      /* ping and sensor tests only: a run that stopped before setup */
#define GUARD_WORDS       4U
#define GUARD_PATTERN     0xA5A5U
#define NO_FAIL_ID        0U
#define SETUP_FAIL_ID     36U
#define TEARDOWN_FAIL_ID  37U
#define HIGHEST_FAIL_ID   44U     /* the highest ID with a histogram entry */
#define UNKNOWN_FAIL_ID   45U     /* one past it */

static sts_test_report_t  report;
static hw_stress_totals_t expected_totals;

/* The guard sits directly after the totals, so a write past fail_counts lands in it. */
static struct {
    hw_stress_totals_t totals;
    uint16_t           guard[GUARD_WORDS];
} stress;

void setUp(void) {
    memset(&report, 0, sizeof(report));
    memset(&expected_totals, 0, sizeof(expected_totals));
    memset(&stress, 0, sizeof(stress));
    for (uint32_t i = 0U; i < GUARD_WORDS; i++) {
        stress.guard[i] = GUARD_PATTERN;
    }
}

void tearDown(void) {
}

/* Sets every field of a report, so a write to a field the function should not touch shows. */
static void seed_report(sts_test_report_t *r) {
    memset(r, 0, sizeof(*r));
    r->total_test_run      = 10U;
    r->tests_passed        = 7U;
    r->tests_failed        = 2U;
    r->tests_skipped       = 1U;
    r->quiescence_waits    = 3U;
    r->last_failed_test_id = 9U;
    r->last_error_code     = STS_ERR_CHECKSUM;
    r->pos                 = 2048U;
    r->holding_load        = -25;
    r->temp                = 31U;
    r->volt                = 121U;
}

/* Makes `report` the report of a finished run. */
static void set_run(uint8_t run, uint8_t passed, uint8_t failed, uint8_t skipped, uint8_t waits, uint8_t fail_id) {
    memset(&report, 0, sizeof(report));
    report.total_test_run      = run;
    report.tests_passed        = passed;
    report.tests_failed        = failed;
    report.tests_skipped       = skipped;
    report.quiescence_waits    = waits;
    report.last_failed_test_id = fail_id;
}

static void assert_totals_as_expected(void) {
    TEST_ASSERT_EQUAL_MEMORY(&expected_totals, &stress.totals, sizeof(expected_totals));
    for (uint32_t i = 0U; i < GUARD_WORDS; i++) {
        TEST_ASSERT_EQUAL_HEX16(GUARD_PATTERN, stress.guard[i]);
    }
}

/* ==========================================================================
 * TEST COUNTERS
 * ========================================================================== */

void test_HwReport_Pass_Counts_One_Run_And_One_Pass(void) {
    sts_test_report_t expected;
    sts_test_report_t actual;
    seed_report(&expected);
    memcpy(&actual, &expected, sizeof(actual));

    HwReport_Pass(&actual);

    expected.total_test_run = 11U;
    expected.tests_passed   = 8U;
    TEST_ASSERT_EQUAL_MEMORY(&expected, &actual, sizeof(expected));
}

void test_HwReport_Fail_Counts_And_Records_Id_And_Code(void) {
    sts_test_report_t expected;
    sts_test_report_t actual;
    seed_report(&expected);
    memcpy(&actual, &expected, sizeof(actual));

    HwReport_Fail(&actual, 17U, STS_ERR_TIMEOUT);

    expected.total_test_run      = 11U;
    expected.tests_failed        = 3U;
    expected.last_failed_test_id = 17U;
    expected.last_error_code     = STS_ERR_TIMEOUT;
    TEST_ASSERT_EQUAL_MEMORY(&expected, &actual, sizeof(expected));
}

void test_HwReport_Skip_Counts_One_Run_And_One_Skip(void) {
    sts_test_report_t expected;
    sts_test_report_t actual;
    seed_report(&expected);
    memcpy(&actual, &expected, sizeof(actual));

    HwReport_Skip(&actual);

    expected.total_test_run = 11U;
    expected.tests_skipped  = 2U;
    TEST_ASSERT_EQUAL_MEMORY(&expected, &actual, sizeof(expected));
}

/* A teardown that fails after every test passed is the run's failure: it gets the teardown ID. */
void test_HwReport_TeardownFail_First_Failure_Records_Teardown_Id(void) {
    sts_test_report_t expected;
    sts_test_report_t actual;
    seed_report(&expected);
    expected.tests_failed        = 0U;
    expected.last_failed_test_id = NO_FAIL_ID;
    expected.last_error_code     = STS_OK;
    memcpy(&actual, &expected, sizeof(actual));

    HwReport_TeardownFail(&actual, STS_ERR_TIMEOUT);

    expected.total_test_run      = 11U;
    expected.tests_failed        = 1U;
    expected.last_failed_test_id = TEARDOWN_FAIL_ID;
    expected.last_error_code     = STS_ERR_TIMEOUT;
    TEST_ASSERT_EQUAL_MEMORY(&expected, &actual, sizeof(expected));
}

/* After an earlier failure the run stays attributed to that test. */
void test_HwReport_TeardownFail_After_Earlier_Failure_Keeps_Its_Id(void) {
    sts_test_report_t expected;
    sts_test_report_t actual;
    seed_report(&expected);
    expected.tests_failed = 1U;
    memcpy(&actual, &expected, sizeof(actual));

    HwReport_TeardownFail(&actual, STS_ERR_TIMEOUT);

    expected.tests_failed = 2U;
    TEST_ASSERT_EQUAL_MEMORY(&expected, &actual, sizeof(expected));
}

/* ==========================================================================
 * RUN OUTCOME
 * ========================================================================== */

void test_HwReport_ClassifyRun_All_Passed_Is_Clean(void) {
    set_run(TESTS_PER_RUN, TESTS_PER_RUN, 0U, 0U, 0U, NO_FAIL_ID);

    TEST_ASSERT_EQUAL_INT(HW_RUN_PASS_CLEAN, HwReport_ClassifyRun(&report));
}

void test_HwReport_ClassifyRun_Skip_Without_Failure_Is_Pass_Skipped(void) {
    set_run(TESTS_PER_RUN, TESTS_PER_RUN - 1U, 0U, 1U, 0U, NO_FAIL_ID);

    TEST_ASSERT_EQUAL_INT(HW_RUN_PASS_SKIPPED, HwReport_ClassifyRun(&report));
}

void test_HwReport_ClassifyRun_Any_Failure_Is_Failed(void) {
    set_run(9U, 8U, 1U, 0U, 0U, 9U);
    TEST_ASSERT_EQUAL_INT(HW_RUN_FAILED, HwReport_ClassifyRun(&report));

    set_run(21U, 19U, 1U, 1U, 0U, 21U);
    TEST_ASSERT_EQUAL_INT(HW_RUN_FAILED, HwReport_ClassifyRun(&report));

    set_run(TESTS_PER_RUN, TESTS_PER_RUN - 1U, 1U, 0U, 0U, TESTS_PER_RUN);
    TEST_ASSERT_EQUAL_INT(HW_RUN_FAILED, HwReport_ClassifyRun(&report));
}

/* A run that stopped after six tests has not passed, even with no failure counted. */
void test_HwReport_ClassifyRun_Short_Run_Without_Failure_Is_Failed(void) {
    set_run(SHORT_RUN_TESTS, SHORT_RUN_TESTS, 0U, 0U, 0U, NO_FAIL_ID);

    TEST_ASSERT_EQUAL_INT(HW_RUN_FAILED, HwReport_ClassifyRun(&report));
}

/* More tests than the suite has means the expected count is stale: not a pass either. */
void test_HwReport_ClassifyRun_Extra_Test_Without_Failure_Is_Failed(void) {
    set_run(TESTS_PER_RUN + 1U, TESTS_PER_RUN + 1U, 0U, 0U, 0U, NO_FAIL_ID);

    TEST_ASSERT_EQUAL_INT(HW_RUN_FAILED, HwReport_ClassifyRun(&report));
}

/* ==========================================================================
 * STRESS TOTALS
 * ========================================================================== */

void test_HwReport_Accumulate_Clean_Run(void) {
    set_run(TESTS_PER_RUN, TESTS_PER_RUN, 0U, 0U, 0U, NO_FAIL_ID);

    HwReport_Accumulate(&stress.totals, &report);

    expected_totals.run_pass_clean = 1U;
    expected_totals.tests_passed   = TESTS_PER_RUN;
    assert_totals_as_expected();
}

void test_HwReport_Accumulate_Skipped_Run(void) {
    set_run(TESTS_PER_RUN, TESTS_PER_RUN - 2U, 0U, 2U, 3U, NO_FAIL_ID);

    HwReport_Accumulate(&stress.totals, &report);

    expected_totals.run_pass_skip          = 1U;
    expected_totals.total_skips            = 2U;
    expected_totals.total_quiescence_waits = 3U;
    expected_totals.tests_passed           = TESTS_PER_RUN - 2U;
    assert_totals_as_expected();
}

void test_HwReport_Accumulate_Failed_Run_Counts_Its_Test_Id(void) {
    set_run(1U, 0U, 1U, 0U, 0U, 1U);
    HwReport_Accumulate(&stress.totals, &report);

    expected_totals.run_fail       = 1U;
    expected_totals.fail_counts[1] = 1U;
    assert_totals_as_expected();

    set_run(27U, 26U, 1U, 0U, 0U, HIGHEST_FAIL_ID);
    HwReport_Accumulate(&stress.totals, &report);

    expected_totals.run_fail                     = 2U;
    expected_totals.fail_counts[HIGHEST_FAIL_ID] = 1U;
    expected_totals.tests_passed                 = 26U;
    assert_totals_as_expected();
}

void test_HwReport_Accumulate_Failure_Without_Id_Is_Not_Attributed(void) {
    set_run(TESTS_PER_RUN, TESTS_PER_RUN, 1U, 0U, 0U, NO_FAIL_ID);

    HwReport_Accumulate(&stress.totals, &report);

    expected_totals.run_fail     = 1U;
    expected_totals.tests_passed = TESTS_PER_RUN;
    assert_totals_as_expected();
}

void test_HwReport_Accumulate_Id_Above_Range_Is_Not_Attributed(void) {
    set_run(9U, 8U, 1U, 0U, 0U, UNKNOWN_FAIL_ID);

    HwReport_Accumulate(&stress.totals, &report);

    expected_totals.run_fail     = 1U;
    expected_totals.tests_passed = 8U;
    assert_totals_as_expected();
}

void test_HwReport_Accumulate_Failed_Run_Still_Adds_Skips_And_Waits(void) {
    set_run(25U, 23U, 1U, 1U, 2U, 25U);

    HwReport_Accumulate(&stress.totals, &report);

    expected_totals.run_fail               = 1U;
    expected_totals.fail_counts[25]        = 1U;
    expected_totals.total_skips            = 1U;
    expected_totals.total_quiescence_waits = 2U;
    expected_totals.tests_passed           = 23U;
    assert_totals_as_expected();
}

/* A run with the wrong number of tests and no counted failure is a failed run with nothing to attribute. */
void test_HwReport_Accumulate_Incomplete_Run_Is_Failed_And_Counted_Incomplete(void) {
    set_run(SHORT_RUN_TESTS, SHORT_RUN_TESTS, 0U, 0U, 0U, NO_FAIL_ID);

    HwReport_Accumulate(&stress.totals, &report);

    expected_totals.run_fail       = 1U;
    expected_totals.run_incomplete = 1U;
    expected_totals.tests_passed   = SHORT_RUN_TESTS;
    assert_totals_as_expected();
}

void test_HwReport_Accumulate_Setup_Failure_Has_Its_Own_Histogram_Entry(void) {
    set_run(SHORT_RUN_TESTS, SHORT_RUN_TESTS, 0U, 0U, 0U, NO_FAIL_ID);
    HwReport_Fail(&report, HW_TEST_ID_SETUP, STS_ERR_TIMEOUT);

    HwReport_Accumulate(&stress.totals, &report);

    expected_totals.run_fail                   = 1U;
    expected_totals.tests_passed               = SHORT_RUN_TESTS;
    expected_totals.fail_counts[SETUP_FAIL_ID] = 1U;
    assert_totals_as_expected();
}

void test_HwReport_Accumulate_Teardown_Failure_Has_Its_Own_Histogram_Entry(void) {
    set_run(TESTS_PER_RUN, TESTS_PER_RUN, 0U, 0U, 0U, NO_FAIL_ID);
    HwReport_TeardownFail(&report, STS_ERR_TIMEOUT);

    HwReport_Accumulate(&stress.totals, &report);

    expected_totals.run_fail                      = 1U;
    expected_totals.tests_passed                  = TESTS_PER_RUN;
    expected_totals.fail_counts[TEARDOWN_FAIL_ID] = 1U;
    assert_totals_as_expected();
}

/* The histogram has an entry for every ID up to the highest one the suite can report. */
void test_HwReport_Histogram_Has_An_Entry_For_The_Highest_Id(void) {
    TEST_ASSERT_EQUAL_UINT32(HIGHEST_FAIL_ID + 1U,
                             sizeof(stress.totals.fail_counts) / sizeof(stress.totals.fail_counts[0]));
}

void test_HwReport_Accumulate_Sums_Across_Runs(void) {
    set_run(TESTS_PER_RUN, TESTS_PER_RUN, 0U, 0U, 1U, NO_FAIL_ID);
    HwReport_Accumulate(&stress.totals, &report);
    set_run(TESTS_PER_RUN, TESTS_PER_RUN - 1U, 0U, 1U, 0U, NO_FAIL_ID);
    HwReport_Accumulate(&stress.totals, &report);
    set_run(14U, 13U, 1U, 0U, 2U, 14U);
    HwReport_Accumulate(&stress.totals, &report);
    set_run(TESTS_PER_RUN, TESTS_PER_RUN, 0U, 0U, 0U, NO_FAIL_ID);
    HwReport_Accumulate(&stress.totals, &report);

    expected_totals.run_pass_clean         = 2U;
    expected_totals.run_pass_skip          = 1U;
    expected_totals.run_fail               = 1U;
    expected_totals.total_skips            = 1U;
    expected_totals.total_quiescence_waits = 3U;
    expected_totals.fail_counts[14]        = 1U;
    expected_totals.tests_passed           = (3U * TESTS_PER_RUN) - 1U + 13U;
    assert_totals_as_expected();
}

/* ==========================================================================
 * PASS RATE
 * ========================================================================== */

void test_HwReport_PassRatePercent_Rounds_Down(void) {
    TEST_ASSERT_EQUAL_UINT32(100U, HwReport_PassRatePercent(200U, 200U));
    TEST_ASSERT_EQUAL_UINT32(100U, HwReport_PassRatePercent(1U, 1U));
    TEST_ASSERT_EQUAL_UINT32(99U, HwReport_PassRatePercent(199U, 200U));
    TEST_ASSERT_EQUAL_UINT32(33U, HwReport_PassRatePercent(1U, 3U));
    TEST_ASSERT_EQUAL_UINT32(0U, HwReport_PassRatePercent(0U, 5U));
}

void test_HwReport_PassRatePercent_Zero_Runs_Is_Zero(void) {
    TEST_ASSERT_EQUAL_UINT32(0U, HwReport_PassRatePercent(0U, 0U));
}
