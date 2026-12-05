/**
 ******************************************************************************
 * @file           : test_runner_hw_report.c
 * @brief          : Hardware Suite Run Accounting Unit Test Runner
 * @author         : Grisham Balloo
 * @date           : 2026-11-15
 ******************************************************************************
 * @details
 * This file serves as the main entry point for the run accounting unit tests.
 * It utilises the Unity Test Framework to orchestrate the execution of test
 * cases defined in 'test_hw_report.c'.
 *
 * @attention
 * Copyright (c) 2026 Grisham Balloo. All rights reserved.
 ******************************************************************************
 */
#include "unity.h"
#include "test_hw_report.h"
#include <stdio.h>

int main(void) {
    UNITY_BEGIN();

    printf("========== Hardware Suite Run Accounting Unit Tests ==========\n");

    printf("\n--- Test Counters ---\n");
    RUN_TEST(test_HwReport_Pass_Counts_One_Run_And_One_Pass);
    RUN_TEST(test_HwReport_Fail_Counts_And_Records_Id_And_Code);
    RUN_TEST(test_HwReport_Skip_Counts_One_Run_And_One_Skip);
    RUN_TEST(test_HwReport_TeardownFail_First_Failure_Records_Teardown_Id);
    RUN_TEST(test_HwReport_TeardownFail_After_Earlier_Failure_Keeps_Its_Id);

    printf("\n--- Run Outcome ---\n");
    RUN_TEST(test_HwReport_ClassifyRun_All_Passed_Is_Clean);
    RUN_TEST(test_HwReport_ClassifyRun_Skip_Without_Failure_Is_Pass_Skipped);
    RUN_TEST(test_HwReport_ClassifyRun_Any_Failure_Is_Failed);
    RUN_TEST(test_HwReport_ClassifyRun_Short_Run_Without_Failure_Is_Failed);
    RUN_TEST(test_HwReport_ClassifyRun_Extra_Test_Without_Failure_Is_Failed);

    printf("\n--- Stress Totals ---\n");
    RUN_TEST(test_HwReport_Accumulate_Clean_Run);
    RUN_TEST(test_HwReport_Accumulate_Skipped_Run);
    RUN_TEST(test_HwReport_Accumulate_Failed_Run_Counts_Its_Test_Id);
    RUN_TEST(test_HwReport_Accumulate_Failure_Without_Id_Is_Not_Attributed);
    RUN_TEST(test_HwReport_Accumulate_Id_Above_Range_Is_Not_Attributed);
    RUN_TEST(test_HwReport_Accumulate_Failed_Run_Still_Adds_Skips_And_Waits);
    RUN_TEST(test_HwReport_Accumulate_Incomplete_Run_Is_Failed_And_Counted_Incomplete);
    RUN_TEST(test_HwReport_Accumulate_Setup_Failure_Has_Its_Own_Histogram_Entry);
    RUN_TEST(test_HwReport_Accumulate_Teardown_Failure_Has_Its_Own_Histogram_Entry);
    RUN_TEST(test_HwReport_Histogram_Has_An_Entry_For_The_Highest_Id);
    RUN_TEST(test_HwReport_Accumulate_Sums_Across_Runs);

    printf("\n--- Pass Rate ---\n");
    RUN_TEST(test_HwReport_PassRatePercent_Rounds_Down);
    RUN_TEST(test_HwReport_PassRatePercent_Zero_Runs_Is_Zero);

    return UNITY_END();
}
