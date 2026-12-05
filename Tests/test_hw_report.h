/**
 ******************************************************************************
 * @file           : test_hw_report.h
 * @brief          : Prototypes for the Hardware Suite Run Accounting Tests
 * @author         : Grisham Balloo
 * @date           : 2026-11-15
 ******************************************************************************
 * @note All functions conform to the Unity Test Framework signature: void func(void).
 * @attention
 * Copyright (c) 2026 Grisham Balloo. All rights reserved.
 ******************************************************************************
 */

#pragma once

/* =========================================================================
   TEST COUNTERS
   ========================================================================= */
extern void test_HwReport_Pass_Counts_One_Run_And_One_Pass(void);
extern void test_HwReport_Fail_Counts_And_Records_Id_And_Code(void);
extern void test_HwReport_Skip_Counts_One_Run_And_One_Skip(void);
extern void test_HwReport_TeardownFail_First_Failure_Records_Teardown_Id(void);
extern void test_HwReport_TeardownFail_After_Earlier_Failure_Keeps_Its_Id(void);

/* =========================================================================
   RUN OUTCOME
   ========================================================================= */
extern void test_HwReport_ClassifyRun_All_Passed_Is_Clean(void);
extern void test_HwReport_ClassifyRun_Skip_Without_Failure_Is_Pass_Skipped(void);
extern void test_HwReport_ClassifyRun_Any_Failure_Is_Failed(void);
extern void test_HwReport_ClassifyRun_Short_Run_Without_Failure_Is_Failed(void);
extern void test_HwReport_ClassifyRun_Extra_Test_Without_Failure_Is_Failed(void);

/* =========================================================================
   STRESS TOTALS
   ========================================================================= */
extern void test_HwReport_Accumulate_Clean_Run(void);
extern void test_HwReport_Accumulate_Skipped_Run(void);
extern void test_HwReport_Accumulate_Failed_Run_Counts_Its_Test_Id(void);
extern void test_HwReport_Accumulate_Failure_Without_Id_Is_Not_Attributed(void);
extern void test_HwReport_Accumulate_Id_Above_Range_Is_Not_Attributed(void);
extern void test_HwReport_Accumulate_Failed_Run_Still_Adds_Skips_And_Waits(void);
extern void test_HwReport_Accumulate_Incomplete_Run_Is_Failed_And_Counted_Incomplete(void);
extern void test_HwReport_Accumulate_Setup_Failure_Has_Its_Own_Histogram_Entry(void);
extern void test_HwReport_Accumulate_Teardown_Failure_Has_Its_Own_Histogram_Entry(void);
extern void test_HwReport_Histogram_Has_An_Entry_For_The_Highest_Id(void);
extern void test_HwReport_Accumulate_Sums_Across_Runs(void);

/* =========================================================================
   PASS RATE
   ========================================================================= */
extern void test_HwReport_PassRatePercent_Rounds_Down(void);
extern void test_HwReport_PassRatePercent_Zero_Runs_Is_Zero(void);
