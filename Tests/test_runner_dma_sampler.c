/**
 ******************************************************************************
 * @file           : test_runner_dma_sampler.c
 * @brief          : Circular DMA Sampler Unit Test Runner
 * @author         : Grisham Balloo
 * @date           : 2026-12-06
 ******************************************************************************
 * @details
 * This file serves as the main entry point for the circular DMA sampler unit
 * tests. It utilises the Unity Test Framework to orchestrate the execution of
 * test cases defined in 'test_sts_dma_sampler.c'.
 *
 * @attention
 * Copyright (c) 2026 Grisham Balloo. All rights reserved.
 ******************************************************************************
 */
#include "unity.h"
#include "test_sts_dma_sampler.h"
#include <stdio.h>

int main(void) {
    UNITY_BEGIN();

    printf("========== Circular DMA Sampler Unit Tests ==========\n");

    printf("\n--- Init and Argument Checks ---\n");
    RUN_TEST(test_SamplerInit_BindsAndStartsWithNoLaps);
    RUN_TEST(test_SamplerInit_RejectsNullArguments);
    RUN_TEST(test_SamplerInit_RejectsMissingAccessor);
    RUN_TEST(test_SamplerInit_RejectsCapacityNotPowerOfTwo);
    RUN_TEST(test_SamplerInit_AcceptsPowersOfTwo);
    RUN_TEST(test_SamplerCalls_OnZeroInitialisedSampler);
    RUN_TEST(test_SamplerCalls_NullArguments);

    printf("\n--- Position Arithmetic ---\n");
    RUN_TEST(test_Sample_NothingWrittenIsZero);
    RUN_TEST(test_Sample_CountsBytesInFirstLap);
    RUN_TEST(test_Sample_HalfTransferPendingAloneIsValid);
    RUN_TEST(test_Sample_AddsServedLaps);
    RUN_TEST(test_Sample_CountsPendingLap);
    RUN_TEST(test_Sample_LapBoundaryAfterService);
    RUN_TEST(test_Sample_LapBoundaryWithLapPending);
    RUN_TEST(test_Sample_SmallestCapacity);
    RUN_TEST(test_Sample_LargestCapacity);
    RUN_TEST(test_Sample_PositionWrapsAt2To32);

    printf("\n--- Uncertainty and the Latch ---\n");
    RUN_TEST(test_Sample_BothFlagsPendingIsUncertain);
    RUN_TEST(test_Sample_SecondLapBehindPendingFlagIsUncertain);
    RUN_TEST(test_Events_HalfTransferWithLapPendingLatches);
    RUN_TEST(test_Sample_LatchSetDuringAnAttemptIsUncertain);
    RUN_TEST(test_Events_TransferCompleteWithHalfPendingLatches);
    RUN_TEST(test_Events_TransferCompleteAloneCountsTheLap);
    RUN_TEST(test_Events_HalfTransferNeverCountsALap);
    RUN_TEST(test_Latch_HoldsUntilReset);

    printf("\n--- Retries and the Lap Race ---\n");
    RUN_TEST(test_Sample_RetriesWhenCountReadsZero);
    RUN_TEST(test_Sample_CountStuckAtZeroIsInFlight);
    RUN_TEST(test_Sample_GivesUpAfterFourAttempts);
    RUN_TEST(test_Sample_SucceedsOnTheLastAttempt);
    RUN_TEST(test_Sample_LapEndsBeforeCountRead);
    RUN_TEST(test_Sample_LapCountedBeforeCountRead);
    RUN_TEST(test_Sample_LapCountedBeforeFirstFlagRead);
    RUN_TEST(test_Sample_LapEndsAfterCountRead);
    RUN_TEST(test_Sample_LapCountedAfterSecondFlagRead);
    RUN_TEST(test_Sample_ReadingsThatKeepChangingAreUnstable);
    RUN_TEST(test_Sample_ReportsTheLastAttemptsReason);

    printf("\n--- Stopped Producer, Bad Count, Read Order ---\n");
    RUN_TEST(test_Sample_StoppedProducerIsReportedFirst);
    RUN_TEST(test_Sample_StopDuringALaterAttempt);
    RUN_TEST(test_Sample_CountAboveCapacityIsInvalid);
    RUN_TEST(test_Sample_VerdictsFollowAFixedOrder);
    RUN_TEST(test_Sample_ReadsInAFixedOrder);

    printf("\n--- Reference Model ---\n");
    RUN_TEST(test_Model_RandomInterleavingsMatchTruePosition);

    return UNITY_END();
}
