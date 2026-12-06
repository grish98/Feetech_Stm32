/**
 ******************************************************************************
 * @file           : test_sts_dma_sampler.h
 * @brief          : Prototypes for the Circular DMA Sampler Verification Suite
 * @author         : Grisham Balloo
 * @date           : 2026-12-06
 ******************************************************************************
 * @note All functions conform to the Unity Test Framework signature: void func(void).
 * @attention
 * Copyright (c) 2026 Grisham Balloo. All rights reserved.
 ******************************************************************************
 */

#pragma once

/* =========================================================================
   INIT AND ARGUMENT CHECKS
   ========================================================================= */
extern void test_SamplerInit_BindsAndStartsWithNoLaps(void);
extern void test_SamplerInit_RejectsNullArguments(void);
extern void test_SamplerInit_RejectsMissingAccessor(void);
extern void test_SamplerInit_RejectsCapacityNotPowerOfTwo(void);
extern void test_SamplerInit_AcceptsPowersOfTwo(void);
extern void test_SamplerCalls_OnZeroInitialisedSampler(void);
extern void test_SamplerCalls_NullArguments(void);

/* =========================================================================
   POSITION ARITHMETIC
   ========================================================================= */
extern void test_Sample_NothingWrittenIsZero(void);
extern void test_Sample_CountsBytesInFirstLap(void);
extern void test_Sample_HalfTransferPendingAloneIsValid(void);
extern void test_Sample_AddsServedLaps(void);
extern void test_Sample_CountsPendingLap(void);
extern void test_Sample_LapBoundaryAfterService(void);
extern void test_Sample_LapBoundaryWithLapPending(void);
extern void test_Sample_SmallestCapacity(void);
extern void test_Sample_LargestCapacity(void);
extern void test_Sample_PositionWrapsAt2To32(void);

/* =========================================================================
   UNCERTAINTY AND THE LATCH
   ========================================================================= */
extern void test_Sample_BothFlagsPendingIsUncertain(void);
extern void test_Sample_SecondLapBehindPendingFlagIsUncertain(void);
extern void test_Events_HalfTransferWithLapPendingLatches(void);
extern void test_Sample_LatchSetDuringAnAttemptIsUncertain(void);
extern void test_Events_TransferCompleteWithHalfPendingLatches(void);
extern void test_Events_TransferCompleteAloneCountsTheLap(void);
extern void test_Events_HalfTransferNeverCountsALap(void);
extern void test_Latch_HoldsUntilReset(void);

/* =========================================================================
   RETRIES AND THE LAP RACE
   ========================================================================= */
extern void test_Sample_RetriesWhenCountReadsZero(void);
extern void test_Sample_CountStuckAtZeroIsInFlight(void);
extern void test_Sample_GivesUpAfterFourAttempts(void);
extern void test_Sample_SucceedsOnTheLastAttempt(void);
extern void test_Sample_LapEndsBeforeCountRead(void);
extern void test_Sample_LapCountedBeforeCountRead(void);
extern void test_Sample_LapCountedBeforeFirstFlagRead(void);
extern void test_Sample_LapEndsAfterCountRead(void);
extern void test_Sample_LapCountedAfterSecondFlagRead(void);
extern void test_Sample_ReadingsThatKeepChangingAreUnstable(void);
extern void test_Sample_ReportsTheLastAttemptsReason(void);

/* =========================================================================
   STOPPED PRODUCER, BAD COUNT, READ ORDER
   ========================================================================= */
extern void test_Sample_StoppedProducerIsReportedFirst(void);
extern void test_Sample_StopDuringALaterAttempt(void);
extern void test_Sample_CountAboveCapacityIsInvalid(void);
extern void test_Sample_VerdictsFollowAFixedOrder(void);
extern void test_Sample_ReadsInAFixedOrder(void);

/* =========================================================================
   REFERENCE MODEL
   ========================================================================= */
extern void test_Model_RandomInterleavingsMatchTruePosition(void);
