/**
 ******************************************************************************
 * @file           : test_sts_dma_sampler.c
 * @brief          : Unit Tests for the Circular DMA Sampler
 * @author         : Grisham Balloo
 * @date           : 2026-12-06
 ******************************************************************************
 * @details
 * A fake DMA counts down an 8-byte lap, raises its half-transfer and
 * transfer-complete flags and keeps the true number of bytes written. A
 * script makes bytes arrive, or the interrupt run, before or after a chosen
 * accessor call, so each race is placed between two specific reads. A
 * fixed-seed model checks 50,000 samples at each of capacities 2, 8 and 64
 * against the true byte count.
 *
 * @see Lib/STS_Servo/Inc/sts_dma_sampler.h for the target API documentation.
 *
 * @attention
 * Copyright (c) 2026 Grisham Balloo. All rights reserved.
 ******************************************************************************
 */
#include "unity.h"
#include "sts_dma_sampler.h"
#include "test_sts_dma_sampler.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#define TEST_CAPACITY     8U
#define PRODUCED_SENTINEL UINT32_C(0xDEADBEEF) /* still there after a failed sample */
#define CALLS_PER_ATTEMPT 5U
#define SCRIPT_MAX        4U
#define LOG_MAX           20U /* four attempts */

/* The accessor calls of one attempt, in order. */
typedef enum { FIRST_TC = 1, COUNT, HT, SECOND_TC, STOPPED } Read;

typedef enum {
    WRITE,            /* bytes arrive; the interrupt does not run */
    SERVE,            /* the interrupt runs */
    WRITE_THEN_SERVE, /* bytes arrive, then the interrupt runs once */
    WRITE_SERVED,     /* bytes arrive with the interrupt run after each one */
    COUNT_READS_ZERO, /* the next `bytes` reads of the count return 0 */
    STOP              /* the producer stops */
} Action;

typedef struct {
    uint32_t call; /* accessor call number, counted from 1 since the last start */
    bool after;    /* run once the call has taken its value, not before */
    Action action;
    uint32_t bytes;
} Step;

/* The fake DMA behind the accessors. */
struct sts_dma_sampler_context {
    uint16_t capacity;
    uint16_t remaining;             /* counts down to 1, then reloads */
    bool tc;
    bool ht;
    bool stopped;
    uint64_t written;               /* true bytes written this session */
    uint64_t written_at_count_read; /* its value at the latest read of the count */
    uint32_t calls;                 /* accessor calls made by sample */
    Read log[LOG_MAX];
    Step script[SCRIPT_MAX];
    uint32_t steps;
    uint32_t zero_count_reads;      /* this many reads of the count return 0 */
    bool override_count;
    uint16_t count_value;           /* returned by the count read while override_count is set */
    bool in_interrupt;              /* the event functions are reading the flags */
    void (*activity)(void);         /* the model's hook: runs before and after each call */
};

static sts_dma_sampler_context_t dma;
static sts_dma_sampler_t sampler;

static void dma_write(uint32_t n) {
    for (uint32_t i = 0U; i < n; i++) {
        dma.remaining = (uint16_t)(dma.remaining - 1U);
        if (dma.remaining == (uint16_t)(dma.capacity / 2U)) {
            dma.ht = true;
        }
        if (dma.remaining == 0U) {
            dma.remaining = dma.capacity;
            dma.tc = true;
        }
        dma.written++;
    }
}

/* An event as the interrupt delivers it: its flag reads are not part of a sample. */
static void fire_half_transfer(void) {
    dma.in_interrupt = true;
    sts_dma_sampler_on_half_transfer(&sampler);
    dma.in_interrupt = false;
}

static void fire_transfer_complete(void) {
    dma.in_interrupt = true;
    sts_dma_sampler_on_transfer_complete(&sampler);
    dma.in_interrupt = false;
}

/* The interrupt as the F1 HAL runs it: one flag per entry, half-transfer first,
 * each cleared before its event. `gap` bytes arrive after the first entry. */
static void dma_serve_with_gap(uint32_t gap) {
    for (uint32_t entry = 0U; entry < 4U && (dma.ht || dma.tc); entry++) {
        if (dma.ht) {
            dma.ht = false;
            fire_half_transfer();
        } else {
            dma.tc = false;
            fire_transfer_complete();
        }
        if (entry == 0U) {
            dma_write(gap);
        }
    }
}

static void dma_serve(void) {
    dma_serve_with_gap(0U);
}

/* Normal traffic: the interrupt keeps up with every flag. */
static void dma_write_served(uint32_t n) {
    for (uint32_t i = 0U; i < n; i++) {
        dma_write(1U);
        dma_serve();
    }
}

static void run_action(Action action, uint32_t bytes) {
    switch (action) {
    case WRITE:
        dma_write(bytes);
        break;
    case SERVE:
        dma_serve();
        break;
    case WRITE_THEN_SERVE:
        dma_write(bytes);
        dma_serve();
        break;
    case WRITE_SERVED:
        dma_write_served(bytes);
        break;
    case COUNT_READS_ZERO:
        dma.zero_count_reads = bytes;
        break;
    case STOP:
        dma.stopped = true;
        break;
    default:
        TEST_FAIL_MESSAGE("unknown action");
        break;
    }
}

static void run_script(const sts_dma_sampler_context_t *context, bool after) {
    for (uint32_t i = 0U; i < context->steps; i++) {
        const Step *step = &context->script[i];
        if (step->call == context->calls && step->after == after) {
            run_action(step->action, step->bytes);
        }
    }
}

/* Returns false for a read made by an event function, which is not part of a sample. */
static bool enter_call(sts_dma_sampler_context_t *context, Read which) {
    if (context->in_interrupt) {
        return false;
    }
    if (context->calls < LOG_MAX) {
        context->log[context->calls] = which;
    }
    context->calls++;
    run_script(context, false);
    if (context->activity != NULL) {
        context->activity();
    }
    return true;
}

static void leave_call(const sts_dma_sampler_context_t *context, bool entered) {
    if (!entered) {
        return;
    }
    run_script(context, true);
    if (context->activity != NULL) {
        context->activity();
    }
}

static bool fake_tc_pending(sts_dma_sampler_context_t *context) {
    const bool entered = enter_call(context, (context->calls % CALLS_PER_ATTEMPT == 0U) ? FIRST_TC : SECOND_TC);
    const bool value = context->tc;
    leave_call(context, entered);
    return value;
}

static bool fake_ht_pending(sts_dma_sampler_context_t *context) {
    const bool entered = enter_call(context, HT);
    const bool value = context->ht;
    leave_call(context, entered);
    return value;
}

static uint16_t fake_remaining(sts_dma_sampler_context_t *context) {
    const bool entered = enter_call(context, COUNT);
    uint16_t value = context->remaining;
    context->written_at_count_read = context->written;
    if (context->zero_count_reads > 0U) {
        context->zero_count_reads--;
        value = 0U;
    } else if (context->override_count) {
        value = context->count_value;
    }
    leave_call(context, entered);
    return value;
}

static bool fake_stopped(sts_dma_sampler_context_t *context) {
    const bool entered = enter_call(context, STOPPED);
    const bool value = context->stopped;
    leave_call(context, entered);
    return value;
}

static const sts_dma_sampler_port_t fake_port = {fake_tc_pending, fake_ht_pending, fake_remaining, fake_stopped};

/* A fresh producer session on a fresh sampler. */
static void start(uint16_t capacity) {
    dma = (sts_dma_sampler_context_t){.capacity = capacity, .remaining = capacity};
    TEST_ASSERT_EQUAL(STS_DMA_SAMPLER_OK, sts_dma_sampler_init(&sampler, &fake_port, &dma, capacity));
}

/* The accessor call number of `which` in the given attempt, both counted from 1. */
static uint32_t call_of(uint32_t attempt, Read which) {
    return ((attempt - 1U) * CALLS_PER_ATTEMPT) + (uint32_t)which;
}

static void before_call(uint32_t call, Action action, uint32_t bytes) {
    TEST_ASSERT_TRUE(dma.steps < SCRIPT_MAX);
    dma.script[dma.steps] = (Step){.call = call, .after = false, .action = action, .bytes = bytes};
    dma.steps++;
}

static void after_call(uint32_t call, Action action, uint32_t bytes) {
    TEST_ASSERT_TRUE(dma.steps < SCRIPT_MAX);
    dma.script[dma.steps] = (Step){.call = call, .after = true, .action = action, .bytes = bytes};
    dma.steps++;
}

static void expect_position(uint32_t expected, uint32_t attempts) {
    uint32_t produced = PRODUCED_SENTINEL;
    TEST_ASSERT_EQUAL(STS_DMA_SAMPLER_OK, sts_dma_sampler_sample(&sampler, &produced));
    TEST_ASSERT_EQUAL_UINT32(expected, produced);
    TEST_ASSERT_EQUAL_UINT32(attempts * CALLS_PER_ATTEMPT, dma.calls);
}

/* A failed sample must also leave the output alone. */
static void expect_failure(sts_dma_sampler_status_t expected, uint32_t attempts) {
    uint32_t produced = PRODUCED_SENTINEL;
    TEST_ASSERT_EQUAL(expected, sts_dma_sampler_sample(&sampler, &produced));
    TEST_ASSERT_EQUAL_UINT32(PRODUCED_SENTINEL, produced);
    TEST_ASSERT_EQUAL_UINT32(attempts * CALLS_PER_ATTEMPT, dma.calls);
}

void setUp(void) {
    start(TEST_CAPACITY);
}

void tearDown(void) {
}

/* =========================================================================
   INIT AND ARGUMENT CHECKS
   ========================================================================= */

/* Leaves a lap counted and the latch set, so that a call which clears or keeps them shows. */
static void make_state_dirty(void) {
    dma_write(TEST_CAPACITY);
    dma_serve();
    TEST_ASSERT_EQUAL_UINT32(1U, sampler.wraps);
    TEST_ASSERT_TRUE(sampler.uncertain);
}

/* A second binding for the calls that must be rejected: writing either one would show. */
static sts_dma_sampler_context_t other_context;
static const sts_dma_sampler_port_t other_port = {fake_tc_pending, fake_ht_pending, fake_remaining, fake_stopped};

static void assert_sampler_unchanged(void) {
    TEST_ASSERT_EQUAL_PTR(&fake_port, sampler.port);
    TEST_ASSERT_EQUAL_PTR(&dma, sampler.context);
    TEST_ASSERT_EQUAL_UINT16(TEST_CAPACITY, sampler.capacity);
    TEST_ASSERT_EQUAL_UINT32(1U, sampler.wraps);
    TEST_ASSERT_TRUE(sampler.uncertain);
}

void test_SamplerInit_BindsAndStartsWithNoLaps(void) {
    make_state_dirty();

    TEST_ASSERT_EQUAL(STS_DMA_SAMPLER_OK, sts_dma_sampler_init(&sampler, &other_port, &other_context, 16U));
    TEST_ASSERT_EQUAL_PTR(&other_port, sampler.port);
    TEST_ASSERT_EQUAL_PTR(&other_context, sampler.context);
    TEST_ASSERT_EQUAL_UINT16(16U, sampler.capacity);
    TEST_ASSERT_EQUAL_UINT32(0U, sampler.wraps);
    TEST_ASSERT_FALSE(sampler.uncertain);
}

void test_SamplerInit_RejectsNullArguments(void) {
    make_state_dirty();

    TEST_ASSERT_EQUAL(STS_DMA_SAMPLER_ERR_NULL_PTR, sts_dma_sampler_init(NULL, &other_port, &other_context, 16U));
    TEST_ASSERT_EQUAL(STS_DMA_SAMPLER_ERR_NULL_PTR, sts_dma_sampler_init(&sampler, NULL, &other_context, 16U));
    TEST_ASSERT_EQUAL(STS_DMA_SAMPLER_ERR_NULL_PTR, sts_dma_sampler_init(&sampler, &other_port, NULL, 16U));
    /* A NULL pointer is reported ahead of a bad capacity, as from a zero-filled configuration. */
    TEST_ASSERT_EQUAL(STS_DMA_SAMPLER_ERR_NULL_PTR, sts_dma_sampler_init(&sampler, NULL, &other_context, 0U));
    assert_sampler_unchanged();
}

void test_SamplerInit_RejectsMissingAccessor(void) {
    make_state_dirty();

    sts_dma_sampler_port_t port = fake_port;
    port.tc_pending = NULL;
    TEST_ASSERT_EQUAL(STS_DMA_SAMPLER_ERR_NULL_PTR, sts_dma_sampler_init(&sampler, &port, &other_context, 16U));
    port = fake_port;
    port.ht_pending = NULL;
    TEST_ASSERT_EQUAL(STS_DMA_SAMPLER_ERR_NULL_PTR, sts_dma_sampler_init(&sampler, &port, &other_context, 16U));
    port = fake_port;
    port.remaining = NULL;
    TEST_ASSERT_EQUAL(STS_DMA_SAMPLER_ERR_NULL_PTR, sts_dma_sampler_init(&sampler, &port, &other_context, 16U));
    port = fake_port;
    port.stopped = NULL;
    TEST_ASSERT_EQUAL(STS_DMA_SAMPLER_ERR_NULL_PTR, sts_dma_sampler_init(&sampler, &port, &other_context, 16U));
    TEST_ASSERT_EQUAL(STS_DMA_SAMPLER_ERR_NULL_PTR, sts_dma_sampler_init(&sampler, &port, &other_context, 0U));
    assert_sampler_unchanged();
}

void test_SamplerInit_RejectsCapacityNotPowerOfTwo(void) {
    static const uint16_t rejected[] = {0U, 1U, 3U, 6U, 12U, 255U, 257U, 32767U, 32769U, 65535U};
    make_state_dirty();

    for (size_t i = 0U; i < sizeof(rejected) / sizeof(rejected[0]); i++) {
        TEST_ASSERT_EQUAL(STS_DMA_SAMPLER_ERR_INVALID,
                          sts_dma_sampler_init(&sampler, &other_port, &other_context, rejected[i]));
    }
    assert_sampler_unchanged();
}

void test_SamplerInit_AcceptsPowersOfTwo(void) {
    static const uint16_t accepted[] = {2U, 256U, 32768U};

    for (size_t i = 0U; i < sizeof(accepted) / sizeof(accepted[0]); i++) {
        TEST_ASSERT_EQUAL(STS_DMA_SAMPLER_OK, sts_dma_sampler_init(&sampler, &fake_port, &dma, accepted[i]));
        TEST_ASSERT_EQUAL_UINT16(accepted[i], sampler.capacity);
    }
}

void test_SamplerCalls_OnZeroInitialisedSampler(void) {
    sts_dma_sampler_t blank = {.port = NULL};
    uint32_t produced = PRODUCED_SENTINEL;

    TEST_ASSERT_EQUAL(STS_DMA_SAMPLER_ERR_NULL_PTR, sts_dma_sampler_sample(&blank, &produced));
    TEST_ASSERT_EQUAL_UINT32(PRODUCED_SENTINEL, produced);
    TEST_ASSERT_EQUAL(STS_DMA_SAMPLER_ERR_NULL_PTR, sts_dma_sampler_reset(&blank));
    sts_dma_sampler_on_half_transfer(&blank);
    sts_dma_sampler_on_transfer_complete(&blank);
    TEST_ASSERT_EQUAL_UINT32(0U, blank.wraps);
    TEST_ASSERT_FALSE(blank.uncertain);
}

void test_SamplerCalls_NullArguments(void) {
    uint32_t produced = PRODUCED_SENTINEL;

    TEST_ASSERT_EQUAL(STS_DMA_SAMPLER_ERR_NULL_PTR, sts_dma_sampler_sample(NULL, &produced));
    TEST_ASSERT_EQUAL(STS_DMA_SAMPLER_ERR_NULL_PTR, sts_dma_sampler_sample(&sampler, NULL));
    TEST_ASSERT_EQUAL(STS_DMA_SAMPLER_ERR_NULL_PTR, sts_dma_sampler_reset(NULL));
    sts_dma_sampler_on_half_transfer(NULL);
    sts_dma_sampler_on_transfer_complete(NULL);
    TEST_ASSERT_EQUAL_UINT32(PRODUCED_SENTINEL, produced);
    TEST_ASSERT_EQUAL_UINT32(0U, dma.calls);
}

/* =========================================================================
   POSITION ARITHMETIC
   ========================================================================= */

void test_Sample_NothingWrittenIsZero(void) {
    expect_position(0U, 1U);
}

void test_Sample_CountsBytesInFirstLap(void) {
    dma_write(3U);
    expect_position(3U, 1U);
}

void test_Sample_HalfTransferPendingAloneIsValid(void) {
    dma_write(5U);
    TEST_ASSERT_TRUE(dma.ht);
    TEST_ASSERT_FALSE(dma.tc);
    expect_position(5U, 1U);
}

void test_Sample_AddsServedLaps(void) {
    dma_write_served((3U * TEST_CAPACITY) + 5U);
    TEST_ASSERT_EQUAL_UINT32(3U, sampler.wraps);
    expect_position(29U, 1U);
}

/* The lap has ended but its interrupt has not run yet. */
void test_Sample_CountsPendingLap(void) {
    dma_write_served(7U);
    dma_write(2U);
    TEST_ASSERT_TRUE(dma.tc);
    TEST_ASSERT_FALSE(dma.ht);
    TEST_ASSERT_EQUAL_UINT32(0U, sampler.wraps);
    expect_position(9U, 1U);
}

void test_Sample_LapBoundaryAfterService(void) {
    dma_write_served(2U * TEST_CAPACITY);
    TEST_ASSERT_EQUAL_UINT16(TEST_CAPACITY, dma.remaining);
    expect_position(16U, 1U);
}

void test_Sample_LapBoundaryWithLapPending(void) {
    dma_write_served(7U);
    dma_write(1U);
    TEST_ASSERT_TRUE(dma.tc);
    TEST_ASSERT_EQUAL_UINT16(TEST_CAPACITY, dma.remaining);
    expect_position(8U, 1U);
}

void test_Sample_SmallestCapacity(void) {
    start(2U);
    dma_write(1U); /* half-transfer pending alone */
    expect_position(1U, 1U);

    start(2U);
    dma_write_served(1U);
    dma_write(1U); /* lap pending, count back at 2 */
    expect_position(2U, 1U);

    start(2U);
    dma_write_served(5U);
    expect_position(5U, 1U);
}

/* Three laps of 32768 bytes do not fit 16 bits. */
void test_Sample_LargestCapacity(void) {
    start(32768U);
    dma_write(5U);
    expect_position(5U, 1U);

    start(32768U);
    dma_write_served((3U * 32768U) + 7U);
    expect_position(98311U, 1U);

    start(32768U);
    dma_write_served(32767U);
    dma_write(2U); /* lap pending */
    expect_position(32769U, 1U);
}

/* The lap count is set directly: reaching it by events would take 2^29 laps. */
void test_Sample_PositionWrapsAt2To32(void) {
    dma_write(3U);
    sampler.wraps = UINT32_C(0x1FFFFFFF); /* the last lap before the position passes 2^32 */
    expect_position(UINT32_C(0xFFFFFFFB), 1U);

    start(TEST_CAPACITY);
    dma_write_served(7U);
    dma_write(4U); /* lap pending, 3 bytes into the next */
    sampler.wraps = UINT32_C(0x1FFFFFFF);
    expect_position(3U, 1U);

    start(TEST_CAPACITY);
    dma_write_served(7U);
    dma_write(4U);
    sampler.wraps = UINT32_MAX; /* the lap count itself wraps */
    expect_position(3U, 1U);
}

/* =========================================================================
   UNCERTAINTY AND THE LATCH
   ========================================================================= */

/* The interrupt has been held off for more than half a lap. */
void test_Sample_BothFlagsPendingIsUncertain(void) {
    dma_write(TEST_CAPACITY + 4U);
    TEST_ASSERT_TRUE(dma.tc);
    TEST_ASSERT_TRUE(dma.ht);
    expect_failure(STS_DMA_SAMPLER_ERR_UNCERTAIN, 1U);
    TEST_ASSERT_FALSE(sampler.uncertain);
}

/* One lap is pending; a whole second lap arrives before the count is read.
 * Both readings of the flag and the count look the same as before it. */
void test_Sample_SecondLapBehindPendingFlagIsUncertain(void) {
    dma_write_served(7U);
    dma_write(2U);
    before_call(call_of(1U, COUNT), WRITE, TEST_CAPACITY);
    expect_failure(STS_DMA_SAMPLER_ERR_UNCERTAIN, 1U);
    TEST_ASSERT_EQUAL_UINT64(17U, dma.written);
}

/* The interrupt runs late: half-transfer is handled with the lap's end already pending. */
void test_Events_HalfTransferWithLapPendingLatches(void) {
    dma_write(TEST_CAPACITY);
    dma_serve();
    TEST_ASSERT_TRUE(sampler.uncertain);
    TEST_ASSERT_EQUAL_UINT32(1U, sampler.wraps);
    expect_failure(STS_DMA_SAMPLER_ERR_UNCERTAIN, 1U);
}

/* The late interrupt runs while an attempt is under way: that attempt must see the latch it sets. */
void test_Sample_LatchSetDuringAnAttemptIsUncertain(void) {
    dma_write(TEST_CAPACITY + 4U);
    before_call(call_of(1U, COUNT), SERVE, 0U);
    expect_failure(STS_DMA_SAMPLER_ERR_UNCERTAIN, 1U);
    TEST_ASSERT_TRUE(sampler.uncertain);

    /* Even when it is set after every other reading of the attempt has been taken. */
    start(TEST_CAPACITY);
    dma_write(3U);
    before_call(call_of(1U, STOPPED), WRITE_THEN_SERVE, TEST_CAPACITY);
    expect_failure(STS_DMA_SAMPLER_ERR_UNCERTAIN, 1U);
    TEST_ASSERT_TRUE(sampler.uncertain);
}

void test_Events_TransferCompleteWithHalfPendingLatches(void) {
    dma.ht = true;
    fire_transfer_complete();
    TEST_ASSERT_TRUE(sampler.uncertain);
    TEST_ASSERT_EQUAL_UINT32(1U, sampler.wraps);
}

void test_Events_TransferCompleteAloneCountsTheLap(void) {
    fire_transfer_complete();
    fire_transfer_complete();
    TEST_ASSERT_EQUAL_UINT32(2U, sampler.wraps);
    TEST_ASSERT_FALSE(sampler.uncertain);
}

void test_Events_HalfTransferNeverCountsALap(void) {
    fire_half_transfer();
    TEST_ASSERT_EQUAL_UINT32(0U, sampler.wraps);
    TEST_ASSERT_FALSE(sampler.uncertain);

    dma.tc = true;
    fire_half_transfer();
    TEST_ASSERT_EQUAL_UINT32(0U, sampler.wraps);
    TEST_ASSERT_TRUE(sampler.uncertain);
}

void test_Latch_HoldsUntilReset(void) {
    dma_write(TEST_CAPACITY);
    dma_serve();
    dma_write_served(20U); /* clean traffic afterwards does not clear it */
    expect_failure(STS_DMA_SAMPLER_ERR_UNCERTAIN, 1U);

    TEST_ASSERT_EQUAL(STS_DMA_SAMPLER_OK, sts_dma_sampler_reset(&sampler));
    TEST_ASSERT_EQUAL_UINT32(0U, sampler.wraps);
    TEST_ASSERT_FALSE(sampler.uncertain);
    TEST_ASSERT_EQUAL_PTR(&fake_port, sampler.port);
    TEST_ASSERT_EQUAL_PTR(&dma, sampler.context);
    TEST_ASSERT_EQUAL_UINT16(TEST_CAPACITY, sampler.capacity);

    dma = (sts_dma_sampler_context_t){.capacity = TEST_CAPACITY, .remaining = TEST_CAPACITY}; /* producer restarted */
    dma_write(3U);
    expect_position(3U, 1U);
}

/* =========================================================================
   RETRIES AND THE LAP RACE
   ========================================================================= */

void test_Sample_RetriesWhenCountReadsZero(void) {
    dma_write(3U);
    dma.zero_count_reads = 1U;
    expect_position(3U, 2U);
}

void test_Sample_CountStuckAtZeroIsInFlight(void) {
    dma_write(3U);
    dma.zero_count_reads = 100U;
    expect_failure(STS_DMA_SAMPLER_ERR_IN_FLIGHT, STS_DMA_SAMPLER_MAX_ATTEMPTS);
}

/* The cap as a number: changing it is a decision, not a side effect. */
void test_Sample_GivesUpAfterFourAttempts(void) {
    dma_write(3U);
    dma.zero_count_reads = 100U;
    expect_failure(STS_DMA_SAMPLER_ERR_IN_FLIGHT, 4U);
}

void test_Sample_SucceedsOnTheLastAttempt(void) {
    dma_write(3U);
    dma.zero_count_reads = STS_DMA_SAMPLER_MAX_ATTEMPTS - 1U;
    expect_position(3U, STS_DMA_SAMPLER_MAX_ATTEMPTS);
}

/* The lap ends between the first flag read and the count read: the count has
 * reloaded, and without the second flag read the result would be 1, not 9. */
void test_Sample_LapEndsBeforeCountRead(void) {
    dma_write_served(7U);
    before_call(call_of(1U, COUNT), WRITE, 2U);
    expect_position(9U, 2U);
    TEST_ASSERT_EQUAL_UINT64(9U, dma.written);
}

/* The same, with the interrupt also run before the count read. */
void test_Sample_LapCountedBeforeCountRead(void) {
    dma_write_served(7U);
    before_call(call_of(1U, COUNT), WRITE_THEN_SERVE, 2U);
    expect_position(9U, 2U);
    TEST_ASSERT_EQUAL_UINT32(1U, sampler.wraps);
}

/* A pending lap is counted after the lap count was read and before the flag is:
 * neither reading shows it, and the result would be 0, not 8. */
void test_Sample_LapCountedBeforeFirstFlagRead(void) {
    dma_write_served(7U);
    dma_write(1U);
    before_call(call_of(1U, FIRST_TC), SERVE, 0U);
    expect_position(8U, 2U);
}

void test_Sample_LapEndsAfterCountRead(void) {
    dma_write_served(7U);
    before_call(call_of(1U, HT), WRITE, 2U);
    expect_position(9U, 2U);
}

void test_Sample_LapCountedAfterSecondFlagRead(void) {
    dma_write_served(7U);
    dma_write(2U);
    after_call(call_of(1U, SECOND_TC), SERVE, 0U);
    expect_position(9U, 2U);
}

/* A served lap during every attempt. */
void test_Sample_ReadingsThatKeepChangingAreUnstable(void) {
    dma_write(3U);
    for (uint32_t attempt = 1U; attempt <= STS_DMA_SAMPLER_MAX_ATTEMPTS; attempt++) {
        before_call(call_of(attempt, COUNT), WRITE_SERVED, TEST_CAPACITY);
    }
    expect_failure(STS_DMA_SAMPLER_ERR_UNSTABLE, STS_DMA_SAMPLER_MAX_ATTEMPTS);
    TEST_ASSERT_FALSE(sampler.uncertain);
}

void test_Sample_ReportsTheLastAttemptsReason(void) {
    dma_write(3U);
    for (uint32_t attempt = 1U; attempt < STS_DMA_SAMPLER_MAX_ATTEMPTS; attempt++) {
        before_call(call_of(attempt, COUNT), WRITE_SERVED, TEST_CAPACITY);
    }
    before_call(call_of(STS_DMA_SAMPLER_MAX_ATTEMPTS, COUNT), COUNT_READS_ZERO, 1U);
    expect_failure(STS_DMA_SAMPLER_ERR_IN_FLIGHT, STS_DMA_SAMPLER_MAX_ATTEMPTS);

    start(TEST_CAPACITY);
    dma_write(3U);
    dma.zero_count_reads = STS_DMA_SAMPLER_MAX_ATTEMPTS - 1U;
    before_call(call_of(STS_DMA_SAMPLER_MAX_ATTEMPTS, COUNT), WRITE_SERVED, TEST_CAPACITY);
    expect_failure(STS_DMA_SAMPLER_ERR_UNSTABLE, STS_DMA_SAMPLER_MAX_ATTEMPTS);
}

/* =========================================================================
   STOPPED PRODUCER, BAD COUNT, READ ORDER
   ========================================================================= */

/* Nothing else is trusted once the producer has stopped: not the flags, the count or the latch. */
void test_Sample_StoppedProducerIsReportedFirst(void) {
    dma_write(TEST_CAPACITY);
    dma_serve(); /* latch set */
    dma_write(TEST_CAPACITY + 4U); /* both flags pending */
    dma.override_count = true;
    dma.count_value = TEST_CAPACITY + 1U;
    dma.stopped = true;
    expect_failure(STS_DMA_SAMPLER_ERR_STOPPED, 1U);
}

void test_Sample_StopDuringALaterAttempt(void) {
    dma_write(3U);
    dma.zero_count_reads = 1U;
    before_call(call_of(2U, STOPPED), STOP, 0U);
    expect_failure(STS_DMA_SAMPLER_ERR_STOPPED, 2U);
}

void test_Sample_CountAboveCapacityIsInvalid(void) {
    dma_write(3U);
    dma.override_count = true;
    dma.count_value = TEST_CAPACITY + 1U;
    expect_failure(STS_DMA_SAMPLER_ERR_INVALID, 1U);

    /* Still reported with both flags pending. */
    start(TEST_CAPACITY);
    dma_write(TEST_CAPACITY + 4U);
    dma.override_count = true;
    dma.count_value = TEST_CAPACITY + 1U;
    expect_failure(STS_DMA_SAMPLER_ERR_INVALID, 1U);
}

/* When two verdicts apply to one attempt, the order of the checks decides which one is reported. */
void test_Sample_VerdictsFollowAFixedOrder(void) {
    /* The latch before a bad count. */
    dma_write(TEST_CAPACITY);
    dma_serve();
    dma.override_count = true;
    dma.count_value = TEST_CAPACITY + 1U;
    expect_failure(STS_DMA_SAMPLER_ERR_UNCERTAIN, 1U);

    /* Changed readings are retried before a bad count is judged. */
    start(TEST_CAPACITY);
    dma_write(3U);
    dma.override_count = true;
    dma.count_value = TEST_CAPACITY + 1U;
    before_call(call_of(1U, COUNT), WRITE_SERVED, TEST_CAPACITY);
    expect_failure(STS_DMA_SAMPLER_ERR_INVALID, 2U);

    /* Changed readings and a count of 0 in the last attempt: unstable. */
    start(TEST_CAPACITY);
    dma_write(3U);
    dma.zero_count_reads = 100U;
    before_call(call_of(STS_DMA_SAMPLER_MAX_ATTEMPTS, COUNT), WRITE_SERVED, TEST_CAPACITY);
    expect_failure(STS_DMA_SAMPLER_ERR_UNSTABLE, STS_DMA_SAMPLER_MAX_ATTEMPTS);

    /* A count of 0 is retried before both flags pending is judged. */
    start(TEST_CAPACITY);
    dma_write(TEST_CAPACITY + 4U);
    dma.zero_count_reads = 1U;
    expect_failure(STS_DMA_SAMPLER_ERR_UNCERTAIN, 2U);

    /* Changed readings are retried before both flags pending is judged: here the
     * lap is counted and half-transfer rises mid-attempt, and the retry succeeds. */
    start(TEST_CAPACITY);
    dma_write_served(7U);
    dma_write(1U);
    before_call(call_of(1U, HT), SERVE, 0U);
    before_call(call_of(1U, HT), WRITE, 4U);
    expect_position(12U, 2U);
    TEST_ASSERT_FALSE(sampler.uncertain);
}

void test_Sample_ReadsInAFixedOrder(void) {
    static const Read expected[] = {FIRST_TC, COUNT, HT, SECOND_TC, STOPPED, FIRST_TC, COUNT, HT, SECOND_TC, STOPPED};
    dma_write(3U);
    dma.zero_count_reads = 1U;
    expect_position(3U, 2U);
    for (size_t i = 0U; i < sizeof(expected) / sizeof(expected[0]); i++) {
        TEST_ASSERT_EQUAL(expected[i], dma.log[i]);
    }
}

/* =========================================================================
   REFERENCE MODEL
   ========================================================================= */

#define MODEL_SEED    UINT32_C(0x2545F491)
#define MODEL_SAMPLES 50000U
#define MODEL_LEAD    4U /* laps before the uint32_t rollover at which each session starts */

static uint32_t rng_state;
static uint32_t model_base;     /* the position of the session's first byte */
static uint32_t model_unstable; /* samples that ran out of attempts, over all capacities */

/* xorshift32: the same sequence on every platform. */
static uint32_t rng_below(uint32_t limit) {
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 17;
    rng_state ^= rng_state << 5;
    return rng_state % limit;
}

/* What can happen between two reads of one sample. */
static void model_activity(void) {
    const uint32_t roll = rng_below(64U);
    if (roll < 3U) {
        dma_write(1U + rng_below(3U));
    } else if (roll == 3U) {
        dma_write(rng_below(3U * (uint32_t)dma.capacity)); /* up to three laps with no interrupt */
    } else if (roll < 6U) {
        dma_serve();
    } else if (roll == 6U) {
        dma_serve_with_gap(rng_below((uint32_t)dma.capacity + 1U));
    } else {
        /* most of the time nothing happens */
    }
}

/* A new producer session whose positions cross the uint32_t rollover after MODEL_LEAD laps. */
static void model_restart(uint16_t capacity) {
    start(capacity);
    sampler.wraps = (UINT32_MAX / (uint32_t)capacity) - (MODEL_LEAD - 1U);
    model_base = sampler.wraps * (uint32_t)capacity;
}

static void run_model(uint16_t capacity) {
    uint32_t ok = 0U;
    uint32_t ok_after_retry = 0U;
    uint32_t uncertain = 0U;
    char where[64];

    model_restart(capacity);
    for (uint32_t i = 0U; i < MODEL_SAMPLES; i++) {
        if (sampler.uncertain) {
            model_restart(capacity); /* what the port's recovery does */
        }
        dma_write_served(rng_below(2U * (uint32_t)capacity));
        if (rng_below(8U) == 0U) {
            dma_write(rng_below(capacity)); /* the interrupt is behind when the sample starts */
        }

        uint32_t produced = PRODUCED_SENTINEL;
        dma.calls = 0U;
        dma.activity = model_activity;
        const sts_dma_sampler_status_t status = sts_dma_sampler_sample(&sampler, &produced);
        dma.activity = NULL;

        (void)snprintf(where, sizeof(where), "capacity %u, sample %lu", (unsigned)capacity, (unsigned long)i);
        if (status == STS_DMA_SAMPLER_OK) {
            const uint32_t expected = (uint32_t)((uint64_t)model_base + dma.written_at_count_read);
            TEST_ASSERT_EQUAL_UINT32_MESSAGE(expected, produced, where);
            ok++;
            if (dma.calls > CALLS_PER_ATTEMPT) {
                ok_after_retry++;
            }
        } else {
            TEST_ASSERT_EQUAL_UINT32_MESSAGE(PRODUCED_SENTINEL, produced, where);
            TEST_ASSERT_TRUE_MESSAGE(status == STS_DMA_SAMPLER_ERR_UNCERTAIN || status == STS_DMA_SAMPLER_ERR_UNSTABLE,
                                     where);
            if (status == STS_DMA_SAMPLER_ERR_UNCERTAIN) {
                uncertain++;
            } else {
                model_unstable++;
            }
        }
    }

    /* The run must have exercised each path it claims to check. */
    TEST_ASSERT_TRUE(ok > 0U);
    TEST_ASSERT_TRUE(ok_after_retry > 0U);
    TEST_ASSERT_TRUE(uncertain > 0U);
}

void test_Model_RandomInterleavingsMatchTruePosition(void) {
    rng_state = MODEL_SEED;
    model_unstable = 0U;
    run_model(2U);
    run_model(8U);
    run_model(64U);
    TEST_ASSERT_TRUE(model_unstable > 0U); /* rare at the larger capacities, so counted over the whole run */
}
