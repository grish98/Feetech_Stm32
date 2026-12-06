/**
 ******************************************************************************
 * @file           : sts_dma_sampler.h
 * @brief          : Byte position of a circular DMA producer
 * @author         : Grisham Balloo
 * @date           : 2026-12-06
 ******************************************************************************
 * @details
 * Turns the state of a circular receive DMA (laps counted, transfer-complete
 * and half-transfer flags, remaining count) into the total bytes written,
 * modulo 2^32, or reports why no trustworthy position exists.
 *
 * Typical use (the port supplies the four accessors and the context):
 * @code{.c}
 * static const sts_dma_sampler_port_t port = {tc_pending, ht_pending, remaining, stopped};
 * sts_dma_sampler_t sampler;
 * sts_dma_sampler_init(&sampler, &port, &context, 256U);
 * // Start the circular DMA on a 256-byte buffer. In its interrupt, after the
 * // flag is cleared: sts_dma_sampler_on_half_transfer(&sampler) on HT and
 * // sts_dma_sampler_on_transfer_complete(&sampler) on TC.
 * uint32_t produced;
 * sts_dma_sampler_status_t status = sts_dma_sampler_sample(&sampler, &produced);
 * // Use produced only on OK. To restart the producer: stop it, reset the
 * // sampler, then start it again.
 * @endcode
 *
 * @see @ref ring_buffer_design for the reasoning behind the read order
 *      (docs/ring-buffer.md in the source tree).
 *
 * @attention
 * Copyright (c) 2026 Grisham Balloo. All rights reserved.
 ******************************************************************************
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/** Attempts one sample makes before it reports the last attempt's reason. */
#define STS_DMA_SAMPLER_MAX_ATTEMPTS 4U

/** Result of every sts_dma_sampler function that can fail. */
typedef enum {
    STS_DMA_SAMPLER_OK = 0,
    STS_DMA_SAMPLER_ERR_NULL_PTR,  /**< Required pointer is NULL, including the port of a zero-initialised sampler */
    STS_DMA_SAMPLER_ERR_INVALID,   /**< Capacity not a power of two (2 to 32768), or a count above the capacity */
    STS_DMA_SAMPLER_ERR_STOPPED,   /**< The port reports that the producer has stopped */
    STS_DMA_SAMPLER_ERR_UNCERTAIN, /**< A lap may be uncounted: both flags pending now, or latched since the last reset */
    STS_DMA_SAMPLER_ERR_IN_FLIGHT, /**< The remaining count read 0 on the last attempt */
    STS_DMA_SAMPLER_ERR_UNSTABLE   /**< The lap count or the transfer-complete flag changed during the last attempt */
} sts_dma_sampler_status_t;

/**
 * @brief Hardware state passed unchanged to the accessors.
 * The port defines struct sts_dma_sampler_context once for the program.
 */
typedef struct sts_dma_sampler_context sts_dma_sampler_context_t;

/**
 * @brief The port's view of one circular DMA. Each accessor reads one fact
 * and has no other effect. tc_pending and ht_pending are also called from
 * the producer's interrupt.
 */
typedef struct {
    bool (*tc_pending)(sts_dma_sampler_context_t *context);    /**< Transfer-complete flag set and not yet cleared */
    bool (*ht_pending)(sts_dma_sampler_context_t *context);    /**< Half-transfer flag set and not yet cleared */
    uint16_t (*remaining)(sts_dma_sampler_context_t *context); /**< Bytes left in this lap: capacity down to 1 */
    bool (*stopped)(sts_dma_sampler_context_t *context);       /**< The DMA is no longer filling the buffer */
} sts_dma_sampler_port_t;

/**
 * @brief Caller-allocated state. Fields may be inspected, never modified.
 * A zero-initialised sampler reports NULL_PTR until init.
 */
typedef struct {
    const sts_dma_sampler_port_t *port; /**< Accessors; must outlive the sampler */
    sts_dma_sampler_context_t *context; /**< Passed to every accessor */
    uint16_t capacity;                  /**< Bytes per lap, a power of two */
    volatile uint32_t wraps;            /**< Laps counted by the transfer-complete event */
    volatile bool uncertain;            /**< Latched when an event shows a lap may be uncounted */
} sts_dma_sampler_t;

/**
 * @brief Binds the sampler to its accessors with no laps counted.
 * Call before the producer starts.
 * @param sampler  The sampler to set up.
 * @param port     Accessor table with all four functions set.
 * @param context  Passed to the accessors unchanged.
 * @param capacity The DMA buffer length: a power of two from 2 to 32768.
 * @return OK, NULL_PTR, or INVALID. Failure leaves sampler unchanged.
 */
sts_dma_sampler_status_t sts_dma_sampler_init(sts_dma_sampler_t *sampler, const sts_dma_sampler_port_t *port,
                                              sts_dma_sampler_context_t *context, uint16_t capacity);

/**
 * @brief Clears the lap count and the latch for a new producer session.
 * Call from the consumer's context while the producer's interrupt cannot
 * run: after the producer has stopped and before it starts again.
 * @param sampler The sampler.
 * @return OK or NULL_PTR.
 */
sts_dma_sampler_status_t sts_dma_sampler_reset(sts_dma_sampler_t *sampler);

/**
 * @brief Half-transfer event. Call from the producer's interrupt after the
 * flag is cleared. Latches uncertainty if transfer-complete is pending.
 * @param sampler The sampler; NULL or zero-initialised is ignored.
 */
void sts_dma_sampler_on_half_transfer(sts_dma_sampler_t *sampler);

/**
 * @brief Transfer-complete event. Call from the producer's interrupt after
 * the flag is cleared. Counts the lap; latches uncertainty if half-transfer
 * is pending.
 * @param sampler The sampler; NULL or zero-initialised is ignored.
 */
void sts_dma_sampler_on_transfer_complete(sts_dma_sampler_t *sampler);

/**
 * @brief Reports the total bytes written in this session, modulo 2^32.
 * Call from one consumer context that cannot preempt the producer's
 * interrupt. Makes up to STS_DMA_SAMPLER_MAX_ATTEMPTS attempts of five
 * accessor calls each.
 * @param sampler       The sampler.
 * @param[out] produced Written only on OK.
 * @return OK, NULL_PTR, INVALID, STOPPED, UNCERTAIN, IN_FLIGHT, or UNSTABLE.
 */
sts_dma_sampler_status_t sts_dma_sampler_sample(const sts_dma_sampler_t *sampler, uint32_t *produced);
