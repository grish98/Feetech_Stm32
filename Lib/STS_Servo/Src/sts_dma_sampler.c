/**
 ******************************************************************************
 * @file           : sts_dma_sampler.c
 * @brief          : Circular DMA position sampler implementation
 * @author         : Grisham Balloo
 * @date           : 2026-12-06
 ******************************************************************************
 * @details
 * Reads the lap count and the transfer-complete flag on both sides of the
 * remaining count, retries when either changed, and adds a lap that is
 * pending but not yet counted.
 *
 * @see Lib/STS_Servo/Inc/sts_dma_sampler.h for the API contract.
 *
 * @attention
 * Copyright (c) 2026 Grisham Balloo. All rights reserved.
 ******************************************************************************
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "sts_dma_sampler.h"

sts_dma_sampler_status_t sts_dma_sampler_init(sts_dma_sampler_t *sampler, const sts_dma_sampler_port_t *port,
                                              sts_dma_sampler_context_t *context, uint16_t capacity) {
    if (sampler == NULL || port == NULL || context == NULL) {
        return STS_DMA_SAMPLER_ERR_NULL_PTR;
    }
    if (port->tc_pending == NULL || port->ht_pending == NULL || port->remaining == NULL || port->stopped == NULL) {
        return STS_DMA_SAMPLER_ERR_NULL_PTR;
    }
    /* Same rule as the ring: a power of two, so that the capacity divides 2^32. */
    if (capacity < 2U || (capacity & (capacity - 1U)) != 0U) {
        return STS_DMA_SAMPLER_ERR_INVALID;
    }

    sampler->port = port;
    sampler->context = context;
    sampler->capacity = capacity;
    sampler->wraps = 0U;
    sampler->uncertain = false;
    return STS_DMA_SAMPLER_OK;
}

sts_dma_sampler_status_t sts_dma_sampler_reset(sts_dma_sampler_t *sampler) {
    if (sampler == NULL || sampler->port == NULL) {
        return STS_DMA_SAMPLER_ERR_NULL_PTR;
    }

    sampler->wraps = 0U;
    sampler->uncertain = false;
    return STS_DMA_SAMPLER_OK;
}

void sts_dma_sampler_on_half_transfer(sts_dma_sampler_t *sampler) {
    if (sampler == NULL || sampler->port == NULL) {
        return;
    }

    /* Half a lap passed with the last lap still uncounted: a second one may hide behind the flag. */
    if (sampler->port->tc_pending(sampler->context)) {
        sampler->uncertain = true;
    }
}

void sts_dma_sampler_on_transfer_complete(sts_dma_sampler_t *sampler) {
    if (sampler == NULL || sampler->port == NULL) {
        return;
    }

    sampler->wraps = sampler->wraps + 1U;
    /* Half of the next lap has already passed: this event may stand for two laps. */
    if (sampler->port->ht_pending(sampler->context)) {
        sampler->uncertain = true;
    }
}

sts_dma_sampler_status_t sts_dma_sampler_sample(const sts_dma_sampler_t *sampler, uint32_t *produced) {
    if (sampler == NULL || sampler->port == NULL || produced == NULL) {
        return STS_DMA_SAMPLER_ERR_NULL_PTR;
    }

    const sts_dma_sampler_port_t *port = sampler->port;
    sts_dma_sampler_status_t status = STS_DMA_SAMPLER_ERR_UNSTABLE;

    for (uint32_t attempt = 0U; attempt < STS_DMA_SAMPLER_MAX_ATTEMPTS; attempt++) {
        /* The order is the algorithm: see docs/ring-buffer.md before moving a read. */
        const uint32_t wraps_before = sampler->wraps;
        const bool tc_before = port->tc_pending(sampler->context);
        const uint16_t remaining = port->remaining(sampler->context);
        const bool ht = port->ht_pending(sampler->context);
        const bool tc_after = port->tc_pending(sampler->context);
        const uint32_t wraps_after = sampler->wraps;

        if (port->stopped(sampler->context)) {
            return STS_DMA_SAMPLER_ERR_STOPPED;
        }
        if (sampler->uncertain) {
            return STS_DMA_SAMPLER_ERR_UNCERTAIN;
        }
        if (wraps_before != wraps_after || tc_before != tc_after) {
            status = STS_DMA_SAMPLER_ERR_UNSTABLE; /* a lap ended or was counted during the reads */
            continue;
        }
        if (remaining == 0U) {
            status = STS_DMA_SAMPLER_ERR_IN_FLIGHT; /* read between the last byte and the reload */
            continue;
        }
        if (remaining > sampler->capacity) {
            return STS_DMA_SAMPLER_ERR_INVALID;
        }
        if (tc_before && ht) {
            return STS_DMA_SAMPLER_ERR_UNCERTAIN;
        }

        const uint32_t laps = wraps_before + (tc_before ? 1U : 0U);
        *produced = (laps * (uint32_t)sampler->capacity) + ((uint32_t)sampler->capacity - (uint32_t)remaining);
        return STS_DMA_SAMPLER_OK;
    }

    return status;
}
