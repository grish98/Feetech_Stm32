/**
 ******************************************************************************
 * @file           : sts_servo.h
 * @brief          : STS Service Layer and Hardware Abstraction Definitions
 * @author         : Grisham Balloo
 * @date           : 2026-03-20
 ******************************************************************************
 * @details
 * Defines the Hardware Abstraction Layer and public API for the Feetech STS
 * protocol service layer. Uses an injected-dependency model (function pointers)
 * to remain agnostic of the underlying MCU or UART implementation.
 *
 * Exposes the bus handle, servo handle, HAL typedefs, register access
 * primitives, and the ping service. The internal sts_cmd_t struct is
 * conditionally visible for white-box unit testing via STATIC_TESTABLE.
 *
 * @attention
 * Copyright (c) 2026 Grisham Balloo. All rights reserved.
 ******************************************************************************
 */

#pragma once
#include "sts_protocol.h"
#include <stdint.h>
#include <stddef.h>
#include "sts_registers.h"

#define STS_ONLINE  1
#define STS_OFFLINE 0

#define STS_MAX_TX_BUFFER       128U
#define STS_MAX_RX_BUFFER       128U
#define STS_DEFAULT_TIMEOUT_MS  10U
#define STS_MAX_READ_RETRIES    254U  /**< Largest accepted max_read_retries; larger values are rejected */



/* Forward declaration of the bus for the function pointers */
typedef struct sts_bus_s sts_bus_t;
typedef struct sts_servo_t sts_servo_t;
/* Transport callbacks. Each receives the bus, so a port reaches its state through port_handle.
 * Contract detail: docs/porting.md. */

/**
 * @brief Transport transmit: sends the packet and starts a transaction. The engine clears rx_buf
 *        before every transmit, so a port may start receiving into rx_buf while it transmits.
 */
typedef sts_result_t (*sts_hal_transmit_t)(sts_bus_t *bus, const uint8_t *data, uint16_t len);

/**
 * @brief Transport receive: copies the next len bytes of the current transaction's reply into data,
 *        or fails. Bytes received before the transmit, and the transmitted bytes themselves, are not
 *        part of the reply.
 */
typedef sts_result_t (*sts_hal_receive_t)(sts_bus_t *bus, uint8_t *data, uint16_t len, uint32_t timeout_ms);

/**
 * @brief Transport flush: discards everything received so far.
 */
typedef sts_result_t (*sts_hal_flush_rx_t)(sts_bus_t *bus);

/**
 * @brief STS Shared Bus Handle
 */
struct sts_bus_s {
    void *port_handle;              /**< Opaque pointer to the physical UART hardware */
    sts_hal_transmit_t transmit;    /**< Injected TX function */
    sts_hal_receive_t receive;      /**< Injected RX function */
    sts_hal_flush_rx_t flush_rx;    /**< Discards everything received so far; called before read retries and after a bad length. NULL = no-op. */

    uint8_t max_read_retries;       /**< Read and ping retries, 0 to STS_MAX_READ_RETRIES (above that, engine commands return STS_ERR_INVALID_PARAM). The engine never retries a write; verified torque, mode and limit writes re-send once. */

    /* Error counters — never reset automatically; read via snapshot deltas.
     * Analogous to CAN TEC/REC: tolerance without counters is blindness. */
    uint32_t total_transactions; /**< Every read, ping or write that reached the bus; one per call, retries included */
    uint32_t total_retries;      /**< Read and ping attempts after the first (each retry = +1) */
    uint32_t retry_saves;        /**< Reads and pings that failed, then succeeded on a retry */
    uint32_t hard_failures;      /**< Transactions whose final attempt failed (neither OK nor HARDWARE) */

    uint8_t tx_buf[STS_MAX_TX_BUFFER];
    uint8_t rx_buf[STS_MAX_RX_BUFFER];
};

/**
 * @brief STS Servo Handle
 * Represents a single physical servo on the bus.
 */
typedef struct sts_servo_t {
    sts_bus_t *bus;    /**< Pointer to the bus this servo is connected to */
    uint8_t id;        /**< Unique ID of the servo (0-253) */
    uint8_t is_online; /**< Connection status (STS_ONLINE/STS_OFFLINE) */
} sts_servo_t;

/**
 * @brief Initializes the hardware bus abstraction.
 */
sts_result_t STS_Bus_Init(sts_bus_t *bus, void *port_handle, sts_hal_transmit_t tx_func, sts_hal_receive_t rx_func);

/**
 * @brief Initializes a servo handle.
 * @param servo Pointer to the servo handle to initialize.
 * @param bus   Pointer to an initialized bus handle.
 * @param id    The hardware ID of the servo (must be < 254), compared as 32 bits.
 * @return STS_OK on success, 
 * STS_ERR_NULL_PTR if servo/bus are NULL,
 * STS_ERR_INVALID_PARAM if ID is 254 or above.
 */
sts_result_t STS_Servo_Init(sts_servo_t *servo, sts_bus_t *bus, uint32_t id);

/**
 * @brief  Safe wrapper for HAL transmission.
 * @return STS_ERR_NULL_PTR if function pointer is missing, else HAL result.
 */
sts_result_t STS_Bus_Transmit(sts_bus_t *bus, const uint8_t *data, uint16_t len);

/**
 * @brief  Safe wrapper for HAL reception.
 * @return STS_ERR_NULL_PTR if function pointer is missing, else HAL result.
 */
sts_result_t STS_Bus_Receive(sts_bus_t *bus, uint8_t *data, uint16_t len, uint32_t timeout);

/**
 * @brief  Discards everything the port has received so far; called before a read retry and after a
 *         bad reply length. No-op if the port did not register a flush_rx function.
 * @return STS_ERR_NULL_PTR if bus is NULL, STS_OK if no flush_rx is registered, else the port's result.
 *         The engine ignores the result.
 */
sts_result_t STS_Bus_FlushRx(sts_bus_t *bus);


/**
* @brief Pings the servo to check if it's online.
* @param servo Pointer to the initialized servo handle.
* @return STS_OK if the servo responds correctly, error code otherwise.
* On success, the servo's is_online field is set to STS_ONLINE; on failure, it is set to STS_OFFLINE.
* Retried up to bus->max_read_retries times.
 */
sts_result_t STS_servo_ping(sts_servo_t *servo);

/**
 * @brief Called by STS_Bus_Scan once per ID, after its ping.
 * @param id      The ID just pinged.
 * @param result  That ping's final result, after any read retries.
 * @param ctx     The caller's context pointer, passed through unchanged.
 */
typedef void (*sts_scan_cb_t)(uint8_t id, sts_result_t result, void *ctx);

/**
 * @brief Pings IDs first_id to last_id in order and stops at the first servo that answers.
 * @note  A reply counts when the ping returns STS_OK or STS_ERR_HARDWARE. Each ID gets one
 *        ping, retried up to the bus's max_read_retries; each retry costs an absent ID one
 *        more receive timeout.
 * @param bus      Initialised bus handle.
 * @param first_id First ID to ping (0 to 253).
 * @param last_id  Last ID to ping (first_id to 253). Both IDs are compared as 32 bits.
 * @param on_ping  Optional callback after every ping; NULL for none.
 * @param ctx      Passed to on_ping.
 * @param[out] found_id The answering ID; written only when STS_OK is returned.
 * @return STS_OK if a servo answered; STS_ERR_TIMEOUT if every ping timed out; otherwise the last
 *         non-timeout ping result. STS_ERR_NULL_PTR or STS_ERR_INVALID_PARAM for bad arguments,
 *         with nothing sent.
 */
sts_result_t STS_Bus_Scan(sts_bus_t *bus, uint32_t first_id, uint32_t last_id,
                          sts_scan_cb_t on_ping, void *ctx, uint8_t *found_id);


/* ==========================================================================
 * REGISTER ACCESS PRIMITIVES
 * ========================================================================== */

/**
 * @brief Writes a single byte (8-bit) to a specific servo register.
 * @note  One attempt, never retried. If the command was sent and the call fails, the outcome
 *        is unknown; argument errors send nothing. Read the register back where it matters, or use
 *        STS_Write8Verified.
 * @return STS_ERR_INVALID_PARAM, with nothing sent, for a write to the ID register (0x05) from a broadcast
 *         handle: it would renumber every servo on the bus.
 */
sts_result_t STS_Write8(sts_servo_t *servo, uint8_t reg_addr, uint8_t value);

/**
 * @brief Writes a word (16-bit) to a specific servo register (Little-Endian).
 * @note  One attempt, never retried; see STS_Write8.
 * @return STS_ERR_INVALID_PARAM, with nothing sent, for a broadcast write that covers the ID register
 *         (reg_addr 0x04 or 0x05).
 */
sts_result_t STS_Write16(sts_servo_t *servo, uint8_t reg_addr, uint16_t value);

/**
 * @brief Reads a single byte (8-bit) from a specific servo register.
 * @note  Retried up to bus->max_read_retries times.
 */
sts_result_t STS_Read8(sts_servo_t *servo, uint8_t reg_addr, uint8_t *value_out);

/**
 * @brief Reads a word (16-bit) from a specific servo register (Little-Endian).
 * @note  Retried up to bus->max_read_retries times.
 */
sts_result_t STS_Read16(sts_servo_t *servo, uint8_t reg_addr, uint16_t *value_out);

/**
 * @brief Writes a byte, then reads the register back to confirm it. Never re-sends.
 * @note  The read-back runs even if the write failed, since a failed write may still have been applied.
 * @return STS_OK if the read-back equals value; STS_ERR_HARDWARE if it equals value but the servo flags a
 *         fault in its status byte; STS_ERR_VERIFY if it differs; the read's code if the read-back failed.
 *         STS_ERR_NULL_PTR or STS_ERR_INVALID_PARAM (broadcast handle) with nothing sent.
 */
sts_result_t STS_Write8Verified(sts_servo_t *servo, uint8_t reg_addr, uint8_t value);

/**
 * @brief Writes a word, then reads the register back to confirm it. Never re-sends; see STS_Write8Verified.
 */
sts_result_t STS_Write16Verified(sts_servo_t *servo, uint8_t reg_addr, uint16_t value);


/** @cond INTERNAL */
/**
 * @brief Internal transaction context for the command engine.
 * Exposed in header strictly for unit testing visibility.
 */
typedef struct {
    uint8_t instruction;
    const uint8_t *tx_params;
    uint16_t tx_param_len;
    uint16_t expected_rx_len;
    uint8_t *rx_params_out;
    uint16_t rx_params_size;
    uint16_t *rx_param_len_out;
    uint32_t timeout_ms;
} sts_cmd_t;
/** @endcond */
