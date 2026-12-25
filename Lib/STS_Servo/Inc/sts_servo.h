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
#define STS_SAVE_TIMEOUT_MS     500U  /**< Reply timeout of the one write that a servo saves; its memory may take 400 ms */
#define STS_MAX_READ_RETRIES    254U  /**< Largest accepted max_read_retries; larger values are rejected */
#define STS_WRITE_GAP_MS        2U    /**< Clock ticks between a motion write (0x29 to 0x2F) and the next write to that servo */
#define STS_ID_MAP_BYTES        32U   /**< One bit for every ID, 0 to 255 */

/** Clock reads before the wait for the gap gives up with STS_ERR_CLOCK. The clock must advance by
 *  STS_WRITE_GAP_MS within this many reads; a build for a very fast processor can set a larger value. The wait after
 *  a failed save ends too if the clock stands still for this many reads. */
#ifndef STS_CLOCK_MAX_POLLS
#define STS_CLOCK_MAX_POLLS     100000U
#endif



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
 * @brief Millisecond clock: free-running in steps of 1 ms, never set back, wraps from 0xFFFFFFFF to 0. The driver
 *        uses it to keep a gap after motion writes and to wait after a failed save, so it must run whenever a servo
 *        command is sent.
 */
typedef uint32_t (*sts_hal_get_tick_t)(void);

/**
 * @brief STS Shared Bus Handle
 */
struct sts_bus_s {
    void *port_handle;              /**< Opaque pointer to the physical UART hardware */
    sts_hal_transmit_t transmit;    /**< Injected TX function */
    sts_hal_receive_t receive;      /**< Injected RX function */
    sts_hal_get_tick_t get_tick_ms; /**< Injected millisecond clock */
    sts_hal_flush_rx_t flush_rx;    /**< Discards everything received so far; called before read retries and after a bad length. NULL = no-op. */

    uint8_t max_read_retries;       /**< Read and ping retries, 0 to STS_MAX_READ_RETRIES (above that, engine commands return STS_ERR_INVALID_PARAM). The engine never retries a write; verified torque, mode and limit writes re-send once. */

    /* Error counters — never reset automatically; read via snapshot deltas.
     * Analogous to CAN TEC/REC: tolerance without counters is blindness. */
    uint32_t total_transactions; /**< Every read, ping or write that reached the bus; one per call, retries included */
    uint32_t total_retries;      /**< Read and ping attempts after the first (each retry = +1) */
    uint32_t retry_saves;        /**< Reads and pings that failed, then succeeded on a retry */
    uint32_t hard_failures;      /**< Transactions whose final attempt failed (neither OK nor HARDWARE). Pings at free IDs count too: in STS_Bus_Scan, and two in STS_SetID */

    /* Driver state for the gap after a motion write; see STS_Write8. */
    uint32_t motion_write_ms;                    /**< When the last motion write on the bus returned */
    uint8_t  motion_ids[STS_ID_MAP_BYTES];       /**< Bit per ID: a motion write returned at motion_write_ms */
    uint8_t  motion_ids_prev[STS_ID_MAP_BYTES];  /**< Bit per ID: a motion write returned one tick before that */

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
 * @param bus         Bus to initialise; resets every field and ends any gap after a motion write (see STS_Write8).
 * @param port_handle Passed through to the callbacks; may be NULL.
 * @param tx_func     Transmit callback, required.
 * @param rx_func     Receive callback, required.
 * @param get_tick_ms Millisecond clock, required.
 * @return STS_OK, or STS_ERR_NULL_PTR with the bus unchanged if bus or a required function is NULL.
 */
sts_result_t STS_Bus_Init(sts_bus_t *bus, void *port_handle, sts_hal_transmit_t tx_func, sts_hal_receive_t rx_func,
                          sts_hal_get_tick_t get_tick_ms);

/**
 * @brief Initializes a servo handle.
 * @param servo Pointer to the servo handle to initialize.
 * @param bus   Pointer to an initialized bus handle.
 * @param id    The hardware ID of the servo (must be < 254), compared as 32 bits.
 * @return STS_OK on success, 
 * STS_ERR_NULL_PTR if servo/bus are NULL,
 * STS_ERR_INVALID_PARAM if ID is 254 or above, or the bus has no transmit, receive or clock function.
 */
sts_result_t STS_Servo_Init(sts_servo_t *servo, sts_bus_t *bus, uint32_t id);

/**
 * @brief  Safe wrapper for HAL transmission.
 * @note   Sends at once: it neither waits for the gap after a motion write nor starts one; see STS_Write8.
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
* The servo's is_online field is set to STS_ONLINE with STS_OK and STS_ERR_HARDWARE, else to STS_OFFLINE.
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
 * @note  The servo can drop a goal, speed or acceleration write that another write follows within about 1 ms,
 *        although it acknowledges it. A write to a servo therefore waits until STS_WRITE_GAP_MS clock ticks after
 *        that servo's last write to 0x29 to 0x2F. See docs/design-decisions.md.
 * @note  A setting (below 0x28) is used at once and lasts until the next power-up; STS_SaveSetting saves one. With
 *        its lock (0x37) open the servo would save every one, so the driver reads the lock first and closes it if
 *        needed. If that fails, the setting is not sent and the error is returned. A broadcast gets no answer: there
 *        the driver closes the lock every time.
 * @return STS_ERR_INVALID_PARAM, with nothing sent, for a write to the ID (0x05, see STS_SetID) or to the lock.
 *         STS_ERR_CLOCK, with the write not sent, if it had to wait and the millisecond clock did not advance; only a
 *         write of 0 to torque enable (0x28) is then sent anyway.
 */
sts_result_t STS_Write8(sts_servo_t *servo, uint8_t reg_addr, uint8_t value);

/**
 * @brief Writes a word (16-bit) to a specific servo register (Little-Endian).
 * @note  One attempt, never retried; see STS_Write8.
 * @return STS_ERR_INVALID_PARAM, with nothing sent, for a write that covers the ID or the lock (reg_addr 0x04,
 *         0x05, 0x36 or 0x37). STS_ERR_CLOCK as for STS_Write8.
 */
sts_result_t STS_Write16(sts_servo_t *servo, uint8_t reg_addr, uint16_t value);

/**
 * @brief Reads a single byte (8-bit) from a specific servo register.
 * @note  Retried up to bus->max_read_retries times.
 * @return STS_OK, or STS_ERR_HARDWARE if the servo flags a fault: both times value_out has the value that the servo
 *         sent. After any other result it is unchanged. STS_REG_STATUS_ERROR tells which fault it is, as STS_BIT_ERR_
 *         bits. If it is the angle sensor, do not rely on position and speed.
 */
sts_result_t STS_Read8(sts_servo_t *servo, uint8_t reg_addr, uint8_t *value_out);

/**
 * @brief Reads a word (16-bit) from a specific servo register (Little-Endian).
 * @note  Retried up to bus->max_read_retries times.
 * @return As for STS_Read8.
 */
sts_result_t STS_Read16(sts_servo_t *servo, uint8_t reg_addr, uint16_t *value_out);

/**
 * @brief Writes a byte, then reads the register back to confirm it. Never re-sends.
 * @note  The read-back runs even if the write failed, since a failed write may still have been applied. After
 *        STS_ERR_CLOCK there is no read-back: the write was not sent. The same goes for a setting if the servo's lock
 *        cannot be closed; the error is then returned (see STS_Write8).
 * @return STS_OK if the read-back equals value; STS_ERR_HARDWARE if it equals value but the servo flags a
 *         fault in its status byte; STS_ERR_VERIFY if it differs; the read's code if the read-back failed.
 *         STS_ERR_NULL_PTR or STS_ERR_INVALID_PARAM (broadcast handle, the ID or the lock) with nothing sent, and
 *         STS_ERR_CLOCK with the write not sent.
 */
sts_result_t STS_Write8Verified(sts_servo_t *servo, uint8_t reg_addr, uint8_t value);

/**
 * @brief Writes a word, then reads the register back to confirm it. Never re-sends; see STS_Write8Verified.
 */
sts_result_t STS_Write16Verified(sts_servo_t *servo, uint8_t reg_addr, uint16_t value);

/**
 * @brief Saves one setting in the servo, which also uses the value at once (the maximum torque, 0x10, only from the
 *        next power-up on).
 * @warning The servo's memory wears out: never call this in a loop. To use a value until the next power-up, write it
 *          with STS_Write8 or STS_Write16 (the mode with STS_SetOperatingMode).
 * @param servo    Pointer to an initialised servo handle; a broadcast handle is refused.
 * @param reg_addr First register of the setting, 0x07 to 0x27. The driver knows which settings have two bytes. The ID
 *                 is saved by STS_SetID. The baud rate (0x06) is refused: with another one the servo would no longer
 *                 hear this bus.
 * @param value    Compared as 32 bits with what the setting can hold, 255 or 65535, but not with the range that
 *                 makes sense for it.
 * @note  Only the setting written is saved; others that are in use without being saved stay so. A value that is
 *        saved already is not saved again.
 * @note  Torque has to be off. Bring the other motors on the bus to rest too: the call takes up to 45 ms, and up to
 *        about 0.7 s if the servo stops answering (with up to two read retries), and no stop can be sent meanwhile.
 *        Leave the servo's supply on until it returns.
 * @note  The write is sent once. After an error the value may be in use, and saved or not: call again. The driver
 *        always closes the servo's lock again; if it cannot confirm that, the call returns an error even though the
 *        setting is saved.
 * @note  A wrong limit that makes the servo flag a fault: write the right one with STS_Write8, which may return
 *        STS_ERR_HARDWARE, wait a few ms until the fault is gone, then save it.
 * @return STS_OK if the servo acknowledged the save, the value reads back and the lock is closed again.
 *         STS_ERR_TORQUE_ON with nothing written. STS_ERR_HARDWARE if the servo flags a fault: with nothing written if
 *         it did so before the call, but the value may be saved if the fault came up during the call.
 *         STS_ERR_NULL_PTR or STS_ERR_INVALID_PARAM with nothing sent, otherwise the first error.
 */
sts_result_t STS_SaveSetting(sts_servo_t *servo, uint8_t reg_addr, uint32_t value);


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
