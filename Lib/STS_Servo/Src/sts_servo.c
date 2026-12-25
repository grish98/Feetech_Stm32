/**
 ******************************************************************************
 * @file           : sts_servo.c
 * @brief          : STS Service Layer Implementation
 * @author         : Grisham Balloo
 ******************************************************************************
 * @details
 * This module implements the high-level service functions for the Feetech STS
 * protocol. It provides a hardware-agnostic interface for motor control through
 * the following functional areas:
 *
 * - Bus HAL: STS_Bus_Init maps the platform's transmit, receive and clock
 *   functions onto a shared bus handle.
 *
 * - Servo Handle: STS_Servo_Init binds a servo ID to a bus and initialises
 *   online state to offline.
 *
 * - Command Engine: one attempt handles framing, TX, and a two-stage receive.
 *   Stage 1 reads the fixed header to extract the packet length field. Stage 2
 *   reads the remaining payload. If 4 + the length field differs from
 *   cmd->expected_rx_len or exceeds the RX buffer, the attempt fails as
 *   STS_ERR_MALFORMED before Stage 2.
 *   Broadcast IDs and expected_rx_len == 0 skip the receive entirely.
 *   Writes make one attempt (sts_execute_command); reads and ping retry up to
 *   max_read_retries times (sts_execute_read).
 *
 * - Write gap: the servo can drop a goal, speed or acceleration write that
 *   another write follows at once, so after a write to 0x29 to 0x2F the next
 *   write to that servo waits until the clock has advanced by STS_WRITE_GAP_MS.
 *
 * - Ping: STS_servo_ping issues a PING instruction and updates is_online,
 *   distinguishing communication failures from servo hardware errors.
 *
 * - Register Primitives: STS_Write8, STS_Write16, STS_Read8, STS_Read16
 *   provide typed register access built on the command engine.
 *
 * - Settings: a write to a register below 0x28 is preceded by a check that the
 *   servo's lock is closed, so it is never saved. STS_SaveSetting is the only
 *   way to save one.
 *
 * @attention
 * Copyright (c) 2026 Grisham Balloo. All rights reserved.
 ******************************************************************************
 */
#include "sts_servo.h"
#include "sts_protocol.h"
#include "sts_registers.h"
#include "sts_servo_internal.h"
#include <string.h>

#ifdef UNIT_TESTING
    #define STATIC_TESTABLE 
#else
    #define STATIC_TESTABLE static
#endif

sts_result_t STS_Bus_Transmit(sts_bus_t *bus, const uint8_t *data, uint16_t len) {
    if (bus == NULL || bus->transmit == NULL|| data == NULL) {
        return STS_ERR_NULL_PTR;
    }
    if (len == 0U) {
        return STS_OK; 
    }
    
    return bus->transmit(bus, data, len);
}


sts_result_t STS_Bus_Receive(sts_bus_t *bus, uint8_t *data, uint16_t len, uint32_t timeout) {
    if (bus == NULL || bus->receive == NULL|| data == NULL) {
        return STS_ERR_NULL_PTR;
    }
    if (len == 0U) {
        return STS_OK;
    }
    return bus->receive(bus, data, len, timeout);
}

sts_result_t STS_Bus_FlushRx(sts_bus_t *bus) {
    if (bus == NULL) {
        return STS_ERR_NULL_PTR;
    }
    if (bus->flush_rx == NULL) {
        return STS_OK;
    }
    return bus->flush_rx(bus);
}

/* Validates the command and frames it into tx_buf; nothing is sent or counted. */
static sts_result_t sts_prepare(sts_servo_t *servo, const sts_cmd_t *cmd, uint16_t *tx_len) {
    if (servo == NULL || cmd == NULL || servo->bus == NULL) {
        return STS_ERR_NULL_PTR;
    }

    /* max_read_retries + 1 must fit the 8-bit attempt count; 255 would wrap to 0 attempts. */
    if (servo->bus->max_read_retries > STS_MAX_READ_RETRIES) {
        return STS_ERR_INVALID_PARAM;
    }

    if (cmd->tx_param_len > (STS_MAX_TX_BUFFER - STS_MIN_PACKET_SIZE)) {
        return STS_ERR_BUF_TOO_SMALL;
    }

    *tx_len = (uint16_t)STS_MIN_PACKET_SIZE + cmd->tx_param_len;
    (void)memset(servo->bus->tx_buf, 0, STS_MAX_TX_BUFFER);
    return sts_create_packet(servo->id, cmd->instruction, cmd->tx_params,
                             cmd->tx_param_len, servo->bus->tx_buf, STS_MAX_TX_BUFFER);
}

/* One attempt: transmit the framed packet, then the two-stage receive and parse. Counts nothing. */
static sts_result_t sts_attempt(sts_servo_t *servo, const sts_cmd_t *cmd, uint16_t tx_len) {
    static uint8_t trash_bin[STS_MAX_RX_BUFFER];
    static uint16_t dummy_len;
    uint8_t *rx_buf = servo->bus->rx_buf;

    /* Before the transmit: a port may start receiving into rx_buf while it transmits. */
    (void)memset(rx_buf, 0, STS_MAX_RX_BUFFER);

    sts_result_t res = STS_Bus_Transmit(servo->bus, servo->bus->tx_buf, tx_len);
    if (res != STS_OK) return res;

    if (servo->id >= STS_ID_BROADCAST_SYNC || cmd->expected_rx_len == 0U) {
        return STS_OK;
    }

    res = STS_Bus_Receive(servo->bus, rx_buf, STS_PKT_FIXED_TOTAL, cmd->timeout_ms);
    if (res != STS_OK) return res;

    uint8_t  packet_len_field    = rx_buf[STS_IDX_LENGTH];
    uint16_t total_expected_size = (uint16_t)STS_PKT_FIXED_TOTAL + (uint16_t)packet_len_field;

    /* Too long for rx_buf is malformed, like any unexpected length. */
    if (total_expected_size > STS_MAX_RX_BUFFER || total_expected_size != cmd->expected_rx_len) {
        STS_Bus_FlushRx(servo->bus);
        return STS_ERR_MALFORMED;
    }

    res = STS_Bus_Receive(servo->bus, &rx_buf[STS_PKT_FIXED_TOTAL],
                          (uint16_t)packet_len_field, cmd->timeout_ms);
    if (res != STS_OK) return res;

    uint8_t  *safe_out  = (cmd->rx_params_out    != NULL) ? cmd->rx_params_out    : trash_bin;
    uint16_t  safe_size = (cmd->rx_params_out    != NULL) ? cmd->rx_params_size   : (uint16_t)sizeof(trash_bin);
    uint16_t *safe_len  = (cmd->rx_param_len_out != NULL) ? cmd->rx_param_len_out : &dummy_len;

    return sts_parse_response(servo->id, rx_buf, total_expected_size, safe_out, safe_size, safe_len);
}

/* --- Gap after a motion write; measurements in docs/design-decisions.md --- */

/* The value the command writes to reg, or -1 if it does not write reg. tx_params is the address, then the data. */
static int32_t sts_written_value(const sts_cmd_t *cmd, uint8_t reg) {
    if (cmd->instruction != STS_INST_WRITE || cmd->tx_param_len < STS_WRITE8_PARAM_LEN || reg < cmd->tx_params[0]) {
        return -1;
    }
    uint32_t index = 1U + (uint32_t)reg - cmd->tx_params[0];
    return (index < cmd->tx_param_len) ? (int32_t)cmd->tx_params[index] : -1;
}

static uint8_t sts_is_motion_write(const sts_cmd_t *cmd) {
    for (uint8_t reg = STS_REG_MOTION_FIRST; reg <= STS_REG_MOTION_LAST; reg++) {
        if (sts_written_value(cmd, reg) >= 0) {
            return 1U;
        }
    }
    return 0U;
}

/* When a motion write returns, only gaps started in the same tick or the one before are still open: two maps. */
_Static_assert(STS_WRITE_GAP_MS == 2U, "motion_ids and motion_ids_prev cover a gap of 2 ticks");

static uint8_t sts_has_id(const uint8_t *ids, uint8_t id) {
    return (uint8_t)((ids[id / 8U] >> (id % 8U)) & 1U);
}

static void sts_add_id(uint8_t *ids, uint8_t id) {
    ids[id / 8U] |= (uint8_t)(1U << (id % 8U));
}

static sts_result_t sts_wait_gap(const sts_servo_t *servo) {
    const sts_bus_t *bus = servo->bus;
    uint32_t start_ms = bus->motion_write_ms;
    if (sts_has_id(bus->motion_ids, servo->id) == 0U) {
        if (sts_has_id(bus->motion_ids_prev, servo->id) == 0U) {
            return STS_OK;
        }
        start_ms--;
    }
    if (bus->get_tick_ms == NULL) {
        return STS_ERR_CLOCK;
    }
    for (uint32_t polls = 0U; polls < STS_CLOCK_MAX_POLLS; polls++) {
        if ((uint32_t)(bus->get_tick_ms() - start_ms) >= STS_WRITE_GAP_MS) {
            return STS_OK;
        }
    }
    return STS_ERR_CLOCK;
}

/* Starts the gap, whatever the write returned: a write without a reply may still have arrived. */
static void sts_start_gap(const sts_servo_t *servo) {
    sts_bus_t *bus = servo->bus;
    uint32_t now = (bus->get_tick_ms != NULL) ? bus->get_tick_ms() : bus->motion_write_ms;
    uint32_t ticks = now - bus->motion_write_ms;
    if (ticks != 0U) {
        /* One tick later, these IDs become the previous ones. After more ticks, no earlier gap is still open. */
        if (ticks == 1U) {
            (void)memcpy(bus->motion_ids_prev, bus->motion_ids, sizeof(bus->motion_ids_prev));
        } else {
            (void)memset(bus->motion_ids_prev, 0, sizeof(bus->motion_ids_prev));
        }
        (void)memset(bus->motion_ids, 0, sizeof(bus->motion_ids));
    }
    bus->motion_write_ms = now;
    if (servo->id < STS_ID_BROADCAST_SYNC) {
        sts_add_id(bus->motion_ids, servo->id);
        sts_add_id(bus->motion_ids, STS_ID_BROADCAST_SYNC);   /* A broadcast reaches this servo too, so it has to wait */
    } else {
        (void)memset(bus->motion_ids, 0xFF, sizeof(bus->motion_ids));
    }
}

/**
 * @brief  Single-attempt transaction path, used by every write.
 *
 * @details
 * Frames and transmits a command packet once, then performs a two-stage receive:
 * Stage 1 reads the fixed header to extract the packet length field.
 * Stage 2 reads the remaining payload. If 4 + the length field differs from
 * cmd->expected_rx_len or exceeds the RX buffer, the attempt is
 * STS_ERR_MALFORMED and the RX buffer is flushed. Skips RX entirely on broadcast
 * IDs or expected_rx_len == 0. Never retries. If the command was sent and the
 * call fails, the outcome is unknown; argument errors send nothing. Read-back
 * advice: see sts_servo_cmd.h.
 * Waits first if the servo is still inside the gap after a motion write. If the
 * clock does not advance, the write is not sent and STS_ERR_CLOCK is returned;
 * only a write of 0 to torque enable is sent anyway.
 *
 * @note Not thread-safe. For RTOS support, hold a per-bus mutex around each whole driver call, not in this function:
 *       see docs/porting.md.
 *
 * @param  servo  Pointer to an initialised servo handle.
 * @param  cmd    Pointer to the command configuration struct.
 *
 * @return STS_OK or specific error code
 */
STATIC_TESTABLE sts_result_t sts_execute_command(sts_servo_t *servo, const sts_cmd_t *cmd) {
    uint16_t tx_len = 0U;
    sts_result_t res = sts_prepare(servo, cmd, &tx_len);
    if (res != STS_OK) return res;

    res = sts_wait_gap(servo);
    if (res != STS_OK && sts_written_value(cmd, STS_REG_TORQUE_ENABLE) != (int32_t)STS_TORQUE_DISABLE) {
        return res;
    }

    servo->bus->total_transactions++;
    res = sts_attempt(servo, cmd, tx_len);
    if (sts_is_motion_write(cmd) != 0U) {
        sts_start_gap(servo);
    }

    if (res != STS_OK && res != STS_ERR_HARDWARE) {
        servo->bus->hard_failures++;
    }
    return res;
}

/* A caller error repeats on every attempt, so it ends the retries. */
static uint8_t sts_is_caller_error(sts_result_t res) {
    return (res == STS_ERR_BUF_TOO_SMALL || res == STS_ERR_INVALID_PARAM || res == STS_ERR_NULL_PTR) ? 1U : 0U;
}

/**
 * @brief  Transaction path for reads and ping: up to max_read_retries + 1 attempts.
 *
 * @details
 * Each attempt after the first flushes the RX buffer and resends the same packet.
 * Stops at STS_OK, STS_ERR_HARDWARE or a caller error; returns the last attempt's code.
 *
 * @note Not thread-safe. For RTOS support, see sts_execute_command.
 *
 * @param  servo  Pointer to an initialised servo handle.
 * @param  cmd    Pointer to the command configuration struct.
 *
 * @return STS_OK or specific error code
 */
STATIC_TESTABLE sts_result_t sts_execute_read(sts_servo_t *servo, const sts_cmd_t *cmd) {
    uint16_t tx_len = 0U;
    sts_result_t res = sts_prepare(servo, cmd, &tx_len);
    if (res != STS_OK) return res;

    servo->bus->total_transactions++;
    uint8_t max_attempts = servo->bus->max_read_retries + 1U;

    for (uint8_t attempt = 0U; attempt < max_attempts; attempt++) {
        if (attempt > 0U) {
            servo->bus->total_retries++;
            STS_Bus_FlushRx(servo->bus);
        }

        res = sts_attempt(servo, cmd, tx_len);

        /* Hardware error is a definitive servo response — do not retry. */
        if (res == STS_OK || res == STS_ERR_HARDWARE || sts_is_caller_error(res) != 0U) {
            if (res == STS_OK && attempt > 0U) {
                servo->bus->retry_saves++;
            }
            break;
        }
    }

    if (res != STS_OK && res != STS_ERR_HARDWARE) {
        servo->bus->hard_failures++;
    }
    return res;
}

sts_result_t STS_Bus_Init(sts_bus_t *bus, void *port_handle, sts_hal_transmit_t tx_func, sts_hal_receive_t rx_func,
                          sts_hal_get_tick_t get_tick_ms) {
    if (bus == NULL || tx_func == NULL || rx_func == NULL || get_tick_ms == NULL) {
        return STS_ERR_NULL_PTR;
    }
    memset(bus, 0, sizeof(sts_bus_t));

    bus->port_handle = port_handle;
    bus->transmit = tx_func;
    bus->receive = rx_func;
    bus->get_tick_ms = get_tick_ms;

    return STS_OK;
}

sts_result_t STS_Servo_Init(sts_servo_t *servo, sts_bus_t *bus, uint32_t id) {
    if (servo == NULL || bus == NULL) {
        return STS_ERR_NULL_PTR;
    }

    if (bus->transmit == NULL || bus->receive == NULL || bus->get_tick_ms == NULL) {
    return STS_ERR_INVALID_PARAM;
    }

    if (id >= STS_MAX_ID ) {
        return STS_ERR_INVALID_PARAM;
    }

    servo->bus = bus;
    servo->id = (uint8_t)id;
    servo->is_online = STS_OFFLINE;

    return STS_OK;
}

sts_result_t STS_servo_ping(sts_servo_t *servo) {
    if (servo == NULL) {
        return STS_ERR_NULL_PTR;
    }

    if (servo->id == STS_ID_BROADCAST_SYNC || servo->id == STS_ID_BROADCAST_ASYNC) {
        return STS_ERR_INVALID_PARAM; 
    }

    sts_cmd_t cmd = {
        .instruction      = STS_INST_PING,
        .tx_params        = NULL,
        .tx_param_len     = 0U,
        .expected_rx_len  = STS_ACK_BASE_LEN, 
        .rx_params_out    = NULL,
        .rx_params_size   = 0U,
        .rx_param_len_out = NULL,
        .timeout_ms      = STS_DEFAULT_TIMEOUT_MS
    };

    sts_result_t res = sts_execute_read(servo, &cmd);

 if (res == STS_OK || res == STS_ERR_HARDWARE){ 
        servo->is_online = STS_ONLINE;
    } else {
        servo->is_online = STS_OFFLINE;
    }
    return res;
}

sts_result_t STS_Bus_Scan(sts_bus_t *bus, uint32_t first_id, uint32_t last_id,
                          sts_scan_cb_t on_ping, void *ctx, uint8_t *found_id) {
    if (bus == NULL || found_id == NULL) {
        return STS_ERR_NULL_PTR;
    }
    if (bus->transmit == NULL || bus->receive == NULL || bus->get_tick_ms == NULL ||
        first_id > last_id || last_id >= STS_MAX_ID) {
        return STS_ERR_INVALID_PARAM;
    }

    sts_result_t  miss = STS_ERR_TIMEOUT;
    sts_servo_t   probe;

    /* uint16_t so the loop cannot wrap at the top of the ID range. */
    for (uint16_t id = (uint16_t)first_id; id <= last_id; id++) {
        (void)STS_Servo_Init(&probe, bus, (uint8_t)id);

        sts_result_t res = STS_servo_ping(&probe);
        if (on_ping != NULL) {
            on_ping((uint8_t)id, res, ctx);
        }

        if (res == STS_OK || res == STS_ERR_HARDWARE) {
            *found_id = (uint8_t)id;
            return STS_OK;
        }
        if (res != STS_ERR_TIMEOUT) {
            miss = res;
        }
    }
    return miss;
}

/* ==========================================================================
 * REGISTER ACCESS PRIMITIVES
 * ========================================================================== */

sts_result_t sts_write_register(sts_servo_t *servo, uint8_t reg_addr, uint16_t value, uint8_t len, uint32_t timeout_ms) {
    const uint8_t params[STS_WRITE16_PARAM_LEN] = {reg_addr, (uint8_t)(value & 0xFFU), (uint8_t)(value >> 8U)};

    sts_cmd_t cmd = {
        .instruction      = STS_INST_WRITE,
        .tx_params        = params,
        .tx_param_len     = (uint16_t)(STS_REG_ADDR_LEN + len),
        .expected_rx_len  = STS_ACK_BASE_LEN,
        .rx_params_out    = NULL,
        .rx_params_size   = 0U,
        .rx_param_len_out = NULL,
        .timeout_ms      = timeout_ms
    };

    return sts_execute_command(servo, &cmd);
}

/* Writes the lock and reads it back. A fault flag does not hide its state. */
static sts_result_t sts_write_lock(sts_servo_t *servo, uint8_t state) {
    sts_result_t res = sts_write_register(servo, STS_REG_SETTINGS_LOCK, state, STS_DATA_LEN_8BIT, STS_DEFAULT_TIMEOUT_MS);
    if (res == STS_ERR_CLOCK) {
        return res;
    }
    uint8_t lock = 0xFFU;   /* no valid state */
    res = sts_read8_any_status(servo, STS_REG_SETTINGS_LOCK, &lock);
    if (res != STS_OK) {
        return res;
    }
    return (lock == state) ? STS_OK : STS_ERR_VERIFY;
}

sts_result_t sts_close_lock(sts_servo_t *servo) {
    if (servo->id >= STS_ID_BROADCAST_SYNC) {   /* Nobody answers, so it is always closed */
        return sts_write_register(servo, STS_REG_SETTINGS_LOCK, STS_LOCK_CLOSED, STS_DATA_LEN_8BIT, STS_DEFAULT_TIMEOUT_MS);
    }
    uint8_t lock = STS_LOCK_OPEN;
    sts_result_t res = sts_read8_any_status(servo, STS_REG_SETTINGS_LOCK, &lock);
    if (res != STS_OK || lock == STS_LOCK_CLOSED) {
        return res;
    }
    return sts_write_lock(servo, STS_LOCK_CLOSED);
}

static uint8_t sts_reaches(uint8_t reg_addr, uint8_t len, uint8_t target) {
    return (reg_addr <= target && (uint32_t)reg_addr + len > target) ? 1U : 0U;
}

/* Before a write of the caller's. The ID and the lock have their own functions, and a setting needs the lock closed: with
 * the lock open the servo would save it, which takes longer than the reply may and wears its memory. */
static sts_result_t sts_check_write(sts_servo_t *servo, uint8_t reg_addr, uint8_t len) {
    if (servo == NULL) {
        return STS_ERR_NULL_PTR;
    }
    if (sts_reaches(reg_addr, len, STS_REG_ID) != 0U || sts_reaches(reg_addr, len, STS_REG_SETTINGS_LOCK) != 0U) {
        return STS_ERR_INVALID_PARAM;
    }
    return (reg_addr <= STS_REG_SETTINGS_LAST) ? sts_close_lock(servo) : STS_OK;
}

sts_result_t STS_Write8(sts_servo_t *servo, uint8_t reg_addr, uint8_t value) {
    sts_result_t res = sts_check_write(servo, reg_addr, STS_DATA_LEN_8BIT);
    if (res != STS_OK) {
        return res;
    }
    return sts_write_register(servo, reg_addr, value, STS_DATA_LEN_8BIT, STS_DEFAULT_TIMEOUT_MS);
}

sts_result_t STS_Write16(sts_servo_t *servo, uint8_t reg_addr, uint16_t value) {
    sts_result_t res = sts_check_write(servo, reg_addr, STS_DATA_LEN_16BIT);
    if (res != STS_OK) {
        return res;
    }
    return sts_write_register(servo, reg_addr, value, STS_DATA_LEN_16BIT, STS_DEFAULT_TIMEOUT_MS);
}

sts_result_t STS_Read8(sts_servo_t *servo, uint8_t reg_addr, uint8_t *value_out) {
    if (servo == NULL || value_out == NULL) {
        return STS_ERR_NULL_PTR;
    }
    if (servo->id == STS_ID_BROADCAST_SYNC || servo->id == STS_ID_BROADCAST_ASYNC) {
        return STS_ERR_INVALID_PARAM; 
    }

    uint8_t params[STS_READ_CMD_PARAM_LEN]  = {reg_addr, STS_DATA_LEN_8BIT};
    uint8_t rx_data[STS_DATA_LEN_8BIT]    = {0};
    uint16_t rx_len                         = 0U;

    sts_cmd_t cmd = {
        .instruction      = STS_INST_READ,
        .tx_params        = params,
        .tx_param_len     = STS_READ_CMD_PARAM_LEN,
        .expected_rx_len  = STS_ACK_BASE_LEN + STS_DATA_LEN_8BIT,
        .rx_params_out    = rx_data,
        .rx_params_size   = STS_DATA_LEN_8BIT,
        .rx_param_len_out = &rx_len,
        .timeout_ms      = STS_DEFAULT_TIMEOUT_MS
    };

    sts_result_t res = sts_execute_read(servo, &cmd);
    
    if (res == STS_OK && rx_len == STS_DATA_LEN_8BIT) {
        *value_out = rx_data[0];
    }
    return res;
}

sts_result_t STS_Read16(sts_servo_t *servo, uint8_t reg_addr, uint16_t *value_out) {
    if (servo == NULL || value_out == NULL) {
        return STS_ERR_NULL_PTR;
    }
    if (servo->id == STS_ID_BROADCAST_SYNC || servo->id == STS_ID_BROADCAST_ASYNC) {
        return STS_ERR_INVALID_PARAM;
    }

    uint8_t params[STS_READ_CMD_PARAM_LEN]  = {reg_addr, STS_DATA_LEN_16BIT};
    uint8_t rx_data[STS_DATA_LEN_16BIT]   = {0};
    uint16_t rx_len                         = 0U;

    sts_cmd_t cmd = {
        .instruction      = STS_INST_READ,
        .tx_params        = params,
        .tx_param_len     = STS_READ_CMD_PARAM_LEN,
        .expected_rx_len  = STS_ACK_BASE_LEN + STS_DATA_LEN_16BIT, 
        .rx_params_out    = rx_data,
        .rx_params_size   = STS_DATA_LEN_16BIT,
        .rx_param_len_out = &rx_len,
        .timeout_ms      = STS_DEFAULT_TIMEOUT_MS
    };

    sts_result_t res = sts_execute_read(servo, &cmd);
    
    if (res == STS_OK && rx_len == STS_DATA_LEN_16BIT) {
        *value_out = (uint16_t)(rx_data[0] | (rx_data[1] << 8U)); 
    }
    return res;
}

sts_result_t sts_write_move(sts_servo_t *servo, uint8_t acceleration, uint16_t goal, uint16_t speed_limit) {
    uint8_t params[] = {
        STS_REG_ACCELERATION, acceleration,
        (uint8_t)(goal & 0xFFU), (uint8_t)(goal >> 8U),
        0U, 0U,   /* goal time */
        (uint8_t)(speed_limit & 0xFFU), (uint8_t)(speed_limit >> 8U)
    };

    sts_cmd_t cmd = {
        .instruction      = STS_INST_WRITE,
        .tx_params        = params,
        .tx_param_len     = (uint16_t)sizeof(params),
        .expected_rx_len  = STS_ACK_BASE_LEN,
        .rx_params_out    = NULL,
        .rx_params_size   = 0U,
        .rx_param_len_out = NULL,
        .timeout_ms      = STS_DEFAULT_TIMEOUT_MS
    };

    return sts_execute_command(servo, &cmd);
}

/* ==========================================================================
 * VERIFIED WRITES
 * ========================================================================== */

/* After a read returned STS_ERR_HARDWARE: take the value from the reply in rx_buf if it is the complete,
 * valid reply from this servo (the fault flag is set, but the checksum passed). */
static uint8_t sts_faulted_reply_value(const sts_servo_t *servo, uint16_t data_len, uint16_t *value_out) {
    const uint8_t *rx = servo->bus->rx_buf;
    uint16_t total = (uint16_t)(STS_MIN_PACKET_SIZE + data_len);
    uint8_t cs = 0U;
    if (rx[STS_IDX_HEADER_1] != STS_HEADER || rx[STS_IDX_HEADER_2] != STS_HEADER || rx[STS_IDX_ID] != servo->id ||
        rx[STS_IDX_LENGTH] != (uint8_t)(data_len + 2U) || rx[STS_IDX_STATUS] == STS_HARDWARE_OK ||
        sts_calculate_checksum(rx, total, &cs) != STS_OK || cs != rx[total - 1U]) {
        return 0U;
    }
    uint16_t value = rx[STS_IDX_PARAM_START];
    if (data_len != STS_DATA_LEN_8BIT) {
        value = (uint16_t)(value | ((uint16_t)rx[STS_IDX_PARAM_START + 1U] << 8U));
    }
    *value_out = value;
    return 1U;
}

sts_result_t sts_read8_any_status(sts_servo_t *servo, uint8_t reg_addr, uint8_t *value_out) {
    sts_result_t res = STS_Read8(servo, reg_addr, value_out);
    if (res != STS_ERR_HARDWARE) {
        return res;
    }
    uint16_t value = 0U;
    if (sts_faulted_reply_value(servo, STS_DATA_LEN_8BIT, &value) == 0U) {
        return STS_ERR_MALFORMED;
    }
    *value_out = (uint8_t)value;
    return STS_OK;
}

/* Read-back outcome: STS_OK match, STS_ERR_HARDWARE match from a servo flagging a fault, STS_ERR_VERIFY mismatch. */
static sts_result_t sts_compare_read_back(const sts_servo_t *servo, sts_result_t res, uint16_t data_len,
                                          uint16_t read_back, uint16_t expected) {
    if (res == STS_ERR_HARDWARE) {
        uint16_t faulted = 0U;
        if (sts_faulted_reply_value(servo, data_len, &faulted) == 0U) {
            return STS_ERR_VERIFY;
        }
        return (faulted == expected) ? STS_ERR_HARDWARE : STS_ERR_VERIFY;
    }
    if (res != STS_OK) {
        return res;
    }
    return (read_back == expected) ? STS_OK : STS_ERR_VERIFY;
}

sts_result_t STS_Write8Verified(sts_servo_t *servo, uint8_t reg_addr, uint8_t value) {
    if (servo == NULL) {
        return STS_ERR_NULL_PTR;
    }
    if (servo->id >= STS_ID_BROADCAST_SYNC) {
        return STS_ERR_INVALID_PARAM;
    }

    sts_result_t res = sts_check_write(servo, reg_addr, STS_DATA_LEN_8BIT);
    if (res != STS_OK) {
        return res;
    }

    /* A failed write is not final: a lost acknowledgement may hide a write that took effect. A write that was
     * never sent is. */
    res = sts_write_register(servo, reg_addr, value, STS_DATA_LEN_8BIT, STS_DEFAULT_TIMEOUT_MS);
    if (res == STS_ERR_CLOCK) {
        return res;
    }

    uint8_t read_back = 0U;
    res = STS_Read8(servo, reg_addr, &read_back);
    return sts_compare_read_back(servo, res, STS_DATA_LEN_8BIT, read_back, value);
}

sts_result_t STS_Write16Verified(sts_servo_t *servo, uint8_t reg_addr, uint16_t value) {
    if (servo == NULL) {
        return STS_ERR_NULL_PTR;
    }
    if (servo->id >= STS_ID_BROADCAST_SYNC) {
        return STS_ERR_INVALID_PARAM;
    }

    sts_result_t res = sts_check_write(servo, reg_addr, STS_DATA_LEN_16BIT);
    if (res != STS_OK) {
        return res;
    }

    res = sts_write_register(servo, reg_addr, value, STS_DATA_LEN_16BIT, STS_DEFAULT_TIMEOUT_MS);
    if (res == STS_ERR_CLOCK) {
        return res;
    }

    uint16_t read_back = 0U;
    res = STS_Read16(servo, reg_addr, &read_back);
    return sts_compare_read_back(servo, res, STS_DATA_LEN_16BIT, read_back, value);
}

/* ==========================================================================
 * SAVING A SETTING
 * ========================================================================== */

#define STS_LOCK_CLOSE_TRIES 3U   /**< After a save, so that the lock is not left open */

sts_result_t sts_check_torque_off(sts_servo_t *servo) {
    uint8_t torque = STS_TORQUE_ENABLE;
    sts_result_t res = STS_Read8(servo, STS_REG_TORQUE_ENABLE, &torque);
    if (res != STS_OK) {
        return res;
    }
    return (torque == STS_TORQUE_DISABLE) ? STS_OK : STS_ERR_TORQUE_ON;
}

/* A servo that is still saving answers late, and that answer would pass for the answer to the next command. A clock that
 * stands still ends the wait. */
static void sts_wait_until_saved(const sts_bus_t *bus, uint32_t start_ms) {
    uint32_t elapsed = 0U;
    uint32_t polls   = 0U;   /* since the clock last advanced */
    while (elapsed <= STS_SAVE_TIMEOUT_MS && polls < STS_CLOCK_MAX_POLLS) {
        uint32_t now = bus->get_tick_ms() - start_ms;
        polls   = (now == elapsed) ? polls + 1U : 0U;
        elapsed = now;
    }
}

/* The write that the servo saves, with the lock open. */
static sts_result_t sts_write_and_save(sts_servo_t *servo, uint8_t reg_addr, uint16_t value, uint8_t len) {
    uint32_t start_ms = servo->bus->get_tick_ms();
    sts_result_t res = sts_write_register(servo, reg_addr, value, len, STS_SAVE_TIMEOUT_MS);
    if (res != STS_OK) {
        if (res != STS_ERR_HARDWARE) {   /* A flagged answer has come, so the servo is done */
            sts_wait_until_saved(servo->bus, start_ms);
        }
        return res;
    }

    uint16_t read_back = 0U;
    if (len == STS_DATA_LEN_8BIT) {
        uint8_t low = 0U;
        res = STS_Read8(servo, reg_addr, &low);
        read_back = low;
    } else {
        res = STS_Read16(servo, reg_addr, &read_back);
    }
    return (res == STS_OK && read_back != value) ? STS_ERR_VERIFY : res;
}

sts_result_t sts_save(sts_servo_t *servo, uint8_t reg_addr, uint16_t value, uint8_t len) {
    sts_result_t res = sts_check_torque_off(servo);
    if (res != STS_OK) {
        return res;
    }
    if (servo->bus->get_tick_ms == NULL) {
        return STS_ERR_CLOCK;
    }

    res = sts_write_lock(servo, STS_LOCK_OPEN);
    if (res == STS_OK) {
        res = sts_write_and_save(servo, reg_addr, value, len);
    }

    /* Also after an error: the servo may have opened the lock all the same. */
    sts_result_t closed = STS_ERR_VERIFY;
    for (uint32_t n = 0U; n < STS_LOCK_CLOSE_TRIES && closed != STS_OK; n++) {
        closed = sts_write_lock(servo, STS_LOCK_CLOSED);
    }
    return (res != STS_OK) ? res : closed;
}

/* Bytes of the setting at reg_addr, or 0 if STS_SaveSetting does not save it. */
static uint8_t sts_setting_len(uint8_t reg_addr) {
    static const uint8_t two_bytes[] = {STS_REG_MIN_ANGLE_LIMIT, STS_REG_MAX_ANGLE_LIMIT, STS_REG_MAX_TORQUE_LIMIT,
                                        STS_REG_PROTECT_CURRENT, STS_REG_OFF_OFFSET};
    /* The ID has STS_SetID. With another baud rate the servo would no longer hear this bus. */
    if (reg_addr <= STS_REG_BAUDRATE || reg_addr > STS_REG_SETTINGS_LAST) {
        return 0U;
    }
    for (uint32_t i = 0U; i < sizeof(two_bytes); i++) {
        if (reg_addr == two_bytes[i]) {
            return STS_DATA_LEN_16BIT;
        }
        if (reg_addr == two_bytes[i] + 1U) {
            return 0U;
        }
    }
    return STS_DATA_LEN_8BIT;
}

sts_result_t STS_SaveSetting(sts_servo_t *servo, uint8_t reg_addr, uint32_t value) {
    if (servo == NULL) {
        return STS_ERR_NULL_PTR;
    }
    uint8_t len = sts_setting_len(reg_addr);
    if (len == 0U || value > ((len == STS_DATA_LEN_8BIT) ? 0xFFU : 0xFFFFU)) {
        return STS_ERR_INVALID_PARAM;
    }
    return sts_save(servo, reg_addr, (uint16_t)value, len);
}