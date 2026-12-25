/**
 ******************************************************************************
 * @file           : test_sts_servo.c
 * @brief          : Unit tests for the STS Service and Bus Layers
 * @author         : Grisham Balloo
 ******************************************************************************
 * @details
 * This test suite provides verification for the Feetech STS Service Layer,
 * Command API, and Bus HAL. It utilises the Unity Test Framework to
 * validate the following functional areas:
 *
 * 1. Bus Initialisation: Validation of HAL function pointer mapping,
 * deterministic memory overwrite, and null-pointer guards.
 *
 * 2. Servo Handle Initialisation: Verification of ID boundary enforcement,
 * state reset guarantees, and multi-bus linkage.
 *
 * 3. Read/Write Primitives: Happy-path coverage for base registers.
 *
 * 4. Engine Robustness: Stress-testing sts_execute_command against null guards,
 * timeout, ID mismatch, checksum corruption, and buffer overflow.
 *
 * 5. Ping Service: Online/offline state management and hardware error tolerance.
 *
 * 6. Kinematics & Motion Control: Exhaustive boundary testing for Position,
 * Speed, Acceleration, PWM, and Step commands.
 *
 * 7. Telemetry & Feedback: Validation of load, voltage, temperature, and
 * moving status polling, including timeout state preservation.
 *
 * 8. Settings & ID: No write saves a setting unless it is asked to, and saving
 * one or changing the ID survives a fault at any packet.
 *
 * @see Lib/STS_Servo/Inc/sts_servo.h for the target API documentation.
 *
 * @attention
 * Copyright (c) 2026 Grisham Balloo. All rights reserved.
 ******************************************************************************
 */

#include "unity.h"
#include "sts_servo.h"
#include "sts_protocol.h"
#include "sts_registers.h"
#include "test_sts_utils.h"
#include "sts_servo_cmd.h"
#include "sts_servo_internal.h"
#include <string.h>
#include <stddef.h>
#include <stdio.h>

/* ==========================================================================
 * TEST ENVIRONMENT & BUFFER LIMITS
 * ========================================================================== */
#define TEST_MAX_TX_BUFFER          128U
#define TEST_MAX_RX_BUFFER          128U
#define TEST_TIMEOUT_MS             10U
#define TEST_TIMEOUT_LONG_MS        100U

#define TEST_BUFFER_SIZE_SMALL      2U
#define TEST_BUFFER_SIZE_MED        4U
#define TEST_BUFFER_SIZE_LARGE      5U

/* ==========================================================================
 * MOCK HARDWARE & IDENTITY CONFIGURATIONS
 * ========================================================================== */
#define MOCK_PORT_HANDLE_A          ((void*)0x1111U)
#define MOCK_PORT_HANDLE_B          ((void*)0x2222U)
#define MOCK_GARBAGE_PTR_A          ((void*)0xDEADBEEFU)
#define MOCK_GARBAGE_PTR_B          (sts_hal_transmit_t)0xBAD0F00DU
#define MOCK_GARBAGE_PTR_C          (sts_hal_receive_t)0xCAFEBABEU

#define TEST_MIN_ID                 0U
#define TEST_VALID_ID               10U
#define TEST_ALT_ID                 20U
#define TEST_MAX_ID                 253U

/* ==========================================================================
 * PROTOCOL SIZING & EXPECTED LENGTHS
 * ========================================================================== */
#define PAYLOAD_LEN_NONE            0U
#define PAYLOAD_LEN_1_BYTE          1U
#define PAYLOAD_LEN_2_BYTES         2U

/* Expected RX Lengths = STS Base ACK (6 bytes) + Data Payload Length */
#define EXPECTED_WRITE_ACK_LEN      (6U + PAYLOAD_LEN_NONE)    /* 6U */
#define EXPECTED_READ8_ACK_LEN      (6U + PAYLOAD_LEN_1_BYTE)  /* 7U */
#define EXPECTED_READ16_ACK_LEN     (6U + PAYLOAD_LEN_2_BYTES) /* 8U */

/* ==========================================================================
 * RAW BYTE & REGISTER TEST VALUES
 * ========================================================================== */
#define HW_STATUS_OK                0x00U

#define TEST_DATA_BYTE              0xAAU
#define TEST_ALT_DATA_BYTE          0x55U
#define TEST_DUMMY_BYTE_FF          0xFFU
#define TEST_DATA_LEN               1U

#define TEST_VAL_8BIT               0x7FU
#define TEST_VAL_16BIT              0x1234U
#define TEST_VAL_16BIT_LOW          0x34U  /* Little-endian lower byte */
#define TEST_VAL_16BIT_HIGH         0x12U  /* Little-endian upper byte */

#define EXACTLY_ONE_CALL            1U
#define RESET_CALL_COUNT            0U

/* ==========================================================================
 * KINEMATIC TARGET BOUNDARIES & INTENTS
 * ========================================================================== */
#define TARGET_ZERO                 0

/* --- PWM Mode --- */
#define TARGET_VALID_PWM_CCW        500

/* --- Step Mode --- */
#define TARGET_VALID_STEP_CCW       25000

/* --- Speed limit and ramp of the test moves --- */
#define MOVE_LIMIT                  0x04D2U   /* 1234 steps/s */
#define MOVE_RAMP                   25U

/* --- Expected move: FF FF id 0A 03 29 ramp goal(2) 00 00 limit(2) cs --- */
#define EXPECTED_MOVE_LEN_BYTE      0x0AU     /* Instruction + 8 params + checksum */
#define EXPECTED_MOVE_PACKET_LEN    14U

/* --- Expected WRITE16 Packet: FF FF id 05 03 addr lo hi cs --- */
#define EXPECTED_HEADER_BYTE        0xFFU
#define EXPECTED_WRITE16_LEN_BYTE   0x05U     /* Instruction + 3 params + checksum */
#define EXPECTED_INST_WRITE         0x03U
#define EXPECTED_WRITE16_PACKET_LEN 9U
#define EXPECTED_REG_GOAL_POSITION  0x2AU
#define EXPECTED_REG_GOAL_PWM       0x2CU
#define EXPECTED_REPLY_TIMEOUT_MS   10U
#define EXPECTED_REG_GOAL_SPEED     0x2EU
#define EXPECTED_REG_TORQUE_LIMIT   0x30U

/* --- Expected WRITE8 Packet: FF FF id 04 03 addr value cs --- */
#define EXPECTED_WRITE8_LEN_BYTE    0x04U     /* Instruction + 2 params + checksum */
#define EXPECTED_WRITE8_PACKET_LEN  8U
#define EXPECTED_REG_OPERATION_MODE 0x21U
#define EXPECTED_REG_ID             0x05U
#define EXPECTED_REG_TORQUE_ENABLE  0x28U
#define EXPECTED_REG_ACCELERATION   0x29U
#define EXPECTED_REG_LOCK           0x37U
#define EXPECTED_LOCK_OPEN          0x00U
#define EXPECTED_LOCK_CLOSED        0x01U

/* --- Expected PING Packet: FF FF id 02 01 cs --- */
#define EXPECTED_PING_LEN_BYTE      0x02U
#define EXPECTED_INST_PING          0x01U

/* --- Nonzero Seeds: a write of zero must show up in the no-side-effect snapshot --- */
#define TEST_SEED_TRANSACTIONS      11U
#define TEST_SEED_RETRIES           22U
#define TEST_SEED_RETRY_SAVES       33U
#define TEST_SEED_HARD_FAILURES     44U

#define TARGET_VALID_TORQUE_LIMIT   500U

/* Mock Telemetry Expected Data */
#define TEST_MOCK_LOAD_VAL          1000   /* Raw expected integer */
#define TEST_MOCK_LOAD_LOW_BYTE     0xE8U  /* 1000 in Little Endian */
#define TEST_MOCK_LOAD_HIGH_BYTE    0x03U

#define TEST_MOCK_VOLTAGE_VAL       125U   /* Represents 12.5V */
#define TEST_MOCK_TEMP_VAL          50U    /* Represents 50°C */
#define TEST_MOCK_TEMP_OVERHEAT_VAL 85U    /* Represents 85°C */
#define TEST_MOCK_STATUS_STOPPED    0U     /* Motor not moving */

/* Sentinel Values for State Preservation Checks */
#define TEST_SENTINEL_MAX_U8        255U   /* Used to verify variable was overwritten */
#define TEST_SENTINEL_GARBAGE_U8    99U    /* Used to verify variable was NOT overwritten */
#define TEST_ZERO_RX_LEN            0U     /* Simulates disconnected line */

/* ID Test Values */
#define TEST_MOCK_NEW_ID            11U

/* ==========================================================================
 * PACKET CORRUPTION & ERROR INJECTION CONSTANTS
 * ========================================================================== */
/* Byte Indices in a standard STS Packet */
#define IDX_HEADER_START            0U
#define IDX_LENGTH_BYTE             3U
#define IDX_CHECKSUM_16BIT_READ     7U     /* Index of CS in an 8-byte packet */

/* Corrupt Values */
#define CORRUPT_HEADER_BYTE         0xEEU
#define CORRUPT_CHECKSUM_MASK       0xFFU
#define FAKE_LONG_PACKET_LENGTH     10U
#define TRUNCATED_PACKET_LENGTH     2U


static sts_bus_t test_bus;
static sts_servo_t test_servo; 

void setUp(void) {
    memset(&test_bus, 0, sizeof(test_bus));
    memset(&test_servo, 0, sizeof(test_servo));
    memset(&dummy_uart_port, 0, sizeof(dummy_uart_port));
    mock_clock = (mock_clock_t){ .step = 1U };

    (void)STS_Bus_Init(&test_bus, &dummy_uart_port, mock_tx, mock_rx, mock_get_tick);
    (void)STS_Servo_Init(&test_servo, &test_bus, TEST_VALID_ID);
}
void tearDown(void) {

}

void test_STS_Bus_Init_Success(void) {
    sts_bus_t bus = {0};
    sts_result_t res = STS_Bus_Init(&bus, &dummy_uart_port, mock_tx, mock_rx, mock_get_tick);
    
    TEST_ASSERT_EQUAL(STS_OK, res);
    TEST_ASSERT_EQUAL_PTR(&dummy_uart_port, bus.port_handle);
    TEST_ASSERT_EQUAL_PTR(mock_tx, bus.transmit);
    TEST_ASSERT_EQUAL_PTR(mock_rx, bus.receive);
    TEST_ASSERT_TRUE(bus.get_tick_ms == mock_get_tick);
    TEST_ASSERT_NOT_NULL(bus.transmit);
    TEST_ASSERT_NOT_NULL(bus.receive);
}

void test_init_fails_with_null_bus(void) {
    TEST_ASSERT_EQUAL(STS_ERR_NULL_PTR, STS_Bus_Init(NULL, &dummy_uart_port, mock_tx, mock_rx, mock_get_tick));
}

void test_STS_Bus_Init_Null_TX(void) {
    sts_bus_t bus = {0};
    bus.port_handle = MOCK_GARBAGE_PTR_A;
    
    sts_bus_t snapshot;
    memcpy(&snapshot, &bus, sizeof(sts_bus_t));

    TEST_ASSERT_EQUAL(STS_ERR_NULL_PTR, STS_Bus_Init(&bus, &dummy_uart_port, NULL, mock_rx, mock_get_tick));
    TEST_ASSERT_STRUCT_UNCHANGED(&snapshot, &bus, sts_bus_t);
}

void test_STS_Bus_Init_Null_RX(void) {
    sts_bus_t bus = {0};
    bus.port_handle = MOCK_GARBAGE_PTR_A;
    
    sts_bus_t snapshot;
    memcpy(&snapshot, &bus, sizeof(sts_bus_t));

    TEST_ASSERT_EQUAL(STS_ERR_NULL_PTR, STS_Bus_Init(&bus, &dummy_uart_port, mock_tx, NULL, mock_get_tick));
    TEST_ASSERT_STRUCT_UNCHANGED(&snapshot, &bus, sts_bus_t);
}

void test_STS_Bus_Null_TX(void) {
    TEST_ASSERT_EQUAL(STS_ERR_NULL_PTR, STS_Bus_Transmit(&test_bus, NULL, TEST_DATA_LEN));
}

void test_STS_Bus_NULL_RX(void) {
    TEST_ASSERT_EQUAL(STS_ERR_NULL_PTR, STS_Bus_Receive(&test_bus, NULL, TEST_DATA_LEN, TEST_TIMEOUT_MS));
}

void test_STS_Bus_TX_Null_Bus(void) {
    const uint8_t data[] = { TEST_DUMMY_BYTE_FF };
    sts_result_t result = STS_Bus_Transmit(NULL, data, sizeof(data));
    TEST_ASSERT_EQUAL_MESSAGE(STS_ERR_NULL_PTR, result, "Failed to reject NULL bus handle (TX)");
}

void test_STS_Bus_RX_Null_Bus(void) {
    uint8_t rx_buf[1];
    sts_result_t result = STS_Bus_Receive(NULL, rx_buf, 1, TEST_TIMEOUT_MS);
    TEST_ASSERT_EQUAL_MESSAGE(STS_ERR_NULL_PTR, result, " Failed to reject NULL bus handle (RX)");
}

void test_STS_Bus_Init_Null_Port(void) {
    sts_bus_t bus = {0};
    sts_result_t res = STS_Bus_Init(&bus, NULL, mock_tx, mock_rx, mock_get_tick);
    /*Allows Null Port Handle*/
    TEST_ASSERT_EQUAL(STS_OK, res);
    TEST_ASSERT_EQUAL_PTR(NULL, bus.port_handle);
}

void test_STS_Bus_Transmit_Null_Port(void) {
    sts_bus_t bus = {0};
    (void)STS_Bus_Init(&bus, NULL, mock_tx_bare_metal, mock_rx, mock_get_tick);

    const uint8_t tx_data[] = { TEST_DATA_BYTE };
    dummy_uart_port.tx_call_count = RESET_CALL_COUNT;

    sts_result_t result = STS_Bus_Transmit(&bus, tx_data, TEST_DATA_LEN);
    TEST_ASSERT_EQUAL(STS_OK, result);
    TEST_ASSERT_EQUAL_UINT32(EXACTLY_ONE_CALL, dummy_uart_port.tx_call_count);
}

void test_STS_Bus_Init_Overwrites_Invalid(void) {
    sts_bus_t bus = {0};
    
    bus.port_handle = MOCK_GARBAGE_PTR_A;
    bus.transmit    = MOCK_GARBAGE_PTR_B;
    bus.receive     = MOCK_GARBAGE_PTR_C;

    sts_result_t res = STS_Bus_Init(&bus, &dummy_uart_port, mock_tx, mock_rx, mock_get_tick);

    TEST_ASSERT_EQUAL(STS_OK, res);
    TEST_ASSERT_EQUAL_PTR(&dummy_uart_port, bus.port_handle);
    TEST_ASSERT_EQUAL_PTR(mock_tx, bus.transmit);
    TEST_ASSERT_EQUAL_PTR(mock_rx, bus.receive);
}

void test_STS_Bus_Reinitialisation(void) {
    sts_bus_t bus = {0};
    
    mock_uart_t mock_uart_1 = {0};
    mock_uart_t mock_uart_2 = {0};

    (void)STS_Bus_Init(&bus, &mock_uart_1, mock_tx, mock_rx, mock_get_tick);
    sts_result_t res = STS_Bus_Init(&bus, &mock_uart_2, mock_tx, mock_rx, mock_get_tick);

    TEST_ASSERT_EQUAL(STS_OK, res);
    TEST_ASSERT_EQUAL_PTR(&mock_uart_2, bus.port_handle);
}

void test_STS_Bus_Transmit_Routes_To_HAL(void) {

    uint8_t tx_data = STS_HEADER;
    sts_result_t result = STS_Bus_Transmit(&test_bus, &tx_data, TEST_DATA_LEN);

    TEST_ASSERT_EQUAL(STS_OK, result);
    TEST_ASSERT_EQUAL_UINT16(TEST_DATA_LEN, dummy_uart_port.tx_len);
    TEST_ASSERT_EQUAL_HEX8(tx_data, dummy_uart_port.tx_buffer[0]);
}

void test_STS_Bus_Receive_Pulls_From_HAL(void) {
    uint8_t rx_data = TEST_ALT_DATA_BYTE;
    dummy_uart_port.rx_buffer[0] = rx_data;
    dummy_uart_port.rx_len = TEST_DATA_LEN;

    uint8_t actual_received_byte = 0x00U;
    sts_result_t result = STS_Bus_Receive(&test_bus, &actual_received_byte, TEST_DATA_LEN, TEST_TIMEOUT_MS);

    TEST_ASSERT_EQUAL(STS_OK, result);
    TEST_ASSERT_EQUAL_HEX8(rx_data, actual_received_byte);
}

void test_STS_Bus_Tx_Valid_Payload(void) {
    const uint8_t data[] = { STS_HEADER, STS_HEADER, 0x01U, 0x02U, 0x01U, 0xFBU };
    const uint16_t payload_length = (uint16_t)sizeof(data);

    sts_result_t result = STS_Bus_Transmit(&test_bus, data, payload_length);

    TEST_ASSERT_EQUAL(STS_OK, result);
    
    TEST_ASSERT_EQUAL_UINT16(payload_length, dummy_uart_port.tx_len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(data, dummy_uart_port.tx_buffer, payload_length);
}

void test_STS_Bus_Rx_Valid_Payload(void) {
    dummy_uart_port.last_timeout_ms = 0U;
    const uint8_t sts_response_ok[] = { STS_HEADER, STS_HEADER, 0x01, 0x02, 0x00, 0xFC };
    const uint16_t response_length = (uint16_t)sizeof(sts_response_ok);
    
    memcpy(dummy_uart_port.rx_buffer, sts_response_ok, response_length);
    dummy_uart_port.rx_len = response_length;
    uint8_t actual_received_data[sizeof(sts_response_ok)];
    POISON_BUFFER(actual_received_data, response_length, TEST_DUMMY_BYTE_EE);

    sts_result_t result = STS_Bus_Receive(&test_bus, actual_received_data, response_length, TEST_TIMEOUT_LONG_MS);

    TEST_ASSERT_EQUAL(STS_OK, result);
    TEST_ASSERT_EQUAL_UINT32(TEST_TIMEOUT_LONG_MS, dummy_uart_port.last_timeout_ms);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(sts_response_ok, actual_received_data, response_length);
}

void test_Bus_Tx_Fail(void) {
    const uint8_t tx_data[] = { 0x11U, 0x22U };
    const uint16_t payload_length = (uint16_t)sizeof(tx_data);

    test_bus.transmit = mock_tx_fail;
    sts_result_t result = STS_Bus_Transmit(&test_bus, tx_data, payload_length);
    TEST_ASSERT_EQUAL(STS_ERR_TX_FAIL, result);
}

void test_STS_Bus_Rx_Hal_Timeout(void) {
    uint8_t actual_received_data[TEST_BUFFER_SIZE_SMALL]; 
    POISON_BUFFER(actual_received_data, TEST_BUFFER_SIZE_SMALL, TEST_DUMMY_BYTE_EE);
    const uint16_t requested_length = (uint16_t)sizeof(actual_received_data);
    
    sts_result_t result = STS_Bus_Receive(&test_bus, actual_received_data, requested_length, TEST_TIMEOUT_MS);

    TEST_ASSERT_EQUAL(STS_ERR_TIMEOUT, result);
    TEST_ASSERT_BUFFER_UNCHANGED(actual_received_data, TEST_BUFFER_SIZE_SMALL, TEST_DUMMY_BYTE_EE);
}

void test_STS_Bus_Rx_Partial(void) {
    const uint8_t partial[] = { 0xAAU, 0xBBU };
    memcpy(dummy_uart_port.rx_buffer, partial, sizeof(partial));
    dummy_uart_port.rx_len = sizeof(partial);
    uint8_t rx_buffer[4]; 
    POISON_BUFFER(rx_buffer, 4, TEST_DUMMY_BYTE_EE);

    sts_result_t res = STS_Bus_Receive(&test_bus, rx_buffer, 4, TEST_TIMEOUT_MS);

    TEST_ASSERT_EQUAL(STS_ERR_TIMEOUT, res);
    TEST_ASSERT_BUFFER_UNCHANGED(rx_buffer, 4, TEST_DUMMY_BYTE_EE);
}


void test_STS_Bus_Transmit_Zero_Length_NoOp(void) {
    const uint8_t data[] = { TEST_DUMMY_BYTE_FF };
    dummy_uart_port.tx_call_count = RESET_CALL_COUNT;

    sts_result_t result = STS_Bus_Transmit(&test_bus, data, PAYLOAD_LEN_NONE);

    TEST_ASSERT_EQUAL(STS_OK, result);
    TEST_ASSERT_EQUAL_UINT32(RESET_CALL_COUNT, dummy_uart_port.tx_call_count);
}

void test_STS_Bus_Receive_Zero_Length_NoOp(void) {
    uint8_t buffer[TEST_DATA_LEN] = { TEST_DATA_BYTE }; 
    dummy_uart_port.rx_call_count = RESET_CALL_COUNT;
    
    sts_result_t result = STS_Bus_Receive(&test_bus, buffer, PAYLOAD_LEN_NONE, TEST_TIMEOUT_LONG_MS);
    TEST_ASSERT_EQUAL(STS_OK, result);
    TEST_ASSERT_EQUAL_UINT32(RESET_CALL_COUNT, dummy_uart_port.rx_call_count);
    TEST_ASSERT_EQUAL_HEX8(TEST_DATA_BYTE, buffer[0]); 
}

void test_STS_Bus_Transmit_Null_Function_Pointer_Guarded(void) {
    sts_bus_t uninit_bus = {0}; 
    const uint8_t data[] = { TEST_DUMMY_BYTE_FF };

    sts_result_t result = STS_Bus_Transmit(&uninit_bus, data, TEST_DATA_LEN);
    TEST_ASSERT_EQUAL(STS_ERR_NULL_PTR, result);
}

/*==========================================
 * TESTS:STS_Servo_Init
 * ========================================== */

void test_STS_Servo_Init_Success(void) {
    sts_servo_t servo = {0};

    (void)STS_Bus_Init(&test_bus, &dummy_uart_port, mock_tx, mock_rx, mock_get_tick);
    sts_result_t res = STS_Servo_Init(&servo, &test_bus, TEST_VALID_ID);

    TEST_ASSERT_EQUAL(STS_OK, res);
    TEST_ASSERT_EQUAL_PTR(&test_bus, servo.bus);
    TEST_ASSERT_EQUAL_UINT8(TEST_VALID_ID, servo.id);
    TEST_ASSERT_EQUAL_UINT8(STS_OFFLINE, servo.is_online); 
}

void test_STS_Servo_Init_Null_Servo(void) {
    TEST_ASSERT_EQUAL(STS_ERR_NULL_PTR, STS_Servo_Init(NULL, &test_bus, TEST_VALID_ID));
}

void test_STS_Servo_Init_Null_Bus(void) {
    sts_servo_t servo = {0};
    TEST_ASSERT_EQUAL(STS_ERR_NULL_PTR, STS_Servo_Init(&servo, NULL, TEST_VALID_ID));
}

/* A bus filled in by hand can lack a function. */
void test_STS_Servo_Init_Rejects_Bus_Without_Transmit_Or_Receive(void) {
    sts_servo_t servo = {0};
    test_bus.transmit = NULL;
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_Servo_Init(&servo, &test_bus, TEST_VALID_ID));
    test_bus.transmit = mock_tx;
    test_bus.receive  = NULL;
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_Servo_Init(&servo, &test_bus, TEST_VALID_ID));
    TEST_ASSERT_NULL(servo.bus);
}

void test_STS_Servo_Init_BroadcastSync_ID_Rejected(void) {
    sts_servo_t servo = {0};
    TEST_ASSERT_EQUAL(STS_ERR_INVALID_PARAM, STS_Servo_Init(&servo, &test_bus, STS_ID_BROADCAST_SYNC));
}

void test_STS_Servo_Init_BroadcastAsync_ID_Rejected(void) {
    sts_servo_t servo = {0};
    TEST_ASSERT_EQUAL(STS_ERR_INVALID_PARAM, STS_Servo_Init(&servo, &test_bus, STS_ID_BROADCAST_ASYNC));
}

void test_STS_Servo_Init_MinID_Accepted(void) {
    sts_servo_t servo = {0};
    TEST_ASSERT_EQUAL(STS_OK, STS_Servo_Init(&servo, &test_bus, TEST_MIN_ID));
    TEST_ASSERT_EQUAL_UINT8(TEST_MIN_ID, servo.id);
}

void test_STS_Servo_Init_MaxID_Accepted(void) {
    sts_servo_t servo = {0};
    TEST_ASSERT_EQUAL(STS_OK, STS_Servo_Init(&servo, &test_bus, TEST_MAX_ID));
    TEST_ASSERT_EQUAL_UINT8(TEST_MAX_ID, servo.id);
}

void test_STS_Servo_Init_Clears_Handle_State(void) {
    sts_servo_t servo = {0};
    (void)STS_Bus_Init(&test_bus, &dummy_uart_port, mock_tx, mock_rx, mock_get_tick);

    servo.bus = MOCK_GARBAGE_PTR_A;
    servo.id = TEST_DATA_BYTE;
    servo.is_online = STS_ONLINE;

    (void)STS_Servo_Init(&servo, &test_bus, TEST_VALID_ID);

    TEST_ASSERT_EQUAL_PTR(&test_bus, servo.bus);
    TEST_ASSERT_EQUAL_UINT8(TEST_VALID_ID, servo.id);
    TEST_ASSERT_EQUAL_UINT8(STS_OFFLINE, servo.is_online);
}

void test_STS_Servo_Init_Atomic_Failure(void) {
    sts_servo_t servo = {0};
    sts_servo_t servo_snapshot = {0}; 

    (void)STS_Bus_Init(&test_bus, &dummy_uart_port, mock_tx, mock_rx, mock_get_tick);
    (void)STS_Servo_Init(&servo, &test_bus, TEST_VALID_ID);
    
    servo.is_online = STS_ONLINE; 

    memcpy(&servo_snapshot, &servo, sizeof(sts_servo_t));

    sts_result_t res = STS_Servo_Init(&servo, &test_bus, STS_ID_BROADCAST_ASYNC);

    TEST_ASSERT_EQUAL(STS_ERR_INVALID_PARAM, res);
    TEST_ASSERT_STRUCT_UNCHANGED(&servo_snapshot, &servo, sts_servo_t);
}

void test_STS_Servo_Init_Rejects_Id_Wider_Than_8_Bits(void) {
    const uint32_t wide_id     = 0x00000105U; /* 261: the low 8 bits are 5, a valid ID */
    const int32_t  negative_id = -131067;     /* 0xFFFE0005 once unsigned: the low 16 bits are 5 */
    sts_servo_t servo = {0};
    sts_servo_t servo_snapshot = {0};

    (void)STS_Bus_Init(&test_bus, &dummy_uart_port, mock_tx, mock_rx, mock_get_tick);
    (void)STS_Servo_Init(&servo, &test_bus, TEST_VALID_ID);
    servo.is_online = STS_ONLINE;
    memcpy(&servo_snapshot, &servo, sizeof(sts_servo_t));

    TEST_ASSERT_EQUAL(STS_ERR_INVALID_PARAM, STS_Servo_Init(&servo, &test_bus, wide_id));
    TEST_ASSERT_STRUCT_UNCHANGED(&servo_snapshot, &servo, sts_servo_t);

    TEST_ASSERT_EQUAL(STS_ERR_INVALID_PARAM, STS_Servo_Init(&servo, &test_bus, (uint32_t)negative_id));
    TEST_ASSERT_STRUCT_UNCHANGED(&servo_snapshot, &servo, sts_servo_t);
}

void test_STS_Servo_Init_Reset_Online_Status(void) {
    sts_servo_t servo = {0};
    (void)STS_Bus_Init(&test_bus, &dummy_uart_port, mock_tx, mock_rx, mock_get_tick);

    (void)STS_Servo_Init(&servo, &test_bus, TEST_VALID_ID);
    servo.is_online = STS_ONLINE; 

    // Re-init must reset status to offline 
    (void)STS_Servo_Init(&servo, &test_bus, TEST_VALID_ID);
    TEST_ASSERT_EQUAL_UINT8(STS_OFFLINE, servo.is_online);
}

void test_STS_Servo_Init_Multi_Bus_Link(void) {
    sts_bus_t bus_a = {0}, bus_b = {0};
    sts_servo_t servo_a = {0}, servo_b = {0};
    
    (void)STS_Bus_Init(&bus_a, MOCK_PORT_HANDLE_A, mock_tx, mock_rx, mock_get_tick);
    (void)STS_Bus_Init(&bus_b, MOCK_PORT_HANDLE_B, mock_tx, mock_rx, mock_get_tick);

    (void)STS_Servo_Init(&servo_a, &bus_a, TEST_VALID_ID);
    (void)STS_Servo_Init(&servo_b, &bus_b, TEST_ALT_ID);

    TEST_ASSERT_EQUAL_PTR(&bus_a, servo_a.bus);
    TEST_ASSERT_EQUAL_PTR(&bus_b, servo_b.bus);
}

/* ==========================================================================
 * TESTS: STS Servo Read/Write Primitives
 * ========================================================================== */

void test_STS_Write8_Success(void) {
    simulate_servo_response(TEST_VALID_ID, HW_STATUS_OK, NULL, PAYLOAD_LEN_NONE, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_WRITE_ACK_LEN; 

    sts_result_t result = STS_Write8(&test_servo, STS_REG_TORQUE_ENABLE, STS_TORQUE_ENABLE);

    TEST_ASSERT_EQUAL_INT(STS_OK, result);
}

void test_STS_Read8_Success(void) {
    uint8_t actual_read_value = 0U;
    const uint8_t mock_payload[PAYLOAD_LEN_1_BYTE] = {TEST_VAL_8BIT};
    
    simulate_servo_response(TEST_VALID_ID, HW_STATUS_OK, mock_payload, PAYLOAD_LEN_1_BYTE, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_READ8_ACK_LEN; 

    sts_result_t result = STS_Read8(&test_servo, STS_REG_PRESENT_VOLTAGE, &actual_read_value);

    TEST_ASSERT_EQUAL_INT(STS_OK, result);
    TEST_ASSERT_EQUAL_HEX8(TEST_VAL_8BIT, actual_read_value);
}

void test_STS_Write16_Success(void) {
    simulate_servo_response(TEST_VALID_ID, HW_STATUS_OK, NULL, PAYLOAD_LEN_NONE, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_WRITE_ACK_LEN; 

    sts_result_t result = STS_Write16(&test_servo, STS_REG_GOAL_POSITION, TEST_VAL_16BIT);

    TEST_ASSERT_EQUAL_INT(STS_OK, result);
}

void test_STS_Read16_Success(void) {
    uint16_t actual_read_value = 0U;
    const uint8_t mock_payload[PAYLOAD_LEN_2_BYTES] = {TEST_VAL_16BIT_LOW, TEST_VAL_16BIT_HIGH}; 
    
    simulate_servo_response(TEST_VALID_ID, HW_STATUS_OK, mock_payload, PAYLOAD_LEN_2_BYTES, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_READ16_ACK_LEN; 

    sts_result_t result = STS_Read16(&test_servo, STS_REG_PRESENT_POSITION, &actual_read_value);

    TEST_ASSERT_EQUAL_INT(STS_OK, result);
    TEST_ASSERT_EQUAL_HEX16(TEST_VAL_16BIT, actual_read_value);
}

/* ==========================================================================
 * TESTS: STS Engine Robustness & Error Handling
 * ========================================================================== */

void test_STS_Write8_Rejects_Null_Servo(void) {
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, STS_Write8(NULL, STS_REG_TORQUE_ENABLE, STS_TORQUE_ENABLE));
}

void test_STS_Write16_Rejects_Null_Servo(void) {
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, STS_Write16(NULL, STS_REG_GOAL_POSITION, TEST_VAL_16BIT));
}

void test_STS_Read8_Rejects_Null_Servo(void) {
    uint8_t val8;
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, STS_Read8(NULL, STS_REG_PRESENT_VOLTAGE, &val8));
}

void test_STS_Read16_Rejects_Null_Servo(void) {
    uint16_t val16;
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, STS_Read16(NULL, STS_REG_PRESENT_POSITION, &val16));
}

void test_STS_Read8_Rejects_Null_Out_Pointer(void) {
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, STS_Read8(&test_servo, STS_REG_PRESENT_VOLTAGE, NULL));
}

void test_STS_Read16_Rejects_Null_Out_Pointer(void) {
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, STS_Read16(&test_servo, STS_REG_PRESENT_POSITION, NULL));
}
void test_STS_Write8_Yields_Timeout(void) {
    dummy_uart_port.rx_len = 0U;
    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, STS_Write8(&test_servo, STS_REG_TORQUE_ENABLE, STS_TORQUE_ENABLE));
}

void test_STS_Write16_Yields_Timeout(void) {
    dummy_uart_port.rx_len = 0U;
    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, STS_Write16(&test_servo, STS_REG_GOAL_POSITION, TEST_VAL_16BIT));
}

void test_STS_Read8_Yields_Timeout(void) {
    uint8_t val8;
    dummy_uart_port.rx_len = 0U;
    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, STS_Read8(&test_servo, STS_REG_PRESENT_VOLTAGE, &val8));
}

void test_STS_Read16_Yields_Timeout(void) {
    uint16_t val16;
    dummy_uart_port.rx_len = 0U;
    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, STS_Read16(&test_servo, STS_REG_PRESENT_POSITION, &val16));
}

/* ==========================================================================
 * TESTS: STS Primitives - Data Integrity & Hardware Faults
 * ========================================================================== */

void test_STS_Write16_Yields_ID_Mismatch(void) {
    simulate_servo_response(TEST_ALT_ID, HW_STATUS_OK, NULL, PAYLOAD_LEN_NONE, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_WRITE_ACK_LEN;
    
    TEST_ASSERT_EQUAL_INT(STS_ERR_ID_MISMATCH, STS_Write16(&test_servo, STS_REG_GOAL_POSITION, TEST_VAL_16BIT));
}

void test_STS_Read16_Yields_Checksum_Error(void) {
    uint16_t val16;
    const uint8_t mock_payload[PAYLOAD_LEN_2_BYTES] = {TEST_VAL_16BIT_LOW, TEST_VAL_16BIT_HIGH};

    simulate_servo_response(TEST_VALID_ID, HW_STATUS_OK, mock_payload, PAYLOAD_LEN_2_BYTES, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_buffer[IDX_CHECKSUM_16BIT_READ] ^= CORRUPT_CHECKSUM_MASK; 
    dummy_uart_port.rx_len = EXPECTED_READ16_ACK_LEN;
    
    TEST_ASSERT_EQUAL_INT(STS_ERR_CHECKSUM, STS_Read16(&test_servo, STS_REG_PRESENT_POSITION, &val16));
}

void test_STS_Write8_Yields_Bus_Busy(void) {
    test_bus.transmit = mock_tx_busy; 
    
    TEST_ASSERT_EQUAL_INT(STS_ERR_BUSY, STS_Write8(&test_servo, STS_REG_TORQUE_ENABLE, STS_TORQUE_ENABLE));

}

void test_STS_Read16_Yields_TX_Fail(void) {
    uint16_t dummy_val; 
    test_bus.transmit = mock_tx_fail; 
    
    TEST_ASSERT_EQUAL_INT(STS_ERR_TX_FAIL, STS_Read16(&test_servo, STS_REG_PRESENT_POSITION, &dummy_val));
}

void test_STS_Read8_Yields_Bus_Busy(void) {
    uint8_t dummy_val;
    test_bus.transmit = mock_tx_busy; 
    
    TEST_ASSERT_EQUAL_INT(STS_ERR_BUSY, STS_Read8(&test_servo, STS_REG_PRESENT_VOLTAGE, &dummy_val));
}

void test_STS_Write16_Yields_TX_Fail(void) {
    test_bus.transmit = mock_tx_fail; 
    
    TEST_ASSERT_EQUAL_INT(STS_ERR_TX_FAIL, STS_Write16(&test_servo, STS_REG_GOAL_POSITION, TEST_VAL_16BIT));
}

void test_STS_ExecuteCommand_Null_Servo_Guard(void) {
    sts_cmd_t cmd = { .instruction = STS_INST_PING };
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, sts_execute_command(NULL, &cmd));
}

void test_STS_ExecuteCommand_Header_Corruption(void) {
    uint8_t val8;
    const uint8_t mock_payload[PAYLOAD_LEN_1_BYTE] = {HW_STATUS_OK};

    simulate_servo_response(TEST_VALID_ID, HW_STATUS_OK, mock_payload, PAYLOAD_LEN_1_BYTE, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_buffer[IDX_HEADER_START] = CORRUPT_HEADER_BYTE;
    dummy_uart_port.rx_len = EXPECTED_READ8_ACK_LEN;

    TEST_ASSERT_EQUAL_INT(STS_ERR_HEADER, STS_Read8(&test_servo, STS_REG_PRESENT_VOLTAGE, &val8));
}

void test_STS_ExecuteCommand_Rejects_Uninitialised_Bus_Pointers(void) {
    sts_bus_t corrupted_bus = {0};
    corrupted_bus.port_handle = &dummy_uart_port; 
    
    test_servo.bus = &corrupted_bus;
    
    sts_cmd_t cmd = { .instruction = STS_INST_PING };
   
    sts_result_t result = sts_execute_command(&test_servo, &cmd);

    TEST_ASSERT_EQUAL(STS_ERR_NULL_PTR, result);
}
void test_STS_ExecuteCommand_Length_Mismatch(void) {
    const uint8_t dummy_payload[STS_DATA_LEN_16BIT] = {0};
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, dummy_payload, STS_DATA_LEN_16BIT, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_READ16_ACK_LEN;

    dummy_uart_port.rx_buffer[STS_IDX_LENGTH] = 0x00U;// Below minimum valid length for a 16-bit read ACK

    sts_cmd_t cmd = {
        .instruction     = STS_INST_READ,
        .expected_rx_len = EXPECTED_READ16_ACK_LEN
    };

    TEST_ASSERT_EQUAL_INT(STS_ERR_MALFORMED, sts_execute_command(&test_servo, &cmd));
}

void test_STS_ExecuteCommand_Truncated_Packet(void) {
    uint8_t actual_read_value;
    
    dummy_uart_port.rx_buffer[IDX_HEADER_START] = STS_HEADER;
    dummy_uart_port.rx_buffer[IDX_HEADER_START + 1] = STS_HEADER;
    dummy_uart_port.rx_len = TRUNCATED_PACKET_LENGTH; 

    sts_result_t result = STS_Read8(&test_servo, STS_REG_PRESENT_VOLTAGE, &actual_read_value);
    
    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, result);
}

void test_STS_Primitives_Read_Broadcast_Forbidden(void) {
    sts_servo_t local_servo = test_servo; 
    local_servo.id = STS_ID_BROADCAST_SYNC; 
    
    uint8_t actual_read_value;
    sts_result_t result = STS_Read8(&local_servo, STS_REG_PRESENT_VOLTAGE, &actual_read_value);
    
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, result);
   
}

void test_STS_ExecuteCommand_Null_RxOut_Discards_Payload(void) {
    const uint8_t mock_payload[1] = {0xAB};
    
    simulate_servo_response(TEST_VALID_ID, HW_STATUS_OK, mock_payload, 1U, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_READ8_ACK_LEN;

    uint8_t params[2] = {STS_REG_PRESENT_TEMP, 1U};
    sts_cmd_t cmd = { 
        .instruction      = STS_INST_READ,
        .tx_params        = params,
        .tx_param_len     = 2U,
        .expected_rx_len  = EXPECTED_READ8_ACK_LEN,
        .rx_params_out    = NULL,
        .rx_params_size   = 0U,
        .rx_param_len_out = NULL
    };

    TEST_ASSERT_EQUAL_INT(STS_OK, sts_execute_command(&test_servo, &cmd));
}

void test_STS_ExecuteCommand_TX_Buffer_Overflow(void) {
    uint8_t massive_payload[STS_MAX_TX_BUFFER + 1U] = {0}; 
    sts_cmd_t cmd = {
        .instruction     = STS_INST_WRITE,
        .tx_params       = massive_payload,
        .tx_param_len    = (uint16_t)(STS_MAX_TX_BUFFER + 1U),
        .expected_rx_len = EXPECTED_WRITE_ACK_LEN
    };
    TEST_ASSERT_EQUAL_INT(STS_ERR_BUF_TOO_SMALL, sts_execute_command(&test_servo, &cmd));
}


void test_STS_ExecuteCommand_RX_Buffer_Overflow(void) {
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, NULL, PAYLOAD_LEN_NONE, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_WRITE_ACK_LEN;
    dummy_uart_port.rx_buffer[STS_IDX_LENGTH] = 0xFEU; // Set length to exceed STS_MAX_RX_BUFFER

    sts_cmd_t cmd = {
        .instruction      = STS_INST_READ,
        .tx_params        = NULL,
        .tx_param_len     = 0U,
        .expected_rx_len  = (uint16_t)(STS_MAX_RX_BUFFER + 10U),
        .rx_params_out    = NULL,
        .rx_params_size   = 0U,
        .rx_param_len_out = NULL
    };
    test_bus.total_transactions = TEST_SEED_TRANSACTIONS;
    test_bus.total_retries      = TEST_SEED_RETRIES;
    test_bus.retry_saves        = TEST_SEED_RETRY_SAVES;
    test_bus.hard_failures      = TEST_SEED_HARD_FAILURES;

    TEST_ASSERT_EQUAL_INT(STS_ERR_MALFORMED, sts_execute_command(&test_servo, &cmd));
    TEST_ASSERT_EQUAL_UINT32(EXACTLY_ONE_CALL, dummy_uart_port.tx_call_count);
    TEST_ASSERT_EQUAL_UINT32(TEST_SEED_TRANSACTIONS + 1U, test_bus.total_transactions);
    TEST_ASSERT_EQUAL_UINT32(TEST_SEED_RETRIES, test_bus.total_retries);
    TEST_ASSERT_EQUAL_UINT32(TEST_SEED_RETRY_SAVES, test_bus.retry_saves);
    TEST_ASSERT_EQUAL_UINT32(TEST_SEED_HARD_FAILURES + 1U, test_bus.hard_failures);
}


/**
 * @brief Tests the engine's early-exit invariant for asynchronous commands.
 *
 * @details In the STS protocol, certain operations (like SYNC_WRITE, REG_WRITE,
 * or ACTION) do not return a status packet to prevent bus collisions. 
 * The engine contract states that if `expected_rx_len` is 0, the engine MUST 
 * transmit the packet but MUST completely bypass the Stage 1 and Stage 2 
 * receive logic, returning STS_OK immediately to free the bus thread.
 */
void test_STS_ExecuteCommand_Zero_Expected_RX(void) {
    sts_cmd_t cmd = {
        .instruction      = STS_INST_WRITE,
        .tx_params        = NULL,
        .tx_param_len     = 0U,
        .expected_rx_len  = 0U, /* The invariant trigger */
    };

    dummy_uart_port.rx_call_count = RESET_CALL_COUNT;

    TEST_ASSERT_EQUAL_INT(STS_OK, sts_execute_command(&test_servo, &cmd));
    
    TEST_ASSERT_EQUAL_UINT32(RESET_CALL_COUNT, dummy_uart_port.rx_call_count);
}

void test_STS_ExecuteCommand_Standard_Write_Safety(void) {
    simulate_servo_response(TEST_VALID_ID, HW_STATUS_OK, NULL, PAYLOAD_LEN_NONE, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_WRITE_ACK_LEN;

    sts_result_t result = STS_Write16(&test_servo, STS_REG_GOAL_POSITION, TEST_VAL_16BIT); 
    
    TEST_ASSERT_EQUAL_INT(STS_OK, result);

    TEST_ASSERT_EQUAL_HEX8(STS_HEADER, dummy_uart_port.tx_buffer[STS_IDX_HEADER_1]);
    TEST_ASSERT_EQUAL_HEX8(STS_HEADER, dummy_uart_port.tx_buffer[STS_IDX_HEADER_2]);
    TEST_ASSERT_EQUAL_HEX8(TEST_VALID_ID, dummy_uart_port.tx_buffer[STS_IDX_ID]);
    TEST_ASSERT_EQUAL_HEX8(STS_INST_WRITE, dummy_uart_port.tx_buffer[STS_IDX_INSTRUCTION]);
}

void test_STS_ExecuteCommand_Broadcast_Forces_Early_Exit(void) {
  test_servo.id = STS_ID_BROADCAST_SYNC;

    sts_cmd_t cmd = {
        .instruction      = STS_INST_WRITE,
        .tx_params        = NULL,
        .tx_param_len     = 0U,
        .expected_rx_len  = EXPECTED_WRITE_ACK_LEN, 
        .rx_params_out    = NULL,
        .rx_params_size   = 0U,
        .rx_param_len_out = NULL
    };

    dummy_uart_port.rx_call_count = RESET_CALL_COUNT;

    sts_result_t res = sts_execute_command(&test_servo, &cmd);

    TEST_ASSERT_EQUAL_INT(STS_OK, res);
    TEST_ASSERT_EQUAL_UINT32(RESET_CALL_COUNT, dummy_uart_port.rx_call_count);
}

void test_STS_ExecuteCommand_Null_Cmd_Guard(void) {
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, sts_execute_command(&test_servo, NULL));
}

/* A whole-reply transport like the STM32 DMA port: the reply lands in rx_buf while transmit runs,
 * and receive reports success without copying anything. */
static const uint8_t *early_reply;
static uint16_t early_reply_len;

static sts_result_t early_reply_tx(sts_bus_t *bus, const uint8_t *data, uint16_t len) {
    (void)data;
    (void)len;
    (void)memcpy(bus->rx_buf, early_reply, early_reply_len);
    return STS_OK;
}

// cppcheck-suppress constParameterPointer ; signature fixed by the receive hook type
static sts_result_t early_reply_rx(sts_bus_t *bus, uint8_t *data, uint16_t len, uint32_t timeout_ms) {
    (void)bus;
    (void)data;
    (void)len;
    (void)timeout_ms;
    return STS_OK;
}

void test_STS_Read_Reply_Written_During_Transmit_Survives(void) {
    const uint8_t payload[PAYLOAD_LEN_2_BYTES] = {TEST_VAL_16BIT_LOW, TEST_VAL_16BIT_HIGH};
    uint8_t reply[EXPECTED_READ16_ACK_LEN];
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, payload, PAYLOAD_LEN_2_BYTES, reply);
    early_reply = reply;
    early_reply_len = (uint16_t)sizeof(reply);
    (void)STS_Bus_Init(&test_bus, &dummy_uart_port, early_reply_tx, early_reply_rx, mock_get_tick);

    uint16_t value = 0U;
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_Read16(&test_servo, STS_REG_PRESENT_POSITION, &value));
    TEST_ASSERT_EQUAL_HEX16(TEST_VAL_16BIT, value);
}

void test_STS_ExecuteCommand_Broadcast_Clears_Rx_Buffer(void) {
    test_servo.id = STS_ID_BROADCAST_SYNC;
    POISON_BUFFER(test_bus.rx_buf, sizeof(test_bus.rx_buf), TEST_DUMMY_BYTE_EE);

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_Write8(&test_servo, STS_REG_TORQUE_ENABLE, STS_TORQUE_ENABLE));
    TEST_ASSERT_BUFFER_UNCHANGED(test_bus.rx_buf, sizeof(test_bus.rx_buf), 0x00U);
}

/* ==========================================================================
 * TESTS: STS Ping 
 * ========================================================================== */

void test_STS_Ping_Success(void) {
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, NULL, PAYLOAD_LEN_NONE, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_WRITE_ACK_LEN;

    sts_result_t res = STS_servo_ping(&test_servo);

    TEST_ASSERT_EQUAL_INT(STS_OK, res);
    TEST_ASSERT_EQUAL_UINT8(STS_ONLINE, test_servo.is_online);
}

void test_STS_Ping_Timeout_Sets_Offline(void) {
    dummy_uart_port.rx_len = 0U;
    test_servo.is_online = STS_ONLINE; 

    sts_result_t res = STS_servo_ping(&test_servo);

    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, res);
    TEST_ASSERT_EQUAL_UINT8(STS_OFFLINE, test_servo.is_online);
}

void test_STS_Ping_ID_Mismatch_Sets_Offline(void) {
    simulate_servo_response(TEST_ALT_ID, STS_STATUS_OK, NULL, PAYLOAD_LEN_NONE, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_WRITE_ACK_LEN;
    test_servo.is_online = STS_ONLINE;

    sts_result_t res = STS_servo_ping(&test_servo);

    TEST_ASSERT_EQUAL_INT(STS_ERR_ID_MISMATCH, res);
    TEST_ASSERT_EQUAL_UINT8(STS_OFFLINE, test_servo.is_online); 
}

void test_STS_Ping_Checksum_Error_Sets_Offline(void) {
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, NULL, PAYLOAD_LEN_NONE, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_buffer[5] ^= 0xFF; 
    dummy_uart_port.rx_len = EXPECTED_WRITE_ACK_LEN;
    test_servo.is_online = STS_ONLINE;

    sts_result_t res = STS_servo_ping(&test_servo);

    TEST_ASSERT_EQUAL_INT(STS_ERR_CHECKSUM, res);
    TEST_ASSERT_EQUAL_UINT8(STS_OFFLINE, test_servo.is_online);
}

void test_STS_Ping_Bus_Busy_Sets_Offline(void) {
    test_bus.transmit = mock_tx_busy;
    test_servo.is_online = STS_ONLINE;

    sts_result_t res = STS_servo_ping(&test_servo);

    TEST_ASSERT_EQUAL_INT(STS_ERR_BUSY, res);
    TEST_ASSERT_EQUAL_UINT8(STS_OFFLINE, test_servo.is_online);

}

void test_STS_Ping_Null_Servo_Guard(void) {
    sts_result_t res = STS_servo_ping(NULL);

    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, res);
}

void test_STS_Ping_Broadcast_Forbidden(void) {
    test_servo.id = STS_ID_BROADCAST_SYNC;
    
    sts_result_t res = STS_servo_ping(&test_servo);

    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, res); 
    TEST_ASSERT_EQUAL_UINT8(STS_OFFLINE, test_servo.is_online);

    test_servo.id = TEST_VALID_ID;
}

void test_STS_Ping_Null_Bus_Pointer(void) {
    test_servo.bus = NULL; 

    sts_result_t res = STS_servo_ping(&test_servo);

    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, res);
    
    test_servo.bus = &test_bus;
}

/**
 * @brief Hardware errors should not set the servo offline, 
 * as they indicate a problem with the servo's internal state, not a communication failure.
 */
void test_STS_Ping_Hardware_Error_Still_Online(void) {
    uint8_t error_status = 0x01U; 
    simulate_servo_response(TEST_VALID_ID, error_status, NULL, PAYLOAD_LEN_NONE, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_WRITE_ACK_LEN;

    sts_result_t res = STS_servo_ping(&test_servo);

    TEST_ASSERT_EQUAL_UINT8(STS_ONLINE, test_servo.is_online);
    TEST_ASSERT_EQUAL_INT(STS_ERR_HARDWARE, res); 
}

void test_STS_Ping_Max_Valid_ID(void) {
    test_servo.id = TEST_MAX_ID; 
    simulate_servo_response(TEST_MAX_ID, STS_OK, NULL, PAYLOAD_LEN_NONE, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_WRITE_ACK_LEN;

    sts_result_t res = STS_servo_ping(&test_servo);

    TEST_ASSERT_EQUAL_INT(STS_OK, res);
    TEST_ASSERT_EQUAL_UINT8(STS_ONLINE, test_servo.is_online);
}

void test_STS_Ping_Recovery_Offline_To_Online(void) {
    test_servo.is_online = STS_OFFLINE; 

    simulate_servo_response(TEST_VALID_ID, STS_OK, NULL, PAYLOAD_LEN_NONE, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_WRITE_ACK_LEN;

    (void)STS_servo_ping(&test_servo);

    TEST_ASSERT_EQUAL_UINT8(STS_ONLINE, test_servo.is_online);
}

/* ==========================================================================
 * TESTS: STS Puplic API 
 * ========================================================================== */

/* Replies to the read of the mode, or of the lock, and the write that follows it. */
static void queue_mode_and_write_replies(uint8_t value, uint8_t write_status) {
    uint8_t *rx = dummy_uart_port.rx_buffer;
    simulate_servo_response(TEST_VALID_ID, HW_STATUS_OK, &value, PAYLOAD_LEN_1_BYTE, rx);
    simulate_servo_response(TEST_VALID_ID, write_status, NULL, PAYLOAD_LEN_NONE, &rx[EXPECTED_READ8_ACK_LEN]);
    dummy_uart_port.rx_len = EXPECTED_READ8_ACK_LEN + EXPECTED_WRITE_ACK_LEN;
}

 void test_STS_SetTorqueEnable_Success(void) {
    queue_mode_and_write_replies(STS_MODE_POSITION, HW_STATUS_OK);

    sts_result_t res = STS_SetTorqueEnable(&test_servo, 1U); 

    TEST_ASSERT_EQUAL_INT(STS_OK, res);
}

void test_STS_SetTorqueEnable_Disable(void) {
    simulate_servo_response(TEST_VALID_ID, HW_STATUS_OK, NULL, PAYLOAD_LEN_NONE, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_WRITE_ACK_LEN; 

    sts_result_t res = STS_SetTorqueEnable(&test_servo, 0U); 

    TEST_ASSERT_EQUAL_INT(STS_OK, res);
}

void test_STS_SetTorqueEnable_NonStandard_Value_Rejected(void) {
    sts_result_t res = STS_SetTorqueEnable(&test_servo, 255U);

    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, res);
    TEST_ASSERT_EQUAL_UINT32(RESET_CALL_COUNT, dummy_uart_port.tx_call_count);
}

void test_STS_SetTorqueEnable_Null_Pointer(void) {
    sts_result_t res = STS_SetTorqueEnable(NULL, 1U);

    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, res);
}

void test_STS_SetTorqueEnable_Error_Propagation(void) {
    uint8_t mock_hardware_error = 0x20; 
    queue_mode_and_write_replies(STS_MODE_POSITION, mock_hardware_error);

    sts_result_t res = STS_SetTorqueEnable(&test_servo, 1U); 

    TEST_ASSERT_EQUAL_INT(STS_ERR_HARDWARE, res);
}

/* ==========================================================================
 * TARGET COMMAND ASSERTION HELPERS
 * ========================================================================== */

static void queue_write_ack(void) {
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, NULL, PAYLOAD_LEN_NONE, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_WRITE_ACK_LEN;
}

/* Exactly one WRITE16 of reg_value to reg was sent; pins address, value, length and checksum. */
static void assert_single_write16(uint8_t reg, uint16_t reg_value) {
    const uint8_t lo = (uint8_t)(reg_value & 0xFFU);
    const uint8_t hi = (uint8_t)(reg_value >> 8);
    const uint8_t expected[EXPECTED_WRITE16_PACKET_LEN] = {
        EXPECTED_HEADER_BYTE, EXPECTED_HEADER_BYTE, TEST_VALID_ID, EXPECTED_WRITE16_LEN_BYTE,
        EXPECTED_INST_WRITE, reg, lo, hi,
        (uint8_t)~(TEST_VALID_ID + EXPECTED_WRITE16_LEN_BYTE + EXPECTED_INST_WRITE + reg + lo + hi)
    };

    TEST_ASSERT_EQUAL_UINT32(EXACTLY_ONE_CALL, dummy_uart_port.tx_call_count);
    TEST_ASSERT_EQUAL_UINT16(EXPECTED_WRITE16_PACKET_LEN, dummy_uart_port.tx_len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, dummy_uart_port.tx_buffer, EXPECTED_WRITE16_PACKET_LEN);
}

/* A mode read and one move were sent; pins every byte of the move. */
static void assert_last_move(uint16_t goal, uint16_t speed_limit, uint8_t acceleration) {
    uint8_t expected[EXPECTED_MOVE_PACKET_LEN] = {
        EXPECTED_HEADER_BYTE, EXPECTED_HEADER_BYTE, TEST_VALID_ID, EXPECTED_MOVE_LEN_BYTE, EXPECTED_INST_WRITE,
        EXPECTED_REG_ACCELERATION, acceleration, (uint8_t)(goal & 0xFFU), (uint8_t)(goal >> 8), 0U, 0U,
        (uint8_t)(speed_limit & 0xFFU), (uint8_t)(speed_limit >> 8), 0U
    };
    uint8_t sum = 0U;
    for (uint32_t i = STS_IDX_ID; i < EXPECTED_MOVE_PACKET_LEN - 1U; i++) {
        sum = (uint8_t)(sum + expected[i]);
    }
    expected[EXPECTED_MOVE_PACKET_LEN - 1U] = (uint8_t)~sum;

    TEST_ASSERT_EQUAL_UINT32(2U, dummy_uart_port.tx_call_count);
    TEST_ASSERT_EQUAL_UINT16(EXPECTED_MOVE_PACKET_LEN, dummy_uart_port.tx_len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, dummy_uart_port.tx_buffer, EXPECTED_MOVE_PACKET_LEN);
}

/* The last packet sent was a WRITE8 of value to reg; pins address, value, length and checksum. */
static void assert_last_write8(uint8_t reg, uint8_t value) {
    const uint8_t expected[EXPECTED_WRITE8_PACKET_LEN] = {
        EXPECTED_HEADER_BYTE, EXPECTED_HEADER_BYTE, TEST_VALID_ID, EXPECTED_WRITE8_LEN_BYTE,
        EXPECTED_INST_WRITE, reg, value,
        (uint8_t)~(TEST_VALID_ID + EXPECTED_WRITE8_LEN_BYTE + EXPECTED_INST_WRITE + reg + value)
    };

    TEST_ASSERT_EQUAL_UINT16(EXPECTED_WRITE8_PACKET_LEN, dummy_uart_port.tx_len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, dummy_uart_port.tx_buffer, EXPECTED_WRITE8_PACKET_LEN);
}

/* That write was the only packet. */
static void assert_single_write8(uint8_t reg, uint8_t value) {
    TEST_ASSERT_EQUAL_UINT32(EXACTLY_ONE_CALL, dummy_uart_port.tx_call_count);
    assert_last_write8(reg, value);
}

static sts_bus_t   no_effect_bus;
static sts_servo_t no_effect_servo;

/* Before a call that must be rejected: seed nonzero counters and poisoned buffers, then snapshot bus and handle. */
static void arm_no_effect_check(void) {
    test_bus.total_transactions = TEST_SEED_TRANSACTIONS;
    test_bus.total_retries      = TEST_SEED_RETRIES;
    test_bus.retry_saves        = TEST_SEED_RETRY_SAVES;
    test_bus.hard_failures      = TEST_SEED_HARD_FAILURES;
    POISON_BUFFER(test_bus.tx_buf, sizeof(test_bus.tx_buf), TEST_DATA_BYTE);
    POISON_BUFFER(test_bus.rx_buf, sizeof(test_bus.rx_buf), TEST_ALT_DATA_BYTE);
    test_servo.is_online = STS_ONLINE;

    memcpy(&no_effect_bus, &test_bus, sizeof(sts_bus_t));
    memcpy(&no_effect_servo, &test_servo, sizeof(sts_servo_t));
}

/* After the rejected call: no bus traffic; bus and handle byte-identical to the snapshot. */
static void assert_no_effect(void) {
    TEST_ASSERT_EQUAL_UINT32(RESET_CALL_COUNT, dummy_uart_port.tx_call_count);
    TEST_ASSERT_EQUAL_UINT32(RESET_CALL_COUNT, dummy_uart_port.rx_call_count);
    TEST_ASSERT_STRUCT_UNCHANGED(&no_effect_bus, &test_bus, sts_bus_t);
    TEST_ASSERT_STRUCT_UNCHANGED(&no_effect_servo, &test_servo, sts_servo_t);
}

void test_STS_SetTorqueEnable_Accepts_Only_0_And_1(void) {
    const uint32_t wide_enable     = 0x00000101U; /* 257: the low 8 bits are 1, the on value */
    const int32_t  negative_enable = -131071;     /* 0xFFFE0001 once unsigned: the low 16 bits are 1 */

    queue_write_ack();
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTorqueEnable(&test_servo, 0U));
    assert_single_write8(EXPECTED_REG_TORQUE_ENABLE, 0x00U);

    memset(&dummy_uart_port, 0, sizeof(dummy_uart_port));
    queue_mode_and_write_replies(STS_MODE_POSITION, HW_STATUS_OK);
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTorqueEnable(&test_servo, 1U));
    TEST_ASSERT_EQUAL_UINT32(2U, dummy_uart_port.tx_call_count);
    assert_last_write8(EXPECTED_REG_TORQUE_ENABLE, 0x01U);

    memset(&dummy_uart_port, 0, sizeof(dummy_uart_port));
    arm_no_effect_check();
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetTorqueEnable(&test_servo, 2U));
    assert_no_effect();

    arm_no_effect_check();
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetTorqueEnable(&test_servo, wide_enable));
    assert_no_effect();

    arm_no_effect_check();
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetTorqueEnable(&test_servo, (uint32_t)negative_enable));
    assert_no_effect();
}

/* ==========================================================================
 *  Possition COMMANDS
 * ========================================================================== */

void test_STS_Position_API_Null_Guards(void) {
    uint16_t pos = 0U;
    const uint16_t dummy_pos = 100U;

    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, STS_SetTargetPosition(NULL, dummy_pos, MOVE_LIMIT, MOVE_RAMP));
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, STS_GetPresentPosition(NULL, &pos));
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, STS_GetPresentPosition(&test_servo, NULL));
}

void test_STS_SetTargetPosition_Success(void) {
    const uint16_t target_pos = 2048U; 
    
    queue_mode_and_write_replies(STS_MODE_POSITION, STS_STATUS_OK);
    sts_result_t res = STS_SetTargetPosition(&test_servo, target_pos, MOVE_LIMIT, MOVE_RAMP);

    TEST_ASSERT_EQUAL_INT(STS_OK, res);
    assert_last_move(0x0800U, MOVE_LIMIT, MOVE_RAMP);
}

void test_STS_SetTargetPosition_Hardware_Fault(void) {
    const uint16_t target_pos = 2048U; 
    const uint8_t hw_fault_code = STS_BIT_ERR_OVERLOAD;
    
    queue_mode_and_write_replies(STS_MODE_POSITION, hw_fault_code);
    sts_result_t res = STS_SetTargetPosition(&test_servo, target_pos, MOVE_LIMIT, MOVE_RAMP);
    
    TEST_ASSERT_EQUAL_INT(STS_ERR_HARDWARE, res);
}

void test_STS_SetTargetPosition_Out_Of_Range(void) {
    const uint16_t out_of_range_pos = 5000U;

    sts_result_t res = STS_SetTargetPosition(&test_servo, out_of_range_pos, MOVE_LIMIT, MOVE_RAMP);

    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, res);
}

void test_STS_Goal_Alone_Broadcast_No_Wait(void) {
    const uint16_t target_pos = 2048U;
    
    test_servo.id = STS_ID_BROADCAST_SYNC;
    dummy_uart_port.rx_call_count = 0U; // Reset counter to ensure no reads occur 

    sts_result_t res = STS_Write16(&test_servo, STS_REG_GOAL_POSITION, target_pos);

    // Broadcast commands must return immediately without waiting for an ACK 
    TEST_ASSERT_EQUAL_INT(STS_OK, res);
    TEST_ASSERT_EQUAL_UINT32(0U, dummy_uart_port.rx_call_count); 
    
    test_servo.id = TEST_VALID_ID;
}

void test_STS_GetPresentPosition_Success(void) {
    const uint16_t expected_pos = 1024U; 
  
    const uint8_t pos_data[STS_DATA_LEN_16BIT] = { 
        (uint8_t)(expected_pos & 0xFFU), 
        (uint8_t)((expected_pos >> 8U) & 0xFFU) 
    };
    
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, pos_data, STS_DATA_LEN_16BIT, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_READ16_ACK_LEN;

    uint16_t actual_pos = 0U;
    sts_result_t res = STS_GetPresentPosition(&test_servo, &actual_pos);

    TEST_ASSERT_EQUAL_INT(STS_OK, res);
    TEST_ASSERT_EQUAL_UINT16(expected_pos, actual_pos);
}

void test_STS_GetPresentPosition_Endianness(void) {
    const uint16_t endian_test_val = 511U; // 0x01FF in Hex 
    
    // map Low Byte (0xFF) then High Byte (0x01) 
    const uint8_t pos_data[STS_DATA_LEN_16BIT] = { 0xFFU, 0x01U };
    
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, pos_data, STS_DATA_LEN_16BIT, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_READ16_ACK_LEN;

    uint16_t actual_pos = 0U;
    sts_result_t res = STS_GetPresentPosition(&test_servo, &actual_pos);

    //If bytes were read Big-Endian, this would equal 65281 (0xFF01) instead of 511 
    TEST_ASSERT_EQUAL_INT(STS_OK, res);
    TEST_ASSERT_EQUAL_UINT16(endian_test_val, actual_pos);
}

void test_STS_GetPresentPosition_Fragmented_Packet(void) {
    const uint8_t pos_data[STS_DATA_LEN_16BIT] = { 0x00U, 0x08U };
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, pos_data, STS_DATA_LEN_16BIT, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = STS_PKT_FIXED_TOTAL - 1U; // ! less than the full packet length to trigger timeout in Stage 1

    uint16_t pos = 0U;
    sts_result_t res = STS_GetPresentPosition(&test_servo, &pos);

    // Stage 1 (Header Read) should time out immediately.
    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, res);
}

void test_STS_GetPresentPosition_Bad_Checksum(void) {
    const uint8_t pos_data[STS_DATA_LEN_16BIT] = { 0x00U, 0x08U }; 
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, pos_data, STS_DATA_LEN_16BIT, dummy_uart_port.rx_buffer);
    
   //Intentionally flip the bits of the final Checksum byte 
    const uint16_t checksum_idx = EXPECTED_READ16_ACK_LEN - 1U;
    dummy_uart_port.rx_buffer[checksum_idx] ^= CORRUPT_CHECKSUM_MASK; 
    dummy_uart_port.rx_len = EXPECTED_READ16_ACK_LEN;

    uint16_t pos = 0U;
    sts_result_t res = STS_GetPresentPosition(&test_servo, &pos);

    TEST_ASSERT_EQUAL_INT(STS_ERR_CHECKSUM, res);
}

void test_STS_GetPresentPosition_Zero_Length_Fault(void) {
    const uint8_t pos_data[STS_DATA_LEN_16BIT] = { 0x00U, 0x08U };
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, pos_data, STS_DATA_LEN_16BIT, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_READ16_ACK_LEN;
    dummy_uart_port.rx_buffer[STS_IDX_LENGTH] = 0x00U; 

    uint16_t pos = 0U;
    sts_result_t res = STS_GetPresentPosition(&test_servo, &pos);

    TEST_ASSERT_EQUAL_INT(STS_ERR_MALFORMED, res);
}

void test_STS_GetPresentPosition_Buffer_Overflow_Guard(void) {
const uint8_t pos_data[STS_DATA_LEN_16BIT] = { 0x00U, 0x08U };
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, pos_data, STS_DATA_LEN_16BIT, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_READ16_ACK_LEN;
    dummy_uart_port.rx_buffer[STS_IDX_LENGTH] = 0xFEU; // Set length to exceed STS_MAX_RX_BUFFER

    uint16_t pos = 0U;
    sts_result_t res = STS_GetPresentPosition(&test_servo, &pos);

    TEST_ASSERT_EQUAL_INT(STS_ERR_MALFORMED, res);
    TEST_ASSERT_EQUAL_UINT16(0U, pos);
    TEST_ASSERT_EQUAL_UINT32(1U, test_bus.hard_failures);
}

void test_STS_GetPresentPosition_Wrong_ID_Response(void) {
    const uint8_t wrong_id = TEST_ALT_ID; 
    const uint8_t pos_data[STS_DATA_LEN_16BIT] = { 0x00U, 0x08U };
    
    simulate_servo_response(wrong_id, STS_STATUS_OK, pos_data, STS_DATA_LEN_16BIT, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_READ16_ACK_LEN;

    uint16_t pos = 0U;
    sts_result_t res = STS_GetPresentPosition(&test_servo, &pos);

    TEST_ASSERT_EQUAL_INT(STS_ERR_ID_MISMATCH, res);
}

void test_STS_SetTargetPosition_Min_Boundary(void) {
    const uint16_t min_pos = 0U; 
    
    queue_mode_and_write_replies(STS_MODE_POSITION, STS_STATUS_OK);
    sts_result_t res = STS_SetTargetPosition(&test_servo, min_pos, MOVE_LIMIT, MOVE_RAMP);

    TEST_ASSERT_EQUAL_INT(STS_OK, res);
    assert_last_move(0x0000U, MOVE_LIMIT, MOVE_RAMP);
}

void test_STS_SetTargetPosition_Max_Boundary(void) {
    const uint16_t max_pos = 4095U;
    
    queue_mode_and_write_replies(STS_MODE_POSITION, STS_STATUS_OK);
    sts_result_t res = STS_SetTargetPosition(&test_servo, max_pos, MOVE_LIMIT, MOVE_RAMP);

    TEST_ASSERT_EQUAL_INT(STS_OK, res);
    assert_last_move(0x0FFFU, MOVE_LIMIT, MOVE_RAMP);
}

void test_STS_SetTargetPosition_Just_Out_Of_Range(void) {
    const uint16_t off_by_one_pos = 4096U;

    arm_no_effect_check();
    sts_result_t res = STS_SetTargetPosition(&test_servo, off_by_one_pos, MOVE_LIMIT, MOVE_RAMP);

    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, res);
    assert_no_effect();
}

void test_STS_SetTargetPosition_Rejects_Value_Wider_Than_16_Bits(void) {
    const uint32_t wide_pos     = 0x00010064U; /* 65636: the low 16 bits are 100, a valid position */
    const int32_t  negative_pos = -130972;     /* 0xFFFE0064 once unsigned: the low 16 bits are 100 */

    arm_no_effect_check();
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetTargetPosition(&test_servo, wide_pos, MOVE_LIMIT, MOVE_RAMP));
    assert_no_effect();

    arm_no_effect_check();
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetTargetPosition(&test_servo, (uint32_t)negative_pos, MOVE_LIMIT, MOVE_RAMP));
    assert_no_effect();
}

void test_STS_SetTargetPosition_Bus_Busy(void) {
    const uint16_t target_pos = 2048U;
    
    test_bus.transmit = mock_tx_busy; 

    sts_result_t res = STS_SetTargetPosition(&test_servo, target_pos, MOVE_LIMIT, MOVE_RAMP);

    TEST_ASSERT_EQUAL_INT(STS_ERR_BUSY, res);

    test_bus.transmit = mock_tx; 
}

void test_STS_GetPresentPosition_Broadcast_Forbidden(void) {
    uint16_t pos = 0U;

    test_servo.id = STS_ID_BROADCAST_SYNC;

    sts_result_t res = STS_GetPresentPosition(&test_servo, &pos);

    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, res);

    test_servo.id = TEST_VALID_ID;
}

void test_STS_GetPresentPosition_Payload_Length_Mismatch(void) {
    const uint8_t short_payload_len = STS_DATA_LEN_8BIT; 
    const uint8_t pos_data[1] = { 0xFFU }; 
    
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, pos_data, short_payload_len, dummy_uart_port.rx_buffer);
    
    dummy_uart_port.rx_len = STS_ACK_BASE_LEN + short_payload_len;

    uint16_t pos = 0U;
    sts_result_t res = STS_GetPresentPosition(&test_servo, &pos);

    TEST_ASSERT_EQUAL_INT(STS_ERR_MALFORMED, res);
}

void test_STS_GetPresentPosition_Stage2_Timeout(void) {
const uint8_t pos_data[STS_DATA_LEN_16BIT] = { 0x00U, 0x08U };
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, pos_data, STS_DATA_LEN_16BIT, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = STS_PKT_FIXED_TOTAL; 

    uint16_t pos = 0U;
    sts_result_t res = STS_GetPresentPosition(&test_servo, &pos);

    // Stage 1 (Header Read) should succeed, but Stage 2 (Payload Read) should time out.
    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, res);
}

/* ==========================================================================
 *  Speed & Acceleratiion COMMANDS
 * ========================================================================== */
void test_STS_Speed_Accel_Null_Guards(void) {
    int16_t speed = 0;
    const uint16_t dummy_speed = 1000U;
    const uint8_t dummy_accel = 50U;

    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, STS_SetTargetSpeed(NULL, dummy_speed, STS_DIR_CCW));
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, STS_GetPresentSpeed(NULL, &speed));
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, STS_GetPresentSpeed(&test_servo, NULL));
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, STS_SetTargetAcceleration(NULL, dummy_accel));
}

void test_STS_SetTargetSpeed_Success(void) {
    const uint16_t target_speed = 2000U; 
    
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, NULL, PAYLOAD_LEN_NONE, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_WRITE_ACK_LEN;

    sts_result_t res = STS_SetTargetSpeed(&test_servo, target_speed, STS_DIR_CCW);

    TEST_ASSERT_EQUAL_INT(STS_OK, res);
    assert_single_write16(EXPECTED_REG_GOAL_SPEED, 0x07D0U);
}

void test_STS_SetTargetSpeed_Out_Of_Range(void) {
    const uint16_t out_of_range_speed = STS_MAX_SPEED + 1U;

    arm_no_effect_check();
    sts_result_t res = STS_SetTargetSpeed(&test_servo, out_of_range_speed, STS_DIR_CCW);

    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, res);
    assert_no_effect();
}

void test_STS_SetTargetSpeed_Rejects_Value_Wider_Than_16_Bits(void) {
    const uint32_t wide_speed     = 0x000103E8U; /* 66536: the low 16 bits are 1000, a valid speed */
    const int32_t  negative_speed = -130072;     /* 0xFFFE03E8 once unsigned: the low 16 bits are 1000 */

    arm_no_effect_check();
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetTargetSpeed(&test_servo, wide_speed, STS_DIR_CCW));
    assert_no_effect();

    arm_no_effect_check();
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM,
                          STS_SetTargetSpeed(&test_servo, (uint32_t)negative_speed, STS_DIR_CCW));
    assert_no_effect();
}

void test_STS_GetPresentSpeed_Success(void) {
    int16_t actual_speed = 0;
    uint8_t mock_payload[STS_DATA_LEN_16BIT];

    /* Test Positive Speed (CCW / Bit 15 = 0)
     * The register holds steps per second: magnitude 1500 (0x05DC), bit 15 = 0 (CCW). */
    const uint16_t raw_bus_speed_ccw = 0x05DCU;

    mock_payload[0] = (uint8_t)(raw_bus_speed_ccw & 0xFFU);
    mock_payload[1] = (uint8_t)((raw_bus_speed_ccw >> 8U) & 0xFFU);

    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, mock_payload, STS_DATA_LEN_16BIT, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_READ16_ACK_LEN;

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_GetPresentSpeed(&test_servo, &actual_speed));
    TEST_ASSERT_EQUAL_INT16(1500, actual_speed);

    /* Test Negative Speed (CW / Bit 15 = 1): magnitude 1500 with bit 15 set = 0x85DC. */
    const uint16_t raw_bus_speed_cw = 0x85DCU;

    mock_payload[0] = (uint8_t)(raw_bus_speed_cw & 0xFFU);
    mock_payload[1] = (uint8_t)((raw_bus_speed_cw >> 8U) & 0xFFU);

    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, mock_payload, STS_DATA_LEN_16BIT, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_READ16_ACK_LEN;

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_GetPresentSpeed(&test_servo, &actual_speed));
    TEST_ASSERT_EQUAL_INT16(-1500, actual_speed);
}

void test_STS_SetTargetAcceleration_Success(void) {
    const uint8_t target_accel = 50U; 
    
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, NULL, PAYLOAD_LEN_NONE, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_WRITE_ACK_LEN;

    sts_result_t res = STS_SetTargetAcceleration(&test_servo, target_accel);

    TEST_ASSERT_EQUAL_INT(STS_OK, res);
    assert_single_write8(EXPECTED_REG_ACCELERATION, 0x32U);
}

void test_STS_SetTargetAcceleration_Out_Of_Range(void) {
    const uint16_t out_of_range_accel = STS_MAX_ACCELERATION + 1U;

    sts_result_t res = STS_SetTargetAcceleration(&test_servo, (uint8_t)out_of_range_accel);

    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, res);
}

void test_STS_SetTargetAcceleration_Rejects_Value_Wider_Than_8_Bits(void) {
    const uint32_t wide_accel     = 0x00000132U; /* 306: the low 8 bits are 50, a valid acceleration */
    const int32_t  negative_accel = -131022;     /* 0xFFFE0032 once unsigned: the low 16 bits are 50 */

    arm_no_effect_check();
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetTargetAcceleration(&test_servo, wide_accel));
    assert_no_effect();

    arm_no_effect_check();
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM,
                          STS_SetTargetAcceleration(&test_servo, (uint32_t)negative_accel));
    assert_no_effect();
}

void test_STS_SetTargetSpeed_Max_Boundary(void) {
    const uint16_t max_speed = STS_MAX_SPEED; 
    
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, NULL, PAYLOAD_LEN_NONE, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_WRITE_ACK_LEN;

    sts_result_t res = STS_SetTargetSpeed(&test_servo, max_speed, STS_DIR_CCW);

    TEST_ASSERT_EQUAL_INT(STS_OK, res);
    assert_single_write16(EXPECTED_REG_GOAL_SPEED, 0x0C01U);
}

void test_STS_SetTargetAcceleration_Max_Boundary(void) {
    const uint8_t max_accel = STS_MAX_ACCELERATION; 
    
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, NULL, PAYLOAD_LEN_NONE, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_WRITE_ACK_LEN;

    sts_result_t res = STS_SetTargetAcceleration(&test_servo, max_accel);

    TEST_ASSERT_EQUAL_INT(STS_OK, res);
    assert_single_write8(EXPECTED_REG_ACCELERATION, 0x96U);
}

void test_STS_SetTargetSpeed_Min_Boundary(void) {
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, NULL, PAYLOAD_LEN_NONE, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_WRITE_ACK_LEN;

    sts_result_t res = STS_SetTargetSpeed(&test_servo, 0U, STS_DIR_CCW);

    TEST_ASSERT_EQUAL_INT(STS_OK, res);
    assert_single_write16(EXPECTED_REG_GOAL_SPEED, 0x0000U);
}

void test_STS_SetTargetAcceleration_Min_Boundary(void) {
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, NULL, PAYLOAD_LEN_NONE, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_WRITE_ACK_LEN;

    sts_result_t res = STS_SetTargetAcceleration(&test_servo, 0U);

    TEST_ASSERT_EQUAL_INT(STS_OK, res);
}

/* The named "no limit" values are the register's 0. */
void test_STS_No_Limit_Constants_Send_Zero(void) {
    queue_write_ack();
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTargetSpeed(&test_servo, STS_SPEED_NO_LIMIT, STS_DIR_CCW));
    assert_single_write16(EXPECTED_REG_GOAL_SPEED, 0x0000U);

    memset(&dummy_uart_port, 0, sizeof(dummy_uart_port));
    queue_write_ack();
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTargetAcceleration(&test_servo, STS_ACCEL_NO_RAMP));
    assert_single_write8(EXPECTED_REG_ACCELERATION, 0x00U);
}

void test_STS_SetTargetSpeed_Reverse_Direction_Allowed(void) {
    const uint16_t valid_speed = 1000U; 
    
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, NULL, PAYLOAD_LEN_NONE, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_WRITE_ACK_LEN;

    sts_result_t res = STS_SetTargetSpeed(&test_servo, valid_speed, STS_DIR_CW);

    TEST_ASSERT_EQUAL_INT(STS_OK, res);
    assert_single_write16(EXPECTED_REG_GOAL_SPEED, 0x83E8U);
}

void test_STS_SetTargetSpeed_Max_Reverse_Allowed(void) {
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, NULL, PAYLOAD_LEN_NONE, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_WRITE_ACK_LEN;

    sts_result_t res = STS_SetTargetSpeed(&test_servo, STS_MAX_SPEED, STS_DIR_CW);

    TEST_ASSERT_EQUAL_INT(STS_OK, res);
    assert_single_write16(EXPECTED_REG_GOAL_SPEED, 0x8C01U);
}

void test_STS_SetOperatingMode_Null_Guard(void) {
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, STS_SetOperatingMode(NULL, STS_MODE_POSITION));
}

void test_STS_SetOperatingMode_Success(void) {
    queue_mode_and_write_replies(EXPECTED_LOCK_CLOSED, STS_STATUS_OK);

    sts_result_t res = STS_SetOperatingMode(&test_servo, STS_MODE_SPEED);

    TEST_ASSERT_EQUAL_INT(STS_OK, res);
}

void test_STS_SetOperatingMode_Invalid_Mode(void) {
    sts_operating_mode_t invalid_mode = (sts_operating_mode_t)4U;

    sts_result_t res = STS_SetOperatingMode(&test_servo, invalid_mode);

    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, res);
}

/* The Arm build stores the mode enum in one byte: each of these arrived as a valid mode. */
void test_STS_SetOperatingMode_Rejects_Value_Wider_Than_8_Bits(void) {
    const uint32_t wide_modes[] = { 0x100U, 0x103U, 0x10001U, 0xFFFFFF00U };

    for (uint32_t i = 0U; i < sizeof(wide_modes) / sizeof(wide_modes[0]); i++) {
        arm_no_effect_check();
        TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetOperatingMode(&test_servo, wide_modes[i]));
        assert_no_effect();

        arm_no_effect_check();
        TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetOperatingModeVerified(&test_servo, wide_modes[i]));
        assert_no_effect();
    }
}

/* Each mode but PWM reaches the servo as its own value: the lock is read, then one WRITE8 to 0x21, whole packet pinned.
 * PWM mode takes two writes and has its own tests. */
void test_STS_SetOperatingMode_Writes_Each_Mode(void) {
    static const struct { const char *name; sts_operating_mode_t mode; uint8_t wire_value; } cases[] = {
        {"position", STS_MODE_POSITION, 0x00U}, {"speed", STS_MODE_SPEED, 0x01U}, {"step", STS_MODE_STEP, 0x03U},
    };

    for (uint32_t i = 0U; i < (uint32_t)(sizeof(cases) / sizeof(cases[0])); i++) {
        const uint8_t value = cases[i].wire_value;
        const uint8_t expected[EXPECTED_WRITE8_PACKET_LEN] = {
            EXPECTED_HEADER_BYTE, EXPECTED_HEADER_BYTE, TEST_VALID_ID, EXPECTED_WRITE8_LEN_BYTE,
            EXPECTED_INST_WRITE, EXPECTED_REG_OPERATION_MODE, value,
            (uint8_t)~(TEST_VALID_ID + EXPECTED_WRITE8_LEN_BYTE + EXPECTED_INST_WRITE + EXPECTED_REG_OPERATION_MODE + value)
        };

        memset(&dummy_uart_port, 0, sizeof(dummy_uart_port));
        queue_mode_and_write_replies(EXPECTED_LOCK_CLOSED, STS_STATUS_OK);

        TEST_ASSERT_EQUAL_INT_MESSAGE(STS_OK, STS_SetOperatingMode(&test_servo, cases[i].mode), cases[i].name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(2U, dummy_uart_port.tx_call_count, cases[i].name);
        TEST_ASSERT_EQUAL_UINT16_MESSAGE(EXPECTED_WRITE8_PACKET_LEN, dummy_uart_port.tx_len, cases[i].name);
        TEST_ASSERT_EQUAL_HEX8_ARRAY_MESSAGE(expected, dummy_uart_port.tx_buffer, EXPECTED_WRITE8_PACKET_LEN, cases[i].name);
    }
}

/* ==========================================================================
 * PWM & STEP COMMANDS
 * ========================================================================== */

void test_STS_PWM_Step_Null_Guards(void) {
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, STS_SetTargetPWM(NULL, TARGET_VALID_PWM_CCW, STS_DIR_CCW));
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, STS_SetTargetStep(NULL, TARGET_VALID_STEP_CCW, STS_DIR_CW, MOVE_LIMIT, MOVE_RAMP));
}

void test_STS_SetTargetPWM_Out_Of_Range(void) {
    const uint16_t out_of_range_pwm = STS_MAX_PWM + 1U;
    arm_no_effect_check();
    sts_result_t res = STS_SetTargetPWM(&test_servo, out_of_range_pwm, STS_DIR_CCW);
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, res);
    assert_no_effect();
}

void test_STS_SetTargetStep_Out_Of_Range(void) {
    const uint16_t out_of_range_step = STS_MAX_STEP + 1U;
    arm_no_effect_check();
    sts_result_t res = STS_SetTargetStep(&test_servo, out_of_range_step, STS_DIR_CCW, MOVE_LIMIT, MOVE_RAMP);
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, res);
    assert_no_effect();
}

void test_STS_SetTargetPWM_Rejects_Value_Wider_Than_16_Bits(void) {
    const uint32_t wide_pwm     = 0x000101F4U; /* 66036: the low 16 bits are 500, a valid PWM value */
    const int32_t  negative_pwm = -130572;     /* 0xFFFE01F4 once unsigned: the low 16 bits are 500 */

    arm_no_effect_check();
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetTargetPWM(&test_servo, wide_pwm, STS_DIR_CCW));
    assert_no_effect();

    arm_no_effect_check();
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetTargetPWM(&test_servo, (uint32_t)negative_pwm, STS_DIR_CCW));
    assert_no_effect();
}

void test_STS_SetTargetStep_Rejects_Value_Wider_Than_16_Bits(void) {
    const uint32_t wide_step     = 0x00010064U; /* 65636: the low 16 bits are 100, a valid step count */
    const int32_t  negative_step = -130972;     /* 0xFFFE0064 once unsigned: the low 16 bits are 100 */

    arm_no_effect_check();
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetTargetStep(&test_servo, wide_step, STS_DIR_CCW, MOVE_LIMIT, MOVE_RAMP));
    assert_no_effect();

    arm_no_effect_check();
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetTargetStep(&test_servo, (uint32_t)negative_step, STS_DIR_CCW, MOVE_LIMIT, MOVE_RAMP));
    assert_no_effect();
}

/* Out-of-enum directions were truncated into the direction bit: 2 moved CCW, 3 moved CW.
 * 256 to 0x10001 have 0 or 1 in their low 8 or 16 bits, so a check on a narrowed value would pass them. */
void test_STS_Direction_Outside_Enum_Rejected(void) {
    const uint32_t bad_dirs[] = { 2U, 3U, 0xFFFFFFFFU, 0x100U, 0x101U, 0x10000U, 0x10001U };

    for (uint32_t i = 0U; i < sizeof(bad_dirs) / sizeof(bad_dirs[0]); i++) {
        arm_no_effect_check();
        TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetTargetSpeed(&test_servo, 1000U, bad_dirs[i]));
        assert_no_effect();

        arm_no_effect_check();
        TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetTargetPWM(&test_servo, TARGET_VALID_PWM_CCW, bad_dirs[i]));
        assert_no_effect();

        arm_no_effect_check();
        TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetTargetStep(&test_servo, TARGET_VALID_STEP_CCW, bad_dirs[i], MOVE_LIMIT, MOVE_RAMP));
        assert_no_effect();
    }
}

void test_STS_SetTargetPWM_Success(void) {
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, NULL, PAYLOAD_LEN_NONE, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_WRITE_ACK_LEN;

    sts_result_t res = STS_SetTargetPWM(&test_servo, TARGET_VALID_PWM_CCW, STS_DIR_CW);
    TEST_ASSERT_EQUAL_INT(STS_OK, res);
    assert_single_write16(EXPECTED_REG_GOAL_PWM, 0x01F4U);
}

void test_STS_SetTargetStep_Success(void) {
    queue_mode_and_write_replies(STS_MODE_STEP, STS_STATUS_OK);
    sts_result_t res = STS_SetTargetStep(&test_servo, TARGET_VALID_STEP_CCW, STS_DIR_CCW, MOVE_LIMIT, MOVE_RAMP);
    TEST_ASSERT_EQUAL_INT(STS_OK, res);
    assert_last_move(0x61A8U, MOVE_LIMIT, MOVE_RAMP);
}

void test_STS_SetTargetStep_Reverse_Direction(void) {
    queue_mode_and_write_replies(STS_MODE_STEP, STS_STATUS_OK);
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTargetStep(&test_servo, TARGET_VALID_STEP_CCW, STS_DIR_CW, MOVE_LIMIT, MOVE_RAMP));
    assert_last_move(0xE1A8U, MOVE_LIMIT, MOVE_RAMP);
}

void test_STS_SetTargetPWM_Max_Boundary(void) {
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, NULL, PAYLOAD_LEN_NONE, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_WRITE_ACK_LEN;

    sts_result_t res = STS_SetTargetPWM(&test_servo, STS_MAX_PWM, STS_DIR_CCW);
    TEST_ASSERT_EQUAL_INT(STS_OK, res);
    assert_single_write16(EXPECTED_REG_GOAL_PWM, 0x07E8U);
}

void test_STS_SetTargetStep_Max_Boundary(void) {
    queue_mode_and_write_replies(STS_MODE_STEP, STS_STATUS_OK);
    sts_result_t res = STS_SetTargetStep(&test_servo, STS_MAX_STEP, STS_DIR_CCW, MOVE_LIMIT, MOVE_RAMP);
    TEST_ASSERT_EQUAL_INT(STS_OK, res);
    assert_last_move(0x7FFFU, MOVE_LIMIT, MOVE_RAMP);
}

void test_STS_SetTargetPWM_Max_Reverse(void) {
    queue_write_ack();

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTargetPWM(&test_servo, STS_MAX_PWM, STS_DIR_CW));
    assert_single_write16(EXPECTED_REG_GOAL_PWM, 0x03E8U);
}

void test_STS_SetTargetStep_Max_Reverse(void) {
    queue_mode_and_write_replies(STS_MODE_STEP, STS_STATUS_OK);
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTargetStep(&test_servo, STS_MAX_STEP, STS_DIR_CW, MOVE_LIMIT, MOVE_RAMP));
    assert_last_move(0xFFFFU, MOVE_LIMIT, MOVE_RAMP);
}

void test_STS_SetTargetPWM_Zero_Boundary(void) {
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, NULL, PAYLOAD_LEN_NONE, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_WRITE_ACK_LEN;

    sts_result_t res = STS_SetTargetPWM(&test_servo, TARGET_ZERO, STS_DIR_CCW);
    TEST_ASSERT_EQUAL_INT(STS_OK, res);
    assert_single_write16(EXPECTED_REG_GOAL_PWM, 0x0000U);

    memset(&dummy_uart_port, 0, sizeof(dummy_uart_port));
    queue_write_ack();
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTargetPWM(&test_servo, TARGET_ZERO, STS_DIR_CW));
    assert_single_write16(EXPECTED_REG_GOAL_PWM, 0x0000U);
}

void test_STS_SetTargetStep_Zero_Boundary(void) {
    queue_mode_and_write_replies(STS_MODE_STEP, STS_STATUS_OK);
    sts_result_t res = STS_SetTargetStep(&test_servo, TARGET_ZERO, STS_DIR_CCW, MOVE_LIMIT, MOVE_RAMP);
    TEST_ASSERT_EQUAL_INT(STS_OK, res);
    assert_last_move(0x0000U, MOVE_LIMIT, MOVE_RAMP);
}

/* ==========================================================================
 * TORQUE LIMIT COMMAND TESTS
 * ========================================================================== */

void test_STS_SetTorqueLimit_Null_Guard(void) {
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, STS_SetTorqueLimit(NULL, TARGET_VALID_TORQUE_LIMIT));
}

void test_STS_SetTorqueLimit_Out_Of_Range(void) {
    const uint16_t out_of_range_torque = STS_MAX_TORQUE + 1U;
    sts_result_t res = STS_SetTorqueLimit(&test_servo, out_of_range_torque);
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, res);
}

void test_STS_SetTorqueLimit_Rejects_Value_Wider_Than_16_Bits(void) {
    const uint32_t wide_limit     = 0x000101F4U; /* 66036: the low 16 bits are 500, a valid limit */
    const int32_t  negative_limit = -130572;     /* 0xFFFE01F4 once unsigned: the low 16 bits are 500 */

    arm_no_effect_check();
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetTorqueLimit(&test_servo, wide_limit));
    assert_no_effect();

    arm_no_effect_check();
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetTorqueLimit(&test_servo, (uint32_t)negative_limit));
    assert_no_effect();
}

void test_STS_SetTorqueLimit_Success(void) {
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, NULL, PAYLOAD_LEN_NONE, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_WRITE_ACK_LEN;

    sts_result_t res = STS_SetTorqueLimit(&test_servo, TARGET_VALID_TORQUE_LIMIT);
    TEST_ASSERT_EQUAL_INT(STS_OK, res);
    assert_single_write16(EXPECTED_REG_TORQUE_LIMIT, 0x01F4U);
}

void test_STS_SetTorqueLimit_Max_Boundary(void) {
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, NULL, PAYLOAD_LEN_NONE, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_WRITE_ACK_LEN;

    sts_result_t res = STS_SetTorqueLimit(&test_servo, STS_MAX_TORQUE);
    TEST_ASSERT_EQUAL_INT(STS_OK, res);
    assert_single_write16(EXPECTED_REG_TORQUE_LIMIT, 0x03E8U);
}

void test_STS_SetTorqueLimit_Zero_Boundary(void) {
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, NULL, PAYLOAD_LEN_NONE, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_WRITE_ACK_LEN;

    sts_result_t res = STS_SetTorqueLimit(&test_servo, TARGET_ZERO);
    TEST_ASSERT_EQUAL_INT(STS_OK, res);
}

/* ==========================================================================
 * STS TELEMETRY TESTS
 * ========================================================================== */

void test_STS_Telemetry_Null_Guards(void) {
    uint8_t dummy_u8 = 0;
    int16_t dummy_s16 = 0;

    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, STS_GetPresentLoad(NULL, &dummy_s16));
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, STS_GetPresentVoltage(NULL, &dummy_u8));
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, STS_GetPresentTemperature(NULL, &dummy_u8));
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, STS_GetMovingStatus(NULL, &dummy_u8));

    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, STS_GetPresentLoad(&test_servo, NULL));
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, STS_GetPresentVoltage(&test_servo, NULL));
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, STS_GetPresentTemperature(&test_servo, NULL));
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, STS_GetMovingStatus(&test_servo, NULL));
}

void test_STS_GetPresentLoad_Success(void) {
    int16_t actual_load = 0;
    uint8_t mock_payload[PAYLOAD_LEN_2_BYTES];

    //  Test Positive Load (CCW / Bit 10 = 1)
    const uint16_t raw_bus_load_ccw = 0x07E8U; // Magnitude 1000 + Bit 10 Set
    
    mock_payload[0] = (uint8_t)(raw_bus_load_ccw & 0xFFU);
    mock_payload[1] = (uint8_t)((raw_bus_load_ccw >> 8U) & 0xFFU);
    
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, mock_payload, PAYLOAD_LEN_2_BYTES, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_READ16_ACK_LEN;

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_GetPresentLoad(&test_servo, &actual_load));
    TEST_ASSERT_EQUAL_INT16(1000, actual_load);

    // Test Negative Load (CW / Bit 10 = 0)
    const uint16_t raw_bus_load_cw = 0x03E8U; // Magnitude 1000 + Bit 10 Cleared
    
    mock_payload[0] = (uint8_t)(raw_bus_load_cw & 0xFFU);
    mock_payload[1] = (uint8_t)((raw_bus_load_cw >> 8U) & 0xFFU);
    
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, mock_payload, PAYLOAD_LEN_2_BYTES, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_READ16_ACK_LEN;

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_GetPresentLoad(&test_servo, &actual_load));
    TEST_ASSERT_EQUAL_INT16(-1000, actual_load);
}

void test_STS_GetPresentVoltage_Success(void) {
    uint8_t voltage_out = 0;
    const uint8_t mock_payload[PAYLOAD_LEN_1_BYTE] = {TEST_MOCK_VOLTAGE_VAL}; 
    
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, mock_payload, PAYLOAD_LEN_1_BYTE, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_READ8_ACK_LEN;

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_GetPresentVoltage(&test_servo, &voltage_out));
    TEST_ASSERT_EQUAL_UINT8(TEST_MOCK_VOLTAGE_VAL, voltage_out);
}

void test_STS_GetPresentTemperature_Success(void) {
    uint8_t temp_out = 0;
    const uint8_t mock_payload[PAYLOAD_LEN_1_BYTE] = {TEST_MOCK_TEMP_VAL}; 
    
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, mock_payload, PAYLOAD_LEN_1_BYTE, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_READ8_ACK_LEN;

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_GetPresentTemperature(&test_servo, &temp_out));
    TEST_ASSERT_EQUAL_UINT8(TEST_MOCK_TEMP_VAL, temp_out);
}

void test_STS_GetMovingStatus_Success(void) {
    uint8_t status_out = TEST_SENTINEL_MAX_U8;
    const uint8_t mock_payload[PAYLOAD_LEN_1_BYTE] = {TEST_MOCK_STATUS_STOPPED}; 
    
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, mock_payload, PAYLOAD_LEN_1_BYTE, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = EXPECTED_READ8_ACK_LEN;

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_GetMovingStatus(&test_servo, &status_out));
    TEST_ASSERT_EQUAL_UINT8(TEST_MOCK_STATUS_STOPPED, status_out);
}

static void queue_flagged_reply(uint8_t status, uint16_t raw, uint16_t len) {
    const uint8_t data[PAYLOAD_LEN_2_BYTES] = { (uint8_t)(raw & 0xFFU), (uint8_t)(raw >> 8U) };
    simulate_servo_response(TEST_VALID_ID, status, data, len, dummy_uart_port.rx_buffer);
    dummy_uart_port.rx_len = (uint16_t)(EXPECTED_WRITE_ACK_LEN + len);
}

/* A servo that flags a fault still sends its values. Each has to arrive, and so has the news of the fault. */
void test_STS_Telemetry_Value_Comes_With_Fault_Flag(void) {
    uint16_t position = 0U;
    int16_t  speed    = 0;
    int16_t  load     = 0;
    uint8_t  value    = 0U;

    /* The register and its bits as numbered in Feetech's table. */
    TEST_ASSERT_EQUAL_HEX8(0x41U, STS_REG_STATUS_ERROR);
    TEST_ASSERT_EQUAL_HEX8(0x01U, STS_BIT_ERR_VOLTAGE);
    TEST_ASSERT_EQUAL_HEX8(0x02U, STS_BIT_ERR_ANGLE_SENSOR);
    TEST_ASSERT_EQUAL_HEX8(0x04U, STS_BIT_ERR_OVERHEAT);
    TEST_ASSERT_EQUAL_HEX8(0x08U, STS_BIT_ERR_OVERCURRENT);
    TEST_ASSERT_EQUAL_HEX8(0x20U, STS_BIT_ERR_OVERLOAD);

    queue_flagged_reply(STS_BIT_ERR_VOLTAGE, 2003U, PAYLOAD_LEN_2_BYTES);
    TEST_ASSERT_EQUAL_INT(STS_ERR_HARDWARE, STS_GetPresentPosition(&test_servo, &position));
    TEST_ASSERT_EQUAL_UINT16(2003U, position);

    queue_flagged_reply(STS_BIT_ERR_ANGLE_SENSOR, 3001U | STS_SPEED_DIRECTION_BIT, PAYLOAD_LEN_2_BYTES);
    TEST_ASSERT_EQUAL_INT(STS_ERR_HARDWARE, STS_GetPresentSpeed(&test_servo, &speed));
    TEST_ASSERT_EQUAL_INT16(-3001, speed);

    queue_flagged_reply(STS_BIT_ERR_OVERCURRENT, 300U | STS_LOAD_DIRECTION_BIT, PAYLOAD_LEN_2_BYTES);
    TEST_ASSERT_EQUAL_INT(STS_ERR_HARDWARE, STS_GetPresentLoad(&test_servo, &load));
    TEST_ASSERT_EQUAL_INT16(300, load);

    queue_flagged_reply(STS_BIT_ERR_OVERLOAD, TEST_MOCK_VOLTAGE_VAL, PAYLOAD_LEN_1_BYTE);
    TEST_ASSERT_EQUAL_INT(STS_ERR_HARDWARE, STS_GetPresentVoltage(&test_servo, &value));
    TEST_ASSERT_EQUAL_UINT8(TEST_MOCK_VOLTAGE_VAL, value);

    queue_flagged_reply(STS_BIT_ERR_OVERHEAT, TEST_MOCK_TEMP_OVERHEAT_VAL, PAYLOAD_LEN_1_BYTE);
    TEST_ASSERT_EQUAL_INT(STS_ERR_HARDWARE, STS_GetPresentTemperature(&test_servo, &value));
    TEST_ASSERT_EQUAL_UINT8(TEST_MOCK_TEMP_OVERHEAT_VAL, value);

    queue_flagged_reply(0x10U, 1U, PAYLOAD_LEN_1_BYTE);   /* a bit without a name is a fault too */
    TEST_ASSERT_EQUAL_INT(STS_ERR_HARDWARE, STS_GetMovingStatus(&test_servo, &value));
    TEST_ASSERT_EQUAL_UINT8(1U, value);
}

/* ==========================================================================
 * ID AND LOCK: ARGUMENTS
 * ========================================================================== */

void test_STS_SetID_Null_Guard(void) {
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, STS_SetID(NULL, TEST_MOCK_NEW_ID));
}

void test_STS_SetID_Out_Of_Range(void) {
    const uint8_t invalid_id = STS_ID_BROADCAST_SYNC + 1U;
    
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetID(&test_servo, invalid_id));
}

/* A servo given the broadcast ID would act on every broadcast and could no longer be addressed alone. */
void test_STS_SetID_Rejects_Broadcast_ID(void) {
    arm_no_effect_check();
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetID(&test_servo, STS_ID_BROADCAST_SYNC));
    assert_no_effect();
}

/* From a broadcast handle the ID write would renumber every servo on the bus. */
void test_STS_SetID_Rejects_Broadcast_Handle(void) {
    const uint8_t handles[] = { STS_ID_BROADCAST_SYNC, STS_ID_BROADCAST_ASYNC };

    for (uint32_t i = 0U; i < sizeof(handles); i++) {
        test_servo.id = handles[i];
        arm_no_effect_check();
        TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetID(&test_servo, TEST_MOCK_NEW_ID));
        assert_no_effect();
    }
    test_servo.id = TEST_VALID_ID;
}

/* The ID and the lock have their own functions: no other write reaches 0x05 or 0x37, from any handle, not even as the
 * second byte of a 16-bit write. */
void test_STS_Write_Refuses_The_ID_And_The_Lock(void) {
    const uint8_t handles[] = { TEST_VALID_ID, STS_ID_BROADCAST_SYNC, STS_ID_BROADCAST_ASYNC };
    const uint8_t targets[] = { EXPECTED_REG_ID, EXPECTED_REG_LOCK };

    for (uint32_t i = 0U; i < sizeof(handles) * sizeof(targets); i++) {
        const uint8_t reg = targets[i % sizeof(targets)];
        test_servo.id = handles[i / sizeof(targets)];
        arm_no_effect_check();
        TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_Write8(&test_servo, reg, TEST_MOCK_NEW_ID));
        TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_Write16(&test_servo, reg, TEST_MOCK_NEW_ID));
        TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_Write16(&test_servo, (uint8_t)(reg - 1U), TEST_MOCK_NEW_ID << 8U));
        TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_Write8Verified(&test_servo, reg, TEST_MOCK_NEW_ID));
        TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_Write16Verified(&test_servo, reg, TEST_MOCK_NEW_ID));
        TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_Write16Verified(&test_servo, (uint8_t)(reg - 1U), TEST_MOCK_NEW_ID << 8U));
        assert_no_effect();
    }
}

void test_STS_SetID_Rejects_Value_Wider_Than_8_Bits(void) {
    const uint32_t wide_id     = 0x00000105U; /* 261: the low 8 bits are 5, a valid ID */
    const int32_t  negative_id = -131067;     /* 0xFFFE0005 once unsigned: the low 16 bits are 5 */

    arm_no_effect_check();
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetID(&test_servo, wide_id));
    assert_no_effect();

    arm_no_effect_check();
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetID(&test_servo, (uint32_t)negative_id));
    assert_no_effect();
}

/* ==========================================================================
 * SCRIPTED TRANSPORT SELF-TESTS
 * ========================================================================== */

#define SCRIPT_CAP_SMALL            2U
#define SCRIPT_TX_LIMIT             300U      /* Required default cap, written independently of the harness */
#define SCRIPT_CAP_ABOVE_LIMIT      1000U
#define SCRIPT_QUEUE_CAPACITY       256U
#define SCRIPT_QUEUE_FIRST_FILL     200U
#define SCRIPT_WRAP_INDEX           256U      /* First transmit index a uint8_t cannot hold */
#define SCRIPT_LONG_STEPS           (SCRIPT_WRAP_INDEX + 2U)

static mock_script_t script;
static uint8_t script_ack[EXPECTED_WRITE_ACK_LEN];
static uint8_t script_bulk[SCRIPT_QUEUE_FIRST_FILL];
static mock_step_t script_long_steps[SCRIPT_LONG_STEPS];
static const uint8_t script_alt_reply[] = {0x55U, 0x66U, 0x77U, 0x88U};
static uint32_t script_fail_count;
static const char *script_fail_reason;

static void record_fail(const char *reason) {
    script_fail_count++;
    script_fail_reason = reason;
}

/* Rebinds the fixture bus to the scripted transport; the servo stays at TEST_VALID_ID. */
static void use_script(const mock_step_t *steps, uint16_t step_count) {
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, NULL, PAYLOAD_LEN_NONE, script_ack);
    mock_script_reset(&script, steps, step_count);
    (void)STS_Bus_Init(&test_bus, &script, mock_script_tx, mock_script_rx, mock_get_tick);
    test_bus.flush_rx = mock_script_flush;
    script_fail_count = 0U;
    script_fail_reason = NULL;
}

/* Sends n one-byte packets straight to the transport and checks every one is accepted. */
static void send_accepted_packets(uint32_t n) {
    const uint8_t packet[] = { TEST_DATA_BYTE };
    for (uint32_t i = 0U; i < n; i++) {
        TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_tx(&test_bus, packet, sizeof(packet)));
    }
}

void test_Mock_Script_Reply_Arrives_At_Its_Transmit(void) {
    const mock_step_t steps[] = { {NULL, 0U, STS_OK}, {script_ack, sizeof(script_ack), STS_OK} };
    use_script(steps, 2U);

    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, STS_servo_ping(&test_servo));
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_servo_ping(&test_servo));
}

void test_Mock_Script_Reply_Order_Reversed(void) {
    const mock_step_t steps[] = { {script_ack, sizeof(script_ack), STS_OK}, {NULL, 0U, STS_OK} };
    use_script(steps, 2U);

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_servo_ping(&test_servo));
    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, STS_servo_ping(&test_servo));
}

void test_Mock_Script_Consumes_Exactly_What_It_Returns(void) {
    const mock_step_t steps[] = { {script_ack, sizeof(script_ack), STS_OK},
                                  {script_ack, sizeof(script_ack), STS_OK} };
    use_script(steps, 2U);

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_servo_ping(&test_servo));
    TEST_ASSERT_EQUAL_UINT16(0U, script.queue_len);
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_servo_ping(&test_servo));
    TEST_ASSERT_EQUAL_UINT16(0U, script.queue_len);
}

void test_Mock_Script_Uneven_Reads_Return_Every_Byte(void) {
    const uint8_t reply[] = {0x11U, 0x22U, 0x33U, 0x44U};
    const mock_step_t steps[] = { {reply, sizeof(reply), STS_OK} };
    const uint8_t packet[] = { TEST_DATA_BYTE };
    uint8_t first[1];
    uint8_t rest[3];
    use_script(steps, 1U);

    TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_tx(&test_bus, packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_rx(&test_bus, first, sizeof(first), TEST_TIMEOUT_MS));
    TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_rx(&test_bus, rest, sizeof(rest), TEST_TIMEOUT_MS));

    TEST_ASSERT_EQUAL_HEX8(reply[0], first[0]);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(&reply[1], rest, sizeof(rest));
    TEST_ASSERT_EQUAL_UINT16(0U, script.queue_len);
}

void test_Mock_Script_No_Reply_Past_End(void) {
    const mock_step_t steps[] = { {script_ack, sizeof(script_ack), STS_OK} };
    use_script(steps, 1U);

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_servo_ping(&test_servo));
    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, STS_servo_ping(&test_servo));
    TEST_ASSERT_EQUAL_UINT32(2U, script.tx_count);
}

void test_Mock_Script_Lost_Reply_Ignores_Length(void) {
    const mock_step_t steps[] = { {NULL, sizeof(script_ack), STS_OK} };
    const uint8_t packet[] = { TEST_DATA_BYTE };
    use_script(steps, 1U);

    TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_tx(&test_bus, packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_UINT16(0U, script.queue_len);
}

void test_Mock_Script_Transmit_Injection_Hits_Chosen_Transmit(void) {
    const mock_step_t steps[] = { {script_ack, sizeof(script_ack), STS_ERR_TX_FAIL},
                                  {script_ack, sizeof(script_ack), STS_OK} };
    use_script(steps, 2U);

    TEST_ASSERT_EQUAL_INT(STS_ERR_TX_FAIL, STS_servo_ping(&test_servo));
    TEST_ASSERT_EQUAL_UINT16(0U, script.queue_len);
    TEST_ASSERT_EQUAL_UINT32(0U, script.rx_count);

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_servo_ping(&test_servo));
    TEST_ASSERT_EQUAL_UINT32(2U, script.tx_count);
}

void test_Mock_Script_Transmit_Injection_Returns_Chosen_Code(void) {
    const mock_step_t steps[] = { {script_ack, sizeof(script_ack), STS_OK},
                                  {script_ack, sizeof(script_ack), STS_ERR_BUSY},
                                  {script_ack, sizeof(script_ack), STS_OK} };
    use_script(steps, 3U);

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_servo_ping(&test_servo));
    TEST_ASSERT_EQUAL_INT(STS_ERR_BUSY, STS_servo_ping(&test_servo));
    TEST_ASSERT_EQUAL_UINT16(0U, script.queue_len);
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_servo_ping(&test_servo));
}

void test_Mock_Script_Receive_Injection_Hits_Chosen_Call(void) {
    const mock_step_t steps[] = { {script_ack, sizeof(script_ack), STS_OK},
                                  {script_ack, sizeof(script_ack), STS_OK} };
    use_script(steps, 2U);
    script.discard_on_tx  = 1U;
    script.rx_fail_call   = 2U;
    script.rx_fail_result = STS_ERR_RX_FAIL;

    TEST_ASSERT_EQUAL_INT(STS_ERR_RX_FAIL, STS_servo_ping(&test_servo));
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_servo_ping(&test_servo));
    TEST_ASSERT_EQUAL_UINT32(4U, script.rx_count);
}

void test_Mock_Script_Receive_Injection_On_Empty_Queue(void) {
    uint8_t rx[STS_PKT_FIXED_TOTAL];
    use_script(NULL, 0U);
    script.rx_fail_call   = 1U;
    script.rx_fail_result = STS_ERR_BUSY;

    TEST_ASSERT_EQUAL_INT(STS_ERR_BUSY, mock_script_rx(&test_bus, rx, sizeof(rx), TEST_TIMEOUT_MS));
    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, mock_script_rx(&test_bus, rx, sizeof(rx), TEST_TIMEOUT_MS));
    TEST_ASSERT_EQUAL_UINT32(2U, script.rx_count);
}

void test_Mock_Script_Receive_Injection_Keeps_Queued_Bytes(void) {
    const mock_step_t steps[] = { {script_ack, sizeof(script_ack), STS_OK} };
    const uint8_t packet[] = { TEST_DATA_BYTE };
    uint8_t rx[STS_PKT_FIXED_TOTAL];
    use_script(steps, 1U);
    script.rx_fail_call   = 1U;
    script.rx_fail_result = STS_ERR_RX_FAIL;

    TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_tx(&test_bus, packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_INT(STS_ERR_RX_FAIL, mock_script_rx(&test_bus, rx, sizeof(rx), TEST_TIMEOUT_MS));
    TEST_ASSERT_EQUAL_UINT16(sizeof(script_ack), script.queue_len);
    TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_rx(&test_bus, rx, sizeof(rx), TEST_TIMEOUT_MS));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(script_ack, rx, sizeof(rx));
}

void test_Mock_Script_Failed_Transmit_Is_Logged(void) {
    const mock_step_t steps[] = { {NULL, 0U, STS_ERR_TX_FAIL} };
    const uint8_t packet[] = { TEST_DATA_BYTE };
    use_script(steps, 1U);

    TEST_ASSERT_EQUAL_INT(STS_ERR_TX_FAIL, mock_script_tx(&test_bus, packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_UINT32(EXACTLY_ONE_CALL, script.tx_count);
    TEST_ASSERT_EQUAL_UINT16(sizeof(packet), script.tx_log_len[0]);
    TEST_ASSERT_EQUAL_HEX8(TEST_DATA_BYTE, script.tx_log[0][0]);
}

void test_Mock_Script_Failed_Transmit_Discards_When_Set(void) {
    const mock_step_t steps[] = { {script_ack, sizeof(script_ack), STS_OK}, {NULL, 0U, STS_ERR_TX_FAIL} };
    const uint8_t packet[] = { TEST_DATA_BYTE };
    use_script(steps, 2U);
    script.discard_on_tx = 1U;

    TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_tx(&test_bus, packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_INT(STS_ERR_TX_FAIL, mock_script_tx(&test_bus, packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_UINT16(0U, script.queue_len);
}

void test_Mock_Script_Failed_Transmit_Keeps_Bytes_Without_Discard(void) {
    const mock_step_t steps[] = { {script_ack, sizeof(script_ack), STS_OK}, {NULL, 0U, STS_ERR_TX_FAIL} };
    const uint8_t packet[] = { TEST_DATA_BYTE };
    use_script(steps, 2U);

    TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_tx(&test_bus, packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_INT(STS_ERR_TX_FAIL, mock_script_tx(&test_bus, packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_UINT16(sizeof(script_ack), script.queue_len);
}

void test_Mock_Script_Flush_Empties_Queue_And_Counts(void) {
    const mock_step_t steps[] = { {script_ack, sizeof(script_ack), STS_OK} };
    const uint8_t packet[] = { TEST_DATA_BYTE };
    uint8_t rx[STS_PKT_FIXED_TOTAL];
    use_script(steps, 1U);

    TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_tx(&test_bus, packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_UINT16(sizeof(script_ack), script.queue_len);

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_Bus_FlushRx(&test_bus));
    TEST_ASSERT_EQUAL_UINT16(0U, script.queue_len);
    TEST_ASSERT_EQUAL_UINT32(EXACTLY_ONE_CALL, script.flush_count);
    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, mock_script_rx(&test_bus, rx, sizeof(rx), TEST_TIMEOUT_MS));
}

void test_Mock_Script_Repeated_Flushes_Keep_Counters_And_Schedule(void) {
    const mock_step_t steps[] = { {script_ack, sizeof(script_ack), STS_OK},
                                  {script_alt_reply, sizeof(script_alt_reply), STS_OK} };
    const uint8_t packet[] = { TEST_DATA_BYTE };
    uint8_t rx[STS_PKT_FIXED_TOTAL];
    use_script(steps, 2U);
    script.rx_fail_call   = 3U;
    script.rx_fail_result = STS_ERR_BUSY;

    TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_tx(&test_bus, packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_rx(&test_bus, rx, sizeof(rx), TEST_TIMEOUT_MS));
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_Bus_FlushRx(&test_bus));
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_Bus_FlushRx(&test_bus));
    TEST_ASSERT_EQUAL_UINT32(2U, script.flush_count);

    /* The next transmit gets the next step, and the receive schedule carries on across flushes. */
    TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_tx(&test_bus, packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_rx(&test_bus, rx, sizeof(rx), TEST_TIMEOUT_MS));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(script_alt_reply, rx, sizeof(rx));
    TEST_ASSERT_EQUAL_INT(STS_ERR_BUSY, mock_script_rx(&test_bus, rx, sizeof(rx), TEST_TIMEOUT_MS));

    TEST_ASSERT_EQUAL_UINT32(2U, script.tx_count);
    TEST_ASSERT_EQUAL_UINT32(3U, script.rx_count);
}

void test_Mock_Script_Timeout_Leaves_Queue(void) {
    const mock_step_t steps[] = { {script_ack, STS_PKT_FIXED_TOTAL, STS_OK} };
    const uint8_t packet[] = { TEST_DATA_BYTE };
    uint8_t rx[EXPECTED_WRITE_ACK_LEN];
    use_script(steps, 1U);

    TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_tx(&test_bus, packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, mock_script_rx(&test_bus, rx, sizeof(rx), TEST_TIMEOUT_MS));
    TEST_ASSERT_EQUAL_UINT16(STS_PKT_FIXED_TOTAL, script.queue_len);
    TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_rx(&test_bus, rx, STS_PKT_FIXED_TOTAL, TEST_TIMEOUT_MS));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(script_ack, rx, STS_PKT_FIXED_TOTAL);
}

void test_Mock_Script_Unread_Bytes_Persist_Without_Discard(void) {
    const mock_step_t steps[] = { {script_ack, sizeof(script_ack), STS_OK},
                                  {script_ack, sizeof(script_ack), STS_OK} };
    const uint8_t packet[] = { TEST_DATA_BYTE };
    uint8_t rx[STS_PKT_FIXED_TOTAL];
    use_script(steps, 2U);

    TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_tx(&test_bus, packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_rx(&test_bus, rx, sizeof(rx), TEST_TIMEOUT_MS));
    TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_tx(&test_bus, packet, sizeof(packet)));

    /* The first reply's last two bytes come out ahead of the second reply. */
    const uint8_t expected[STS_PKT_FIXED_TOTAL] = {script_ack[4], script_ack[5], script_ack[0], script_ack[1]};
    TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_rx(&test_bus, rx, sizeof(rx), TEST_TIMEOUT_MS));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, rx, sizeof(rx));
}

void test_Mock_Script_Discard_On_Transmit_Clears_Unread_Bytes(void) {
    const mock_step_t steps[] = { {script_ack, sizeof(script_ack), STS_OK},
                                  {script_ack, sizeof(script_ack), STS_OK} };
    const uint8_t packet[] = { TEST_DATA_BYTE };
    uint8_t rx[STS_PKT_FIXED_TOTAL];
    use_script(steps, 2U);
    script.discard_on_tx = 1U;

    TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_tx(&test_bus, packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_rx(&test_bus, rx, sizeof(rx), TEST_TIMEOUT_MS));
    TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_tx(&test_bus, packet, sizeof(packet)));

    TEST_ASSERT_EQUAL_UINT16(sizeof(script_ack), script.queue_len);
    TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_rx(&test_bus, rx, sizeof(rx), TEST_TIMEOUT_MS));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(script_ack, rx, sizeof(rx));
}

void test_Mock_Script_Reset_Installs_Default_Fail(void) {
    use_script(NULL, 0U);
    TEST_ASSERT_EQUAL_PTR(mock_script_default_fail, script.on_fail);
}

void test_Mock_Script_Cap_Hook_Fires_After_Cap(void) {
    const uint8_t packet[] = { TEST_DATA_BYTE };
    use_script(NULL, 0U);
    script.tx_cap  = SCRIPT_CAP_SMALL;
    script.on_fail = record_fail;

    send_accepted_packets(SCRIPT_CAP_SMALL);
    TEST_ASSERT_EQUAL_UINT32(0U, script_fail_count);

    TEST_ASSERT_EQUAL_INT(STS_ERR_TX_FAIL, mock_script_tx(&test_bus, packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_UINT32(EXACTLY_ONE_CALL, script_fail_count);
    TEST_ASSERT_EQUAL_STRING(MOCK_SCRIPT_FAIL_CAP, script_fail_reason);
    TEST_ASSERT_EQUAL_UINT32(SCRIPT_CAP_SMALL, script.tx_count);
}

void test_Mock_Script_Cap_Below_Limit_Is_Honoured(void) {
    const uint8_t packet[] = { TEST_DATA_BYTE };
    use_script(NULL, 0U);
    script.tx_cap  = SCRIPT_TX_LIMIT - 1U;
    script.on_fail = record_fail;

    send_accepted_packets(SCRIPT_TX_LIMIT - 1U);
    TEST_ASSERT_EQUAL_UINT32(0U, script_fail_count);

    TEST_ASSERT_EQUAL_INT(STS_ERR_TX_FAIL, mock_script_tx(&test_bus, packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_STRING(MOCK_SCRIPT_FAIL_CAP, script_fail_reason);
}

void test_Mock_Script_Default_Cap_Is_Limit(void) {
    const uint8_t packet[] = { TEST_DATA_BYTE };
    use_script(NULL, 0U);
    script.on_fail = record_fail;

    send_accepted_packets(SCRIPT_TX_LIMIT);
    TEST_ASSERT_EQUAL_UINT32(0U, script_fail_count);

    TEST_ASSERT_EQUAL_INT(STS_ERR_TX_FAIL, mock_script_tx(&test_bus, packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_STRING(MOCK_SCRIPT_FAIL_CAP, script_fail_reason);
}

void test_Mock_Script_Cap_Above_Limit_Is_Clamped(void) {
    const uint8_t packet[] = { TEST_DATA_BYTE };
    use_script(NULL, 0U);
    script.tx_cap  = SCRIPT_CAP_ABOVE_LIMIT;
    script.on_fail = record_fail;

    send_accepted_packets(SCRIPT_TX_LIMIT);
    TEST_ASSERT_EQUAL_UINT32(0U, script_fail_count);

    TEST_ASSERT_EQUAL_INT(STS_ERR_TX_FAIL, mock_script_tx(&test_bus, packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_STRING(MOCK_SCRIPT_FAIL_CAP, script_fail_reason);
}

void test_Mock_Script_Logs_Longest_Packet(void) {
    uint8_t packet[STS_MAX_TX_BUFFER];
    for (uint16_t i = 0U; i < sizeof(packet); i++) {
        packet[i] = (uint8_t)i;
    }
    use_script(NULL, 0U);
    script.on_fail = record_fail;

    TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_tx(&test_bus, packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_UINT32(0U, script_fail_count);
    TEST_ASSERT_EQUAL_UINT16(sizeof(packet), script.tx_log_len[0]);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(packet, script.tx_log[0], sizeof(packet));
}

void test_Mock_Script_Overlong_Packet_Fails(void) {
    uint8_t packet[STS_MAX_TX_BUFFER + 1U];
    memset(packet, TEST_DATA_BYTE, sizeof(packet));
    use_script(NULL, 0U);
    script.on_fail = record_fail;

    TEST_ASSERT_EQUAL_INT(STS_ERR_TX_FAIL, mock_script_tx(&test_bus, packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_UINT32(EXACTLY_ONE_CALL, script_fail_count);
    TEST_ASSERT_EQUAL_STRING(MOCK_SCRIPT_FAIL_PACKET, script_fail_reason);
    TEST_ASSERT_EQUAL_UINT32(0U, script.tx_count);
}

void test_Mock_Script_Queue_Fills_To_Capacity_Then_Fails(void) {
    const mock_step_t steps[] = { {script_bulk, SCRIPT_QUEUE_FIRST_FILL, STS_OK},
                                  {script_bulk, SCRIPT_QUEUE_CAPACITY - SCRIPT_QUEUE_FIRST_FILL, STS_OK},
                                  {script_bulk, 1U, STS_OK} };
    const uint8_t packet[] = { TEST_DATA_BYTE };
    use_script(steps, 3U);
    script.on_fail = record_fail;

    send_accepted_packets(2U);
    TEST_ASSERT_EQUAL_UINT16(SCRIPT_QUEUE_CAPACITY, script.queue_len);
    TEST_ASSERT_EQUAL_UINT32(0U, script_fail_count);

    TEST_ASSERT_EQUAL_INT(STS_ERR_TX_FAIL, mock_script_tx(&test_bus, packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_STRING(MOCK_SCRIPT_FAIL_QUEUE, script_fail_reason);
    TEST_ASSERT_EQUAL_UINT16(SCRIPT_QUEUE_CAPACITY, script.queue_len);
}

void test_Mock_Script_Logs_Every_Packet_In_Order(void) {
    const uint8_t expected_first[]  = {EXPECTED_HEADER_BYTE, EXPECTED_HEADER_BYTE, TEST_VALID_ID,
                                       EXPECTED_PING_LEN_BYTE, EXPECTED_INST_PING, 0xF2U};
    const uint8_t expected_second[] = {EXPECTED_HEADER_BYTE, EXPECTED_HEADER_BYTE, TEST_ALT_ID,
                                       EXPECTED_PING_LEN_BYTE, EXPECTED_INST_PING, 0xE8U};
    use_script(NULL, 0U);

    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, STS_servo_ping(&test_servo));
    (void)STS_Servo_Init(&test_servo, &test_bus, TEST_ALT_ID);
    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, STS_servo_ping(&test_servo));

    TEST_ASSERT_EQUAL_UINT32(2U, script.tx_count);
    TEST_ASSERT_EQUAL_UINT16(sizeof(expected_first), script.tx_log_len[0]);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected_first, script.tx_log[0], sizeof(expected_first));
    TEST_ASSERT_EQUAL_UINT16(sizeof(expected_second), script.tx_log_len[1]);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected_second, script.tx_log[1], sizeof(expected_second));
}

void test_Mock_Script_Index_Past_256_Keeps_Log_And_Steps(void) {
    static const uint8_t first_reply[] = {0xA0U};
    static const uint8_t wrap_reply[]  = {0xB6U};
    uint8_t rx[1];
    memset(script_long_steps, 0, sizeof(script_long_steps));
    script_long_steps[0]                 = (mock_step_t){first_reply, sizeof(first_reply), STS_OK};
    script_long_steps[SCRIPT_WRAP_INDEX] = (mock_step_t){wrap_reply, sizeof(wrap_reply), STS_OK};
    use_script(script_long_steps, SCRIPT_LONG_STEPS);

    for (uint32_t i = 0U; i <= SCRIPT_WRAP_INDEX; i++) {
        const uint8_t packet[] = { (uint8_t)(i & 0xFFU), (uint8_t)(i >> 8) };
        TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_tx(&test_bus, packet, sizeof(packet)));
        if (i == 0U) {
            TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_rx(&test_bus, rx, sizeof(rx), TEST_TIMEOUT_MS));
            TEST_ASSERT_EQUAL_HEX8(first_reply[0], rx[0]);
        }
    }

    TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_rx(&test_bus, rx, sizeof(rx), TEST_TIMEOUT_MS));
    TEST_ASSERT_EQUAL_HEX8(wrap_reply[0], rx[0]);
    TEST_ASSERT_EQUAL_UINT16(0U, script.queue_len);

    const uint8_t expected_0[]   = {0x00U, 0x00U};
    const uint8_t expected_255[] = {0xFFU, 0x00U};
    const uint8_t expected_256[] = {0x00U, 0x01U};
    TEST_ASSERT_EQUAL_UINT32(SCRIPT_WRAP_INDEX + 1U, script.tx_count);
    TEST_ASSERT_EQUAL_UINT16(sizeof(expected_0), script.tx_log_len[0]);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected_0, script.tx_log[0], sizeof(expected_0));
    TEST_ASSERT_EQUAL_UINT16(sizeof(expected_255), script.tx_log_len[SCRIPT_WRAP_INDEX - 1U]);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected_255, script.tx_log[SCRIPT_WRAP_INDEX - 1U], sizeof(expected_255));
    TEST_ASSERT_EQUAL_UINT16(sizeof(expected_256), script.tx_log_len[SCRIPT_WRAP_INDEX]);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected_256, script.tx_log[SCRIPT_WRAP_INDEX], sizeof(expected_256));
}

void test_Mock_Script_Discard_Applies_Past_Script_End(void) {
    const mock_step_t steps[] = { {script_ack, sizeof(script_ack), STS_OK} };
    const uint8_t packet[] = { TEST_DATA_BYTE };
    use_script(steps, 1U);
    script.discard_on_tx = 1U;

    TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_tx(&test_bus, packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_UINT16(sizeof(script_ack), script.queue_len);
    TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_tx(&test_bus, packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_UINT16(0U, script.queue_len);
}

void test_Mock_Script_Flush_Keeps_Discard_Setting(void) {
    const mock_step_t steps[] = { {script_ack, sizeof(script_ack), STS_OK},
                                  {script_ack, sizeof(script_ack), STS_OK},
                                  {NULL, 0U, STS_OK} };
    const uint8_t packet[] = { TEST_DATA_BYTE };
    use_script(steps, 3U);
    script.discard_on_tx = 1U;

    TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_tx(&test_bus, packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_Bus_FlushRx(&test_bus));
    TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_tx(&test_bus, packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_UINT16(sizeof(script_ack), script.queue_len);
    TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_tx(&test_bus, packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_UINT16(0U, script.queue_len);
}

void test_Mock_Script_Receive_Injection_Past_255_Calls(void) {
    uint8_t rx[STS_PKT_FIXED_TOTAL];
    use_script(NULL, 0U);
    script.rx_fail_call   = SCRIPT_TX_LIMIT;
    script.rx_fail_result = STS_ERR_BUSY;

    for (uint32_t call = 1U; call < SCRIPT_TX_LIMIT; call++) {
        TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, mock_script_rx(&test_bus, rx, sizeof(rx), TEST_TIMEOUT_MS));
    }
    TEST_ASSERT_EQUAL_INT(STS_ERR_BUSY, mock_script_rx(&test_bus, rx, sizeof(rx), TEST_TIMEOUT_MS));
    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, mock_script_rx(&test_bus, rx, sizeof(rx), TEST_TIMEOUT_MS));
    TEST_ASSERT_EQUAL_UINT32(SCRIPT_TX_LIMIT + 1U, script.rx_count);
}

void test_Mock_Script_Receive_Injection_Does_Not_Refire_After_Wrap(void) {
    uint8_t rx[STS_PKT_FIXED_TOTAL];
    use_script(NULL, 0U);
    script.rx_fail_call   = 1U;
    script.rx_fail_result = STS_ERR_BUSY;

    TEST_ASSERT_EQUAL_INT(STS_ERR_BUSY, mock_script_rx(&test_bus, rx, sizeof(rx), TEST_TIMEOUT_MS));
    for (uint32_t call = 2U; call <= 2U * SCRIPT_TX_LIMIT; call++) {
        TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, mock_script_rx(&test_bus, rx, sizeof(rx), TEST_TIMEOUT_MS));
    }
    TEST_ASSERT_EQUAL_UINT32(2U * SCRIPT_TX_LIMIT, script.rx_count);
}

void test_Mock_Script_Flush_Count_Past_255(void) {
    use_script(NULL, 0U);

    for (uint32_t i = 0U; i < SCRIPT_TX_LIMIT; i++) {
        TEST_ASSERT_EQUAL_INT(STS_OK, STS_Bus_FlushRx(&test_bus));
    }
    TEST_ASSERT_EQUAL_UINT32(SCRIPT_TX_LIMIT, script.flush_count);
}

void test_Mock_Script_Timeouts_And_Discards_Are_Not_Flushes(void) {
    const mock_step_t steps[] = { {script_ack, sizeof(script_ack), STS_OK},
                                  {script_ack, sizeof(script_ack), STS_OK} };
    const uint8_t packet[] = { TEST_DATA_BYTE };
    uint8_t rx[EXPECTED_WRITE_ACK_LEN + 2U];
    use_script(steps, 2U);
    script.discard_on_tx = 1U;

    TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_tx(&test_bus, packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, mock_script_rx(&test_bus, rx, sizeof(rx), TEST_TIMEOUT_MS));
    TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_tx(&test_bus, packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_UINT32(0U, script.flush_count);
}

void test_Mock_Script_Flush_Keeps_Cap_And_Hook(void) {
    use_script(NULL, 0U);
    script.tx_cap  = SCRIPT_CAP_SMALL;
    script.on_fail = record_fail;

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_Bus_FlushRx(&test_bus));
    send_accepted_packets(SCRIPT_CAP_SMALL);

    const uint8_t packet[] = { TEST_DATA_BYTE };
    TEST_ASSERT_EQUAL_INT(STS_ERR_TX_FAIL, mock_script_tx(&test_bus, packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_UINT32(EXACTLY_ONE_CALL, script_fail_count);
    TEST_ASSERT_EQUAL_PTR(record_fail, script.on_fail);
}

void test_Mock_Script_Cap_Just_Above_Limit_Is_Clamped(void) {
    const uint8_t packet[] = { TEST_DATA_BYTE };
    use_script(NULL, 0U);
    script.tx_cap  = SCRIPT_TX_LIMIT + 1U;
    script.on_fail = record_fail;

    send_accepted_packets(SCRIPT_TX_LIMIT);
    TEST_ASSERT_EQUAL_UINT32(0U, script_fail_count);

    TEST_ASSERT_EQUAL_INT(STS_ERR_TX_FAIL, mock_script_tx(&test_bus, packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_STRING(MOCK_SCRIPT_FAIL_CAP, script_fail_reason);
    TEST_ASSERT_EQUAL_UINT32(SCRIPT_TX_LIMIT, script.tx_count);
}

void test_Mock_Script_Transmit_Null_Arguments(void) {
    const uint8_t packet[] = { TEST_DATA_BYTE };
    sts_bus_t no_port_bus;
    use_script(NULL, 0U);
    memcpy(&no_port_bus, &test_bus, sizeof(sts_bus_t));
    no_port_bus.port_handle = NULL;

    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, mock_script_tx(NULL, packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, mock_script_tx(&no_port_bus, packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, mock_script_tx(&test_bus, NULL, sizeof(packet)));
    TEST_ASSERT_EQUAL_UINT32(0U, script.tx_count);
}

void test_Mock_Script_Receive_Null_Arguments(void) {
    uint8_t rx[STS_PKT_FIXED_TOTAL];
    sts_bus_t no_port_bus;
    use_script(NULL, 0U);
    memcpy(&no_port_bus, &test_bus, sizeof(sts_bus_t));
    no_port_bus.port_handle = NULL;

    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, mock_script_rx(NULL, rx, sizeof(rx), TEST_TIMEOUT_MS));
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, mock_script_rx(&no_port_bus, rx, sizeof(rx), TEST_TIMEOUT_MS));
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, mock_script_rx(&test_bus, NULL, sizeof(rx), TEST_TIMEOUT_MS));
    TEST_ASSERT_EQUAL_UINT32(0U, script.rx_count);
}

void test_Mock_Script_Flush_Null_Arguments(void) {
    sts_bus_t no_port_bus;
    use_script(NULL, 0U);
    memcpy(&no_port_bus, &test_bus, sizeof(sts_bus_t));
    no_port_bus.port_handle = NULL;

    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, mock_script_flush(NULL));
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, mock_script_flush(&no_port_bus));
    TEST_ASSERT_EQUAL_UINT32(0U, script.flush_count);
}

/* ==========================================================================
 * BUS SCAN
 * ========================================================================== */

#define SCAN_FIRST_ID               1U
#define SCAN_LAST_ID                3U
#define SCAN_MAX_UNICAST_ID         253U
#define SCAN_FOUND_SENTINEL         0xAAU
#define SCAN_FOREIGN_ID             7U
#define SCAN_RETRIES                2U
#define SCAN_LOG_MAX                16U
#define SCAN_REPLY_SLOTS            4U
#define SCAN_OVERSIZE_LEN_BYTE      0xFEU
#define SCAN_LEN(a)                 ((uint32_t)(sizeof(a) / sizeof((a)[0])))

#define SCAN_LOST                   {NULL, 0U, STS_OK}
#define SCAN_REPLY(p, n)            {(p), (n), STS_OK}
#define SCAN_TX_FAILS(code)         {NULL, 0U, (code)}

typedef struct {
    uint8_t      id;
    sts_result_t result;
} scan_entry_t;

typedef struct {
    scan_entry_t entry[SCAN_LOG_MAX];
    uint32_t     count;
} scan_log_t;

static scan_log_t scan_log;
static uint8_t scan_found;
static uint8_t scan_replies[SCAN_REPLY_SLOTS][EXPECTED_READ8_ACK_LEN];

static void scan_record(uint8_t id, sts_result_t result, void *ctx) {
    scan_log_t *log = (scan_log_t *)ctx;
    TEST_ASSERT_TRUE_MESSAGE(log->count < SCAN_LOG_MAX, "Scan callback log full");
    log->entry[log->count].id      = id;
    log->entry[log->count].result  = result;
    log->count++;
}

static void use_scan(const mock_step_t *steps, uint16_t step_count) {
    use_script(steps, step_count);
    memset(&scan_log, 0, sizeof(scan_log));
    scan_found = SCAN_FOUND_SENTINEL;
}

static sts_result_t run_scan(uint8_t first_id, uint8_t last_id) {
    return STS_Bus_Scan(&test_bus, first_id, last_id, scan_record, &scan_log, &scan_found);
}

/* A 6-byte ping reply from id with the given status. */
static const uint8_t *scan_ack(uint8_t slot, uint8_t id, uint8_t status) {
    simulate_servo_response(id, status, NULL, PAYLOAD_LEN_NONE, scan_replies[slot]);
    return scan_replies[slot];
}

static const uint8_t *scan_bad_checksum(uint8_t slot, uint8_t id) {
    (void)scan_ack(slot, id, STS_STATUS_OK);
    scan_replies[slot][EXPECTED_WRITE_ACK_LEN - 1U] ^= CORRUPT_CHECKSUM_MASK;
    return scan_replies[slot];
}

static const uint8_t *scan_bad_header(uint8_t slot, uint8_t id) {
    (void)scan_ack(slot, id, STS_STATUS_OK);
    scan_replies[slot][0] = CORRUPT_HEADER_BYTE;
    scan_replies[slot][1] = CORRUPT_HEADER_BYTE;
    return scan_replies[slot];
}

/* Seven bytes with length byte 3: a ping expects 6, so the engine reports MALFORMED. */
static const uint8_t *scan_wrong_length(uint8_t slot, uint8_t id) {
    const uint8_t param = TEST_DATA_BYTE;
    simulate_servo_response(id, STS_STATUS_OK, &param, PAYLOAD_LEN_1_BYTE, scan_replies[slot]);
    return scan_replies[slot];
}

/* Six bytes with length byte 0xFE: malformed after four bytes; the engine flushes the other two. */
static const uint8_t *scan_oversize(uint8_t slot, uint8_t id) {
    (void)scan_ack(slot, id, STS_STATUS_OK);
    scan_replies[slot][IDX_LENGTH_BYTE] = SCAN_OVERSIZE_LEN_BYTE;
    return scan_replies[slot];
}

static void assert_scan(sts_result_t actual, sts_result_t expected, uint8_t expected_found,
                        const scan_entry_t *log, uint32_t log_count,
                        const uint8_t *pinged, uint32_t pinged_count, uint32_t flushes) {
    TEST_ASSERT_EQUAL_INT(expected, actual);
    TEST_ASSERT_EQUAL_UINT8(expected_found, scan_found);

    TEST_ASSERT_EQUAL_UINT32(log_count, scan_log.count);
    for (uint32_t i = 0U; i < log_count; i++) {
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(log[i].id, scan_log.entry[i].id, "callback id");
        TEST_ASSERT_EQUAL_INT_MESSAGE(log[i].result, scan_log.entry[i].result, "callback result");
    }

    TEST_ASSERT_EQUAL_UINT32(pinged_count, script.tx_count);
    for (uint32_t i = 0U; i < pinged_count; i++) {
        TEST_ASSERT_EQUAL_UINT16(EXPECTED_WRITE_ACK_LEN, script.tx_log_len[i]);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(pinged[i], script.tx_log[i][STS_IDX_ID], "pinged id");
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(EXPECTED_INST_PING, script.tx_log[i][STS_IDX_INSTRUCTION], "instruction");
    }

    TEST_ASSERT_EQUAL_UINT32(flushes, script.flush_count);
}

/* Rejected before anything is sent: no traffic, no callback, found_id and the bus untouched. */
static void assert_scan_rejected(sts_bus_t *bus, uint32_t first_id, uint32_t last_id, uint8_t *found_id,
                                 sts_result_t expected) {
    test_bus.total_transactions = TEST_SEED_TRANSACTIONS;
    test_bus.hard_failures      = TEST_SEED_HARD_FAILURES;
    sts_bus_t bus_snapshot;
    memcpy(&bus_snapshot, &test_bus, sizeof(sts_bus_t));

    TEST_ASSERT_EQUAL_INT(expected, STS_Bus_Scan(bus, first_id, last_id, scan_record, &scan_log, found_id));
    TEST_ASSERT_EQUAL_UINT32(0U, script.tx_count);
    TEST_ASSERT_EQUAL_UINT32(0U, script.rx_count);
    TEST_ASSERT_EQUAL_UINT32(0U, scan_log.count);
    TEST_ASSERT_EQUAL_UINT8(SCAN_FOUND_SENTINEL, scan_found);
    TEST_ASSERT_STRUCT_UNCHANGED(&bus_snapshot, &test_bus, sts_bus_t);
}

void test_STS_Bus_Scan_Finds_Responding_Servo(void) {
    const mock_step_t steps[] = { SCAN_REPLY(scan_ack(0U, 1U, STS_STATUS_OK), EXPECTED_WRITE_ACK_LEN) };
    const scan_entry_t log[] = { {1U, STS_OK} };
    const uint8_t pinged[] = {1U};
    use_scan(steps, SCAN_LEN(steps));

    assert_scan(run_scan(SCAN_FIRST_ID, SCAN_LAST_ID), STS_OK, 1U, log, SCAN_LEN(log), pinged, SCAN_LEN(pinged), 0U);
}

void test_STS_Bus_Scan_Hardware_Error_Counts_As_Found(void) {
    const mock_step_t steps[] = { SCAN_REPLY(scan_ack(0U, 1U, STS_BIT_ERR_OVERHEAT), EXPECTED_WRITE_ACK_LEN) };
    const scan_entry_t log[] = { {1U, STS_ERR_HARDWARE} };
    const uint8_t pinged[] = {1U};
    use_scan(steps, SCAN_LEN(steps));

    assert_scan(run_scan(SCAN_FIRST_ID, SCAN_LAST_ID), STS_OK, 1U, log, SCAN_LEN(log), pinged, SCAN_LEN(pinged), 0U);
}

void test_STS_Bus_Scan_All_Silent_Returns_Timeout(void) {
    const scan_entry_t log[] = { {1U, STS_ERR_TIMEOUT}, {2U, STS_ERR_TIMEOUT}, {3U, STS_ERR_TIMEOUT} };
    const uint8_t pinged[] = {1U, 2U, 3U};
    use_scan(NULL, 0U);

    assert_scan(run_scan(SCAN_FIRST_ID, SCAN_LAST_ID), STS_ERR_TIMEOUT, SCAN_FOUND_SENTINEL,
                log, SCAN_LEN(log), pinged, SCAN_LEN(pinged), 0U);
}

/* A transmit fault is final for that ID: the scan moves on. */
static void check_transmit_fault_skipped(sts_result_t fault) {
    const mock_step_t steps[] = { SCAN_TX_FAILS(fault), SCAN_REPLY(scan_ack(0U, 2U, STS_STATUS_OK), EXPECTED_WRITE_ACK_LEN) };
    const scan_entry_t log[] = { {1U, fault}, {2U, STS_OK} };
    const uint8_t pinged[] = {1U, 2U};
    use_scan(steps, SCAN_LEN(steps));

    assert_scan(run_scan(SCAN_FIRST_ID, SCAN_LAST_ID), STS_OK, 2U, log, SCAN_LEN(log), pinged, SCAN_LEN(pinged), 0U);
}

void test_STS_Bus_Scan_Skips_Transmit_Failure(void) {
    check_transmit_fault_skipped(STS_ERR_TX_FAIL);
}

void test_STS_Bus_Scan_Skips_Busy_Transport(void) {
    check_transmit_fault_skipped(STS_ERR_BUSY);
}

void test_STS_Bus_Scan_Skips_Transport_Null_Pointer(void) {
    check_transmit_fault_skipped(STS_ERR_NULL_PTR);
}

void test_STS_Bus_Scan_Skips_Buffer_Size_Error(void) {
    check_transmit_fault_skipped(STS_ERR_BUF_TOO_SMALL);
}

/* A receive failure is final for that ID when no read retry is left. */
void test_STS_Bus_Scan_Receive_Failure_Moves_On(void) {
    const mock_step_t steps[] = { SCAN_LOST, SCAN_REPLY(scan_ack(0U, 2U, STS_STATUS_OK), EXPECTED_WRITE_ACK_LEN) };
    const scan_entry_t log[] = { {1U, STS_ERR_RX_FAIL}, {2U, STS_OK} };
    const uint8_t pinged[] = {1U, 2U};
    use_scan(steps, SCAN_LEN(steps));
    script.rx_fail_call   = 1U;
    script.rx_fail_result = STS_ERR_RX_FAIL;

    assert_scan(run_scan(SCAN_FIRST_ID, SCAN_LAST_ID), STS_OK, 2U, log, SCAN_LEN(log), pinged, SCAN_LEN(pinged), 0U);
}

/* A noise burst on the only servo's first reply: the read retry finds it. */
void test_STS_Bus_Scan_Read_Retry_Recovers_Noisy_Reply(void) {
    const mock_step_t steps[] = { SCAN_LOST, SCAN_REPLY(scan_ack(0U, 1U, STS_STATUS_OK), EXPECTED_WRITE_ACK_LEN) };
    const scan_entry_t log[] = { {1U, STS_OK} };
    const uint8_t pinged[] = {1U, 1U};
    use_scan(steps, SCAN_LEN(steps));
    test_bus.max_read_retries = 1U;
    script.rx_fail_call   = 1U;
    script.rx_fail_result = STS_ERR_RX_FAIL;

    assert_scan(run_scan(SCAN_FIRST_ID, SCAN_LAST_ID), STS_OK, 1U, log, SCAN_LEN(log), pinged, SCAN_LEN(pinged), 1U);
}

/* Without read retries a protocol error is final for that ID; the scan moves on. */
static void check_protocol_error_moves_on(const uint8_t *bad_reply, uint16_t bad_len, sts_result_t error,
                                          uint32_t flushes) {
    const mock_step_t steps[] = { SCAN_REPLY(bad_reply, bad_len),
                                  SCAN_REPLY(scan_ack(1U, 2U, STS_STATUS_OK), EXPECTED_WRITE_ACK_LEN) };
    const scan_entry_t log[] = { {1U, error}, {2U, STS_OK} };
    const uint8_t pinged[] = {1U, 2U};
    use_scan(steps, SCAN_LEN(steps));

    assert_scan(run_scan(SCAN_FIRST_ID, SCAN_LAST_ID), STS_OK, 2U, log, SCAN_LEN(log), pinged, SCAN_LEN(pinged), flushes);
}

void test_STS_Bus_Scan_Header_Error_Moves_On(void) {
    check_protocol_error_moves_on(scan_bad_header(0U, 1U), EXPECTED_WRITE_ACK_LEN, STS_ERR_HEADER, 0U);
}

void test_STS_Bus_Scan_Id_Mismatch_Moves_On(void) {
    check_protocol_error_moves_on(scan_ack(0U, SCAN_FOREIGN_ID, STS_STATUS_OK), EXPECTED_WRITE_ACK_LEN,
                                  STS_ERR_ID_MISMATCH, 0U);
}

void test_STS_Bus_Scan_Checksum_Error_Moves_On(void) {
    check_protocol_error_moves_on(scan_bad_checksum(0U, 1U), EXPECTED_WRITE_ACK_LEN, STS_ERR_CHECKSUM, 0U);
}

void test_STS_Bus_Scan_Malformed_Reply_Moves_On(void) {
    /* The engine flushes on the length mismatch. */
    check_protocol_error_moves_on(scan_wrong_length(0U, 1U), EXPECTED_READ8_ACK_LEN, STS_ERR_MALFORMED, 1U);
}

void test_STS_Bus_Scan_Oversize_Reply_Moves_On(void) {
    /* The engine flushes the malformed reply. */
    check_protocol_error_moves_on(scan_oversize(0U, 1U), EXPECTED_WRITE_ACK_LEN, STS_ERR_MALFORMED, 1U);
}

void test_STS_Bus_Scan_Stops_At_First_Responder(void) {
    const mock_step_t steps[] = { SCAN_LOST, SCAN_LOST, SCAN_REPLY(scan_ack(0U, 3U, STS_STATUS_OK), EXPECTED_WRITE_ACK_LEN) };
    const scan_entry_t log[] = { {1U, STS_ERR_TIMEOUT}, {2U, STS_ERR_TIMEOUT}, {3U, STS_OK} };
    const uint8_t pinged[] = {1U, 2U, 3U};
    const uint8_t ping_1[] = {EXPECTED_HEADER_BYTE, EXPECTED_HEADER_BYTE, 0x01U, EXPECTED_PING_LEN_BYTE, EXPECTED_INST_PING, 0xFBU};
    const uint8_t ping_2[] = {EXPECTED_HEADER_BYTE, EXPECTED_HEADER_BYTE, 0x02U, EXPECTED_PING_LEN_BYTE, EXPECTED_INST_PING, 0xFAU};
    const uint8_t ping_3[] = {EXPECTED_HEADER_BYTE, EXPECTED_HEADER_BYTE, 0x03U, EXPECTED_PING_LEN_BYTE, EXPECTED_INST_PING, 0xF9U};
    use_scan(steps, SCAN_LEN(steps));

    assert_scan(run_scan(SCAN_FIRST_ID, SCAN_LAST_ID), STS_OK, 3U, log, SCAN_LEN(log), pinged, SCAN_LEN(pinged), 0U);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(ping_1, script.tx_log[0], sizeof(ping_1));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(ping_2, script.tx_log[1], sizeof(ping_2));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(ping_3, script.tx_log[2], sizeof(ping_3));
}

void test_STS_Bus_Scan_Read_Retry_Recovers_Checksum_Error(void) {
    const mock_step_t steps[] = { SCAN_REPLY(scan_bad_checksum(0U, 1U), EXPECTED_WRITE_ACK_LEN),
                                  SCAN_REPLY(scan_ack(1U, 1U, STS_STATUS_OK), EXPECTED_WRITE_ACK_LEN) };
    const scan_entry_t log[] = { {1U, STS_OK} };
    const uint8_t pinged[] = {1U, 1U};
    use_scan(steps, SCAN_LEN(steps));
    test_bus.max_read_retries = 1U;

    assert_scan(run_scan(SCAN_FIRST_ID, SCAN_LAST_ID), STS_OK, 1U, log, SCAN_LEN(log), pinged, SCAN_LEN(pinged), 1U);
    TEST_ASSERT_EQUAL_UINT32(1U, test_bus.total_transactions);
    TEST_ASSERT_EQUAL_UINT32(1U, test_bus.total_retries);
    TEST_ASSERT_EQUAL_UINT32(1U, test_bus.retry_saves);
    TEST_ASSERT_EQUAL_UINT32(0U, test_bus.hard_failures);
}

void test_STS_Bus_Scan_Moves_On_After_Retry_Also_Corrupted(void) {
    const mock_step_t steps[] = { SCAN_REPLY(scan_bad_checksum(0U, 1U), EXPECTED_WRITE_ACK_LEN),
                                  SCAN_REPLY(scan_bad_checksum(1U, 1U), EXPECTED_WRITE_ACK_LEN),
                                  SCAN_REPLY(scan_ack(2U, 2U, STS_STATUS_OK), EXPECTED_WRITE_ACK_LEN) };
    const scan_entry_t log[] = { {1U, STS_ERR_CHECKSUM}, {2U, STS_OK} };
    const uint8_t pinged[] = {1U, 1U, 2U};
    use_scan(steps, SCAN_LEN(steps));
    test_bus.max_read_retries = 1U;

    assert_scan(run_scan(SCAN_FIRST_ID, SCAN_LAST_ID), STS_OK, 2U, log, SCAN_LEN(log), pinged, SCAN_LEN(pinged), 1U);
}

/* The ping's final result is reported: a corrupted reply then a lost retry shows as a timeout. */
void test_STS_Bus_Scan_Lost_Retry_Reports_Timeout(void) {
    const mock_step_t steps[] = { SCAN_REPLY(scan_bad_checksum(0U, 1U), EXPECTED_WRITE_ACK_LEN), SCAN_LOST,
                                  SCAN_REPLY(scan_ack(1U, 2U, STS_STATUS_OK), EXPECTED_WRITE_ACK_LEN) };
    const scan_entry_t log[] = { {1U, STS_ERR_TIMEOUT}, {2U, STS_OK} };
    const uint8_t pinged[] = {1U, 1U, 2U};
    use_scan(steps, SCAN_LEN(steps));
    test_bus.max_read_retries = 1U;

    assert_scan(run_scan(SCAN_FIRST_ID, SCAN_LAST_ID), STS_OK, 2U, log, SCAN_LEN(log), pinged, SCAN_LEN(pinged), 1U);
}

void test_STS_Bus_Scan_Read_Retry_All_Silent(void) {
    const scan_entry_t log[] = { {1U, STS_ERR_TIMEOUT}, {2U, STS_ERR_TIMEOUT}, {3U, STS_ERR_TIMEOUT} };
    const uint8_t pinged[] = {1U, 1U, 2U, 2U, 3U, 3U};
    use_scan(NULL, 0U);
    test_bus.max_read_retries = 1U;

    assert_scan(run_scan(SCAN_FIRST_ID, SCAN_LAST_ID), STS_ERR_TIMEOUT, SCAN_FOUND_SENTINEL,
                log, SCAN_LEN(log), pinged, SCAN_LEN(pinged), 3U);
}

void test_STS_Bus_Scan_Miss_Reports_Local_Fault(void) {
    const mock_step_t steps[] = { SCAN_LOST, SCAN_TX_FAILS(STS_ERR_TX_FAIL), SCAN_LOST };
    const scan_entry_t log[] = { {1U, STS_ERR_TIMEOUT}, {2U, STS_ERR_TX_FAIL}, {3U, STS_ERR_TIMEOUT} };
    const uint8_t pinged[] = {1U, 2U, 3U};
    use_scan(steps, SCAN_LEN(steps));

    assert_scan(run_scan(SCAN_FIRST_ID, SCAN_LAST_ID), STS_ERR_TX_FAIL, SCAN_FOUND_SENTINEL,
                log, SCAN_LEN(log), pinged, SCAN_LEN(pinged), 0U);
}

void test_STS_Bus_Scan_Miss_Reports_Corrupted_Ping(void) {
    const mock_step_t steps[] = { SCAN_LOST, SCAN_REPLY(scan_bad_checksum(0U, 2U), EXPECTED_WRITE_ACK_LEN), SCAN_LOST };
    const scan_entry_t log[] = { {1U, STS_ERR_TIMEOUT}, {2U, STS_ERR_CHECKSUM}, {3U, STS_ERR_TIMEOUT} };
    const uint8_t pinged[] = {1U, 2U, 3U};
    use_scan(steps, SCAN_LEN(steps));

    assert_scan(run_scan(SCAN_FIRST_ID, SCAN_LAST_ID), STS_ERR_CHECKSUM, SCAN_FOUND_SENTINEL,
                log, SCAN_LEN(log), pinged, SCAN_LEN(pinged), 0U);
}

void test_STS_Bus_Scan_Miss_Reports_Last_Error(void) {
    const mock_step_t steps[] = { SCAN_REPLY(scan_bad_checksum(0U, 1U), EXPECTED_WRITE_ACK_LEN),
                                  SCAN_TX_FAILS(STS_ERR_TX_FAIL), SCAN_LOST };
    const scan_entry_t log[] = { {1U, STS_ERR_CHECKSUM}, {2U, STS_ERR_TX_FAIL}, {3U, STS_ERR_TIMEOUT} };
    const uint8_t pinged[] = {1U, 2U, 3U};
    use_scan(steps, SCAN_LEN(steps));

    assert_scan(run_scan(SCAN_FIRST_ID, SCAN_LAST_ID), STS_ERR_TX_FAIL, SCAN_FOUND_SENTINEL,
                log, SCAN_LEN(log), pinged, SCAN_LEN(pinged), 0U);
}

void test_STS_Bus_Scan_Without_Callback(void) {
    const mock_step_t steps[] = { SCAN_LOST, SCAN_LOST, SCAN_REPLY(scan_ack(0U, 3U, STS_STATUS_OK), EXPECTED_WRITE_ACK_LEN) };
    const uint8_t pinged[] = {1U, 2U, 3U};
    use_scan(steps, SCAN_LEN(steps));

    sts_result_t res = STS_Bus_Scan(&test_bus, SCAN_FIRST_ID, SCAN_LAST_ID, NULL, NULL, &scan_found);
    assert_scan(res, STS_OK, 3U, NULL, 0U, pinged, SCAN_LEN(pinged), 0U);
}

void test_STS_Bus_Scan_Null_Bus(void) {
    use_scan(NULL, 0U);
    assert_scan_rejected(NULL, SCAN_FIRST_ID, SCAN_LAST_ID, &scan_found, STS_ERR_NULL_PTR);
}

void test_STS_Bus_Scan_Null_Found_Id(void) {
    use_scan(NULL, 0U);
    assert_scan_rejected(&test_bus, SCAN_FIRST_ID, SCAN_LAST_ID, NULL, STS_ERR_NULL_PTR);
}

void test_STS_Bus_Scan_Bus_Without_Transmit(void) {
    use_scan(NULL, 0U);
    test_bus.transmit = NULL;
    assert_scan_rejected(&test_bus, SCAN_FIRST_ID, SCAN_LAST_ID, &scan_found, STS_ERR_INVALID_PARAM);
}

void test_STS_Bus_Scan_Bus_Without_Receive(void) {
    use_scan(NULL, 0U);
    test_bus.receive = NULL;
    assert_scan_rejected(&test_bus, SCAN_FIRST_ID, SCAN_LAST_ID, &scan_found, STS_ERR_INVALID_PARAM);
}

void test_STS_Bus_Scan_Reversed_Range(void) {
    use_scan(NULL, 0U);
    assert_scan_rejected(&test_bus, SCAN_LAST_ID, SCAN_FIRST_ID, &scan_found, STS_ERR_INVALID_PARAM);
}

void test_STS_Bus_Scan_Broadcast_Id_Rejected(void) {
    use_scan(NULL, 0U);
    assert_scan_rejected(&test_bus, SCAN_FIRST_ID, SCAN_MAX_UNICAST_ID + 1U, &scan_found, STS_ERR_INVALID_PARAM);
}

void test_STS_Bus_Scan_Last_Id_255_Rejected(void) {
    use_scan(NULL, 0U);
    assert_scan_rejected(&test_bus, SCAN_FIRST_ID, UINT8_MAX, &scan_found, STS_ERR_INVALID_PARAM);
}

void test_STS_Bus_Scan_Rejects_Id_Wider_Than_8_Bits(void) {
    const uint32_t wide_last      = 0x00000105U; /* 261: the low 8 bits are 5 */
    const uint32_t wide_first     = 0x00000101U; /* 257: the low 8 bits are 1 */
    const int32_t  negative_last  = -131067;     /* 0xFFFE0005 once unsigned: the low 16 bits are 5 */
    const int32_t  negative_first = -131071;     /* 0xFFFE0001 once unsigned: the low 16 bits are 1 */

    use_scan(NULL, 0U);
    assert_scan_rejected(&test_bus, SCAN_FIRST_ID, wide_last, &scan_found, STS_ERR_INVALID_PARAM);
    assert_scan_rejected(&test_bus, wide_first, SCAN_LAST_ID, &scan_found, STS_ERR_INVALID_PARAM);
    assert_scan_rejected(&test_bus, SCAN_FIRST_ID, (uint32_t)negative_last, &scan_found, STS_ERR_INVALID_PARAM);
    assert_scan_rejected(&test_bus, (uint32_t)negative_first, SCAN_LAST_ID, &scan_found, STS_ERR_INVALID_PARAM);
}

void test_STS_Bus_Scan_Single_Id_Range(void) {
    const mock_step_t steps[] = { SCAN_REPLY(scan_ack(0U, 5U, STS_STATUS_OK), EXPECTED_WRITE_ACK_LEN) };
    const scan_entry_t log[] = { {5U, STS_OK} };
    const uint8_t pinged[] = {5U};
    use_scan(steps, SCAN_LEN(steps));

    assert_scan(run_scan(5U, 5U), STS_OK, 5U, log, SCAN_LEN(log), pinged, SCAN_LEN(pinged), 0U);
}

void test_STS_Bus_Scan_Includes_Id_Zero(void) {
    const mock_step_t steps[] = { SCAN_REPLY(scan_ack(0U, 0U, STS_STATUS_OK), EXPECTED_WRITE_ACK_LEN) };
    const scan_entry_t log[] = { {0U, STS_OK} };
    const uint8_t pinged[] = {0U};
    use_scan(steps, SCAN_LEN(steps));

    assert_scan(run_scan(0U, 1U), STS_OK, 0U, log, SCAN_LEN(log), pinged, SCAN_LEN(pinged), 0U);
}

void test_STS_Bus_Scan_Reaches_Id_253(void) {
    const mock_step_t steps[] = { SCAN_LOST, SCAN_REPLY(scan_ack(0U, SCAN_MAX_UNICAST_ID, STS_STATUS_OK), EXPECTED_WRITE_ACK_LEN) };
    const scan_entry_t log[] = { {SCAN_MAX_UNICAST_ID - 1U, STS_ERR_TIMEOUT}, {SCAN_MAX_UNICAST_ID, STS_OK} };
    const uint8_t pinged[] = {SCAN_MAX_UNICAST_ID - 1U, SCAN_MAX_UNICAST_ID};
    use_scan(steps, SCAN_LEN(steps));

    assert_scan(run_scan(SCAN_MAX_UNICAST_ID - 1U, SCAN_MAX_UNICAST_ID), STS_OK, SCAN_MAX_UNICAST_ID,
                log, SCAN_LEN(log), pinged, SCAN_LEN(pinged), 0U);
}

void test_STS_Bus_Scan_Uses_Configured_Retries(void) {
    const scan_entry_t log[] = { {1U, STS_ERR_TIMEOUT} };
    const uint8_t pinged[] = {1U, 1U, 1U};
    use_scan(NULL, 0U);
    test_bus.max_read_retries = SCAN_RETRIES;

    /* Engine retries flush before each further attempt. */
    assert_scan(run_scan(1U, 1U), STS_ERR_TIMEOUT, SCAN_FOUND_SENTINEL, log, SCAN_LEN(log), pinged, SCAN_LEN(pinged), 2U);
    TEST_ASSERT_EQUAL_UINT8(SCAN_RETRIES, test_bus.max_read_retries);
}

/* --- Read retry limit: checked for every command --- */

#define RETRIES_LIMIT_LITERAL       254U
#define RETRIES_WRAPPING            255U
#define LIMIT_TEST_STEPS            1000U
#define LIMIT_TEST_SENTINEL         0xBEEFU

void test_STS_Max_Read_Retries_255_Rejects_Writes(void) {
    use_scan(NULL, 0U);
    test_bus.max_read_retries   = RETRIES_WRAPPING;
    test_bus.total_transactions = TEST_SEED_TRANSACTIONS;
    test_bus.total_retries      = TEST_SEED_RETRIES;
    test_bus.retry_saves        = TEST_SEED_RETRY_SAVES;
    test_bus.hard_failures      = TEST_SEED_HARD_FAILURES;
    sts_bus_t bus_snapshot;
    memcpy(&bus_snapshot, &test_bus, sizeof(sts_bus_t));

    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_Write16(&test_servo, STS_REG_GOAL_POSITION, LIMIT_TEST_STEPS));
    TEST_ASSERT_EQUAL_UINT32(0U, script.tx_count);
    TEST_ASSERT_STRUCT_UNCHANGED(&bus_snapshot, &test_bus, sts_bus_t);
}

void test_STS_Max_Read_Retries_255_Rejects_Reads(void) {
    use_scan(NULL, 0U);
    test_bus.max_read_retries   = RETRIES_WRAPPING;
    test_bus.total_transactions = TEST_SEED_TRANSACTIONS;
    test_bus.total_retries      = TEST_SEED_RETRIES;
    test_bus.retry_saves        = TEST_SEED_RETRY_SAVES;
    test_bus.hard_failures      = TEST_SEED_HARD_FAILURES;
    sts_bus_t bus_snapshot;
    memcpy(&bus_snapshot, &test_bus, sizeof(sts_bus_t));
    uint16_t pos = LIMIT_TEST_SENTINEL;

    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_GetPresentPosition(&test_servo, &pos));
    TEST_ASSERT_EQUAL_UINT32(0U, script.tx_count);
    TEST_ASSERT_EQUAL_HEX16(LIMIT_TEST_SENTINEL, pos);
    TEST_ASSERT_STRUCT_UNCHANGED(&bus_snapshot, &test_bus, sts_bus_t);
}

void test_STS_Max_Read_Retries_254_Read_Makes_255_Attempts(void) {
    use_scan(NULL, 0U);
    test_bus.max_read_retries = RETRIES_LIMIT_LITERAL;
    uint16_t pos = 0U;

    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, STS_GetPresentPosition(&test_servo, &pos));
    TEST_ASSERT_EQUAL_UINT32(RETRIES_LIMIT_LITERAL + 1U, script.tx_count);
    for (uint32_t i = 1U; i < script.tx_count; i++) {
        TEST_ASSERT_EQUAL_UINT16(script.tx_log_len[0], script.tx_log_len[i]);
        TEST_ASSERT_EQUAL_HEX8_ARRAY(script.tx_log[0], script.tx_log[i], script.tx_log_len[0]);
    }
    TEST_ASSERT_EQUAL_UINT32(RETRIES_LIMIT_LITERAL, script.flush_count);
    TEST_ASSERT_EQUAL_UINT32(1U, test_bus.total_transactions);
    TEST_ASSERT_EQUAL_UINT32(RETRIES_LIMIT_LITERAL, test_bus.total_retries);
    TEST_ASSERT_EQUAL_UINT32(0U, test_bus.retry_saves);
    TEST_ASSERT_EQUAL_UINT32(1U, test_bus.hard_failures);
}

void test_STS_Max_Read_Retries_254_Write_Makes_One_Attempt(void) {
    use_scan(NULL, 0U);
    test_bus.max_read_retries = RETRIES_LIMIT_LITERAL;

    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, STS_Write16(&test_servo, STS_REG_GOAL_POSITION, LIMIT_TEST_STEPS));
    TEST_ASSERT_EQUAL_UINT32(1U, script.tx_count);
    TEST_ASSERT_EQUAL_UINT32(0U, script.flush_count);
    TEST_ASSERT_EQUAL_UINT32(0U, test_bus.total_retries);
    TEST_ASSERT_EQUAL_UINT32(1U, test_bus.hard_failures);
}

/* With 255 retries nothing is sent, so no ID may be reported found. */
void test_STS_Bus_Scan_Max_Read_Retries_255_Finds_Nothing(void) {
    const scan_entry_t log[] = { {1U, STS_ERR_INVALID_PARAM}, {2U, STS_ERR_INVALID_PARAM},
                                 {3U, STS_ERR_INVALID_PARAM} };
    use_scan(NULL, 0U);
    test_bus.max_read_retries = RETRIES_WRAPPING;

    assert_scan(run_scan(SCAN_FIRST_ID, SCAN_LAST_ID), STS_ERR_INVALID_PARAM, SCAN_FOUND_SENTINEL,
                log, SCAN_LEN(log), NULL, 0U, 0U);
}

/* ==========================================================================
 * REPLY LENGTH CHECK
 * ========================================================================== */

#define LEN_RETRIES                 2U
#define LEN_HEADER_SIZE             4U        /* FF FF, ID, length byte */
#define LEN_READ16_BYTE             4U        /* Length byte of a READ16 reply */
#define LEN_LARGEST_FITTING         124U      /* 4 + 124 fills the 128-byte rx_buf */
#define LEN_SMALLEST_OVERSIZE       125U
#define LEN_LARGEST_BYTE            255U
#define LEN_OVERSIZE_BYTE           0xFEU
#define LEN_MISMATCH_BYTE           5U
#define LEN_BODY_MAX                252U      /* Header plus body fill the 256-byte queue */
#define LEN_PATTERN_BYTE            0x5AU
#define LEN_GUARD_BYTE              0xC3U
#define LEN_GUARD_SIZE              16U
#define LEN_POSITION_VALUE          0x0800U
#define LEN_POSITION_SENTINEL       0xBEEFU
#define LEN_FULL_REPLY              128U      /* Longest reply rx_buf holds */
#define LEN_FULL_PARAMS             (LEN_FULL_REPLY - EXPECTED_WRITE_ACK_LEN)
#define LEN_EXPECTED_PAST_BUFFER    (LEN_FULL_REPLY + 1U)
#define LEN_EXPECTED_BELOW_REPLY    (EXPECTED_WRITE_ACK_LEN - 1U)

/* READ16 of present position (0x38) from ID 10. */
static const uint8_t len_read_position[] = {0xFFU, 0xFFU, 0x0AU, 0x04U, 0x02U, 0x38U, 0x02U, 0xB5U};
/* WRITE8 of 1 to torque enable (0x28), broadcast. */
static const uint8_t len_broadcast_torque_on[] = {0xFFU, 0xFFU, 0xFEU, 0x04U, 0x03U, 0x28U, 0x01U, 0xD1U};

typedef struct {
    sts_bus_t bus;
    uint8_t   guard[LEN_GUARD_SIZE];
} len_guarded_bus_t;

typedef struct {
    uint32_t transactions;
    uint32_t retries;
    uint32_t saves;
    uint32_t hard;
} len_counters_t;

static len_guarded_bus_t len_bus;
static sts_servo_t       len_servo;
static uint8_t           len_valid[EXPECTED_READ16_ACK_LEN];
static uint8_t           len_oversize[EXPECTED_READ16_ACK_LEN];
static uint8_t           len_mismatch[EXPECTED_READ16_ACK_LEN];
static uint8_t           len_reply[MOCK_SCRIPT_QUEUE_SIZE];

/* Guarded bus on the scripted transport, counters seeded, position replies rebuilt. */
static void use_len_bus(const mock_step_t *steps, uint16_t step_count, uint8_t read_retries) {
    const uint8_t pos[STS_DATA_LEN_16BIT] = { 0x00U, 0x08U };
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, pos, STS_DATA_LEN_16BIT, len_valid);
    memcpy(len_oversize, len_valid, sizeof(len_valid));
    len_oversize[IDX_LENGTH_BYTE] = LEN_OVERSIZE_BYTE;
    memcpy(len_mismatch, len_valid, sizeof(len_valid));
    len_mismatch[IDX_LENGTH_BYTE] = LEN_MISMATCH_BYTE;

    mock_script_reset(&script, steps, step_count);
    (void)STS_Bus_Init(&len_bus.bus, &script, mock_script_tx, mock_script_rx, mock_get_tick);
    len_bus.bus.flush_rx           = mock_script_flush;
    len_bus.bus.max_read_retries   = read_retries;
    len_bus.bus.total_transactions = TEST_SEED_TRANSACTIONS;
    len_bus.bus.total_retries      = TEST_SEED_RETRIES;
    len_bus.bus.retry_saves        = TEST_SEED_RETRY_SAVES;
    len_bus.bus.hard_failures      = TEST_SEED_HARD_FAILURES;
    memset(len_bus.guard, LEN_GUARD_BYTE, sizeof(len_bus.guard));
    (void)STS_Servo_Init(&len_servo, &len_bus.bus, TEST_VALID_ID);
}

/* Header from ID 10 with length byte n, then min(n, LEN_BODY_MAX) pattern bytes; returns the size. */
static uint16_t len_build_raw(uint16_t n) {
    uint16_t body = (n < LEN_BODY_MAX) ? n : LEN_BODY_MAX;
    len_reply[0] = EXPECTED_HEADER_BYTE;
    len_reply[1] = EXPECTED_HEADER_BYTE;
    len_reply[2] = TEST_VALID_ID;
    len_reply[IDX_LENGTH_BYTE] = (uint8_t)n;
    memset(&len_reply[LEN_HEADER_SIZE], LEN_PATTERN_BYTE, body);
    return (uint16_t)(LEN_HEADER_SIZE + body);
}

/* Nothing written past rx_buf: tail padding still zero, guard still intact. */
static void assert_rx_buf_contained(const char *msg) {
    const uint8_t *raw = (const uint8_t *)&len_bus.bus;
    TEST_ASSERT_EQUAL_UINT32((uint32_t)sizeof(sts_bus_t), (uint32_t)offsetof(len_guarded_bus_t, guard));
    for (size_t i = offsetof(sts_bus_t, rx_buf) + STS_MAX_RX_BUFFER; i < sizeof(sts_bus_t); i++) {
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(0U, raw[i], msg);
    }
    for (uint32_t i = 0U; i < LEN_GUARD_SIZE; i++) {
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(LEN_GUARD_BYTE, len_bus.guard[i], msg);
    }
}

static void assert_len_counters(len_counters_t delta, const char *msg) {
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(TEST_SEED_TRANSACTIONS + delta.transactions, len_bus.bus.total_transactions, msg);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(TEST_SEED_RETRIES + delta.retries, len_bus.bus.total_retries, msg);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(TEST_SEED_RETRY_SAVES + delta.saves, len_bus.bus.retry_saves, msg);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(TEST_SEED_HARD_FAILURES + delta.hard, len_bus.bus.hard_failures, msg);
}

/* Transmits (each equal to packet, unless NULL), flushes, counter deltas from the seeds, rx_buf contained. */
static void assert_len_outcome(const uint8_t *packet, uint16_t packet_len, uint32_t tx, uint32_t flushes,
                               len_counters_t delta, const char *msg) {
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(tx, script.tx_count, msg);
    for (uint32_t i = 0U; (packet != NULL) && (i < tx); i++) {
        TEST_ASSERT_EQUAL_UINT16_MESSAGE(packet_len, script.tx_log_len[i], msg);
        TEST_ASSERT_EQUAL_HEX8_ARRAY_MESSAGE(packet, script.tx_log[i], packet_len, msg);
    }
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(flushes, script.flush_count, msg);
    assert_len_counters(delta, msg);
    assert_rx_buf_contained(msg);
}

/* One position read whose reply carries length byte n, with no retries. */
static void check_length_byte(uint16_t n) {
    char msg[24];
    (void)snprintf(msg, sizeof(msg), "length byte %u", (unsigned)n);
    const uint8_t *reply = len_valid;
    uint16_t reply_len   = EXPECTED_READ16_ACK_LEN;
    if (n != LEN_READ16_BYTE) {
        reply_len = len_build_raw(n);
        reply     = len_reply;
    }
    const mock_step_t steps[] = { {reply, reply_len, STS_OK} };
    use_len_bus(steps, 1U, 0U);
    uint16_t pos = LEN_POSITION_SENTINEL;

    sts_result_t res = STS_GetPresentPosition(&len_servo, &pos);

    if (n == LEN_READ16_BYTE) {
        TEST_ASSERT_EQUAL_INT_MESSAGE(STS_OK, res, msg);
        TEST_ASSERT_EQUAL_HEX16_MESSAGE(LEN_POSITION_VALUE, pos, msg);
        assert_len_outcome(len_read_position, sizeof(len_read_position), 1U, 0U, (len_counters_t){1U, 0U, 0U, 0U}, msg);
    } else {
        TEST_ASSERT_EQUAL_INT_MESSAGE(STS_ERR_MALFORMED, res, msg);
        TEST_ASSERT_EQUAL_HEX16_MESSAGE(LEN_POSITION_SENTINEL, pos, msg);
        assert_len_outcome(len_read_position, sizeof(len_read_position), 1U, 1U, (len_counters_t){1U, 0U, 0U, 1U}, msg);
    }
}

void test_STS_Reply_Length_Within_Buffer_Only_Exact_Accepted(void) {
    for (uint16_t n = 0U; n <= LEN_LARGEST_FITTING; n++) {
        check_length_byte(n);
    }
}

void test_STS_Reply_Length_Past_Buffer_Is_Malformed(void) {
    for (uint16_t n = LEN_SMALLEST_OVERSIZE; n <= LEN_LARGEST_BYTE; n++) {
        check_length_byte(n);
    }
}

void test_STS_Oversize_Length_Retried_Then_Valid(void) {
    const mock_step_t steps[] = { {len_oversize, EXPECTED_READ16_ACK_LEN, STS_OK},
                                  {len_valid, EXPECTED_READ16_ACK_LEN, STS_OK} };
    use_len_bus(steps, 2U, LEN_RETRIES);
    uint16_t pos = LEN_POSITION_SENTINEL;

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_GetPresentPosition(&len_servo, &pos));
    TEST_ASSERT_EQUAL_HEX16(LEN_POSITION_VALUE, pos);
    assert_len_outcome(len_read_position, sizeof(len_read_position), 2U, 2U, (len_counters_t){1U, 1U, 1U, 0U}, NULL);
}

void test_STS_Oversize_Length_Every_Attempt_Hard_Failure(void) {
    const mock_step_t steps[] = { {len_oversize, EXPECTED_READ16_ACK_LEN, STS_OK},
                                  {len_oversize, EXPECTED_READ16_ACK_LEN, STS_OK},
                                  {len_oversize, EXPECTED_READ16_ACK_LEN, STS_OK} };
    use_len_bus(steps, 3U, LEN_RETRIES);
    uint16_t pos = LEN_POSITION_SENTINEL;

    TEST_ASSERT_EQUAL_INT(STS_ERR_MALFORMED, STS_GetPresentPosition(&len_servo, &pos));
    TEST_ASSERT_EQUAL_HEX16(LEN_POSITION_SENTINEL, pos);
    /* One flush per malformed reply, one before each retry. */
    assert_len_outcome(len_read_position, sizeof(len_read_position), 3U, 5U, (len_counters_t){1U, 2U, 0U, 1U}, NULL);
}

void test_STS_Lost_Then_Oversize_Then_Valid(void) {
    const mock_step_t steps[] = { {NULL, 0U, STS_OK},
                                  {len_oversize, EXPECTED_READ16_ACK_LEN, STS_OK},
                                  {len_valid, EXPECTED_READ16_ACK_LEN, STS_OK} };
    use_len_bus(steps, 3U, LEN_RETRIES);
    uint16_t pos = LEN_POSITION_SENTINEL;

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_GetPresentPosition(&len_servo, &pos));
    TEST_ASSERT_EQUAL_HEX16(LEN_POSITION_VALUE, pos);
    assert_len_outcome(len_read_position, sizeof(len_read_position), 3U, 3U, (len_counters_t){1U, 2U, 1U, 0U}, NULL);
}

void test_STS_Length_Mismatch_Retried_Then_Valid(void) {
    const mock_step_t steps[] = { {len_mismatch, EXPECTED_READ16_ACK_LEN, STS_OK},
                                  {len_valid, EXPECTED_READ16_ACK_LEN, STS_OK} };
    use_len_bus(steps, 2U, LEN_RETRIES);
    uint16_t pos = LEN_POSITION_SENTINEL;

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_GetPresentPosition(&len_servo, &pos));
    TEST_ASSERT_EQUAL_HEX16(LEN_POSITION_VALUE, pos);
    assert_len_outcome(len_read_position, sizeof(len_read_position), 2U, 2U, (len_counters_t){1U, 1U, 1U, 0U}, NULL);
}

/* Reply length agrees with the caller but exceeds rx_buf: malformed, stage 2 never read. */
void test_STS_ExecuteCommand_Expected_Length_Past_Buffer_Is_Malformed(void) {
    const mock_step_t steps[] = { {len_reply, len_build_raw(LEN_SMALLEST_OVERSIZE), STS_OK} };
    use_len_bus(steps, 1U, 0U);
    sts_cmd_t cmd = {
        .instruction      = STS_INST_READ,
        .tx_params        = NULL,
        .tx_param_len     = 0U,
        .expected_rx_len  = LEN_EXPECTED_PAST_BUFFER,
        .rx_params_out    = NULL,
        .rx_params_size   = 0U,
        .rx_param_len_out = NULL
    };

    TEST_ASSERT_EQUAL_INT(STS_ERR_MALFORMED, sts_execute_command(&len_servo, &cmd));
    TEST_ASSERT_EQUAL_UINT32(1U, script.rx_count);
    assert_len_outcome(NULL, 0U, 1U, 1U, (len_counters_t){1U, 0U, 0U, 1U}, NULL);
}

void test_STS_ExecuteCommand_Reply_Filling_Buffer_Accepted(void) {
    uint8_t params[LEN_FULL_PARAMS];
    for (uint16_t i = 0U; i < LEN_FULL_PARAMS; i++) {
        params[i] = (uint8_t)(i + 1U);
    }
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, params, LEN_FULL_PARAMS, len_reply);
    const mock_step_t steps[] = { {len_reply, LEN_FULL_REPLY, STS_OK} };
    use_len_bus(steps, 1U, 0U);
    uint8_t out[LEN_FULL_PARAMS] = {0};
    uint16_t out_len = 0U;
    sts_cmd_t cmd = {
        .instruction      = STS_INST_READ,
        .tx_params        = NULL,
        .tx_param_len     = 0U,
        .expected_rx_len  = LEN_FULL_REPLY,
        .rx_params_out    = out,
        .rx_params_size   = LEN_FULL_PARAMS,
        .rx_param_len_out = &out_len
    };

    TEST_ASSERT_EQUAL_INT(STS_OK, sts_execute_command(&len_servo, &cmd));
    TEST_ASSERT_EQUAL_UINT16(LEN_FULL_PARAMS, out_len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(params, out, LEN_FULL_PARAMS);
    assert_len_outcome(NULL, 0U, 1U, 0U, (len_counters_t){1U, 0U, 0U, 0U}, NULL);
}

void test_STS_ExecuteCommand_Expected_Length_Below_Any_Reply(void) {
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, NULL, PAYLOAD_LEN_NONE, len_reply);
    const mock_step_t steps[] = { {len_reply, EXPECTED_WRITE_ACK_LEN, STS_OK} };
    use_len_bus(steps, 1U, 0U);
    sts_cmd_t cmd = {
        .instruction      = STS_INST_READ,
        .tx_params        = NULL,
        .tx_param_len     = 0U,
        .expected_rx_len  = LEN_EXPECTED_BELOW_REPLY,
        .rx_params_out    = NULL,
        .rx_params_size   = 0U,
        .rx_param_len_out = NULL
    };

    TEST_ASSERT_EQUAL_INT(STS_ERR_MALFORMED, sts_execute_command(&len_servo, &cmd));
    assert_len_outcome(NULL, 0U, 1U, 1U, (len_counters_t){1U, 0U, 0U, 1U}, NULL);
}

/* A broadcast write is a write: a transmit failure is final, even with retries configured. */
void test_STS_Broadcast_Write_Transmit_Failure_Is_Final(void) {
    const mock_step_t steps[] = { {NULL, 0U, STS_ERR_TX_FAIL}, {NULL, 0U, STS_OK} };
    use_len_bus(steps, 2U, LEN_RETRIES);
    len_servo.id = STS_ID_BROADCAST_SYNC;

    TEST_ASSERT_EQUAL_INT(STS_ERR_TX_FAIL, STS_Write8(&len_servo, STS_REG_TORQUE_ENABLE, STS_TORQUE_ENABLE));
    TEST_ASSERT_EQUAL_UINT32(0U, script.rx_count);
    assert_len_outcome(len_broadcast_torque_on, sizeof(len_broadcast_torque_on), 1U, 0U,
                       (len_counters_t){1U, 0U, 0U, 1U}, NULL);
}

void test_STS_Broadcast_Write_First_Attempt_No_Save(void) {
    const mock_step_t steps[] = { {NULL, 0U, STS_OK} };
    use_len_bus(steps, 1U, LEN_RETRIES);
    len_servo.id = STS_ID_BROADCAST_SYNC;

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_Write8(&len_servo, STS_REG_TORQUE_ENABLE, STS_TORQUE_ENABLE));
    TEST_ASSERT_EQUAL_UINT32(0U, script.rx_count);
    assert_len_outcome(len_broadcast_torque_on, sizeof(len_broadcast_torque_on), 1U, 0U,
                       (len_counters_t){1U, 0U, 0U, 0U}, NULL);
}

/* ==========================================================================
 * READ AND WRITE RETRIES
 * ========================================================================== */

#define RT_STEPS                    1000U
#define RT_FOREIGN_ID               20U
#define RT_ACK_LEN_BYTE             0x02U     /* Length byte of a write acknowledgement */
#define RT_LEN_BITS                 8U
#define RT_STAGE1_ONLY              4U        /* Header, ID and length byte: a reply cut before stage 2 */
#define RT_CORRUPT_BYTE             0xEEU

/* 1000 steps CW written alone to ID 10: WRITE16 0x2A, 1000 with the direction bit. */
static const uint8_t rt_step_packet[] = {0xFFU, 0xFFU, 0x0AU, 0x05U, 0x03U, 0x2AU, 0xE8U, 0x83U, 0x58U};

static uint8_t rt_ack[EXPECTED_WRITE_ACK_LEN];
static uint8_t rt_ack_hw[EXPECTED_WRITE_ACK_LEN];
static uint8_t rt_pos_hw[EXPECTED_READ16_ACK_LEN];
static uint8_t rt_bad[EXPECTED_READ16_ACK_LEN];

/* Guarded bus with retries, plus the acknowledgement and hardware-status replies. */
static void use_rt_bus(const mock_step_t *steps, uint16_t step_count, uint8_t read_retries) {
    const uint8_t pos[STS_DATA_LEN_16BIT] = { 0x00U, 0x08U };
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, NULL, PAYLOAD_LEN_NONE, rt_ack);
    simulate_servo_response(TEST_VALID_ID, STS_BIT_ERR_OVERHEAT, NULL, PAYLOAD_LEN_NONE, rt_ack_hw);
    simulate_servo_response(TEST_VALID_ID, STS_BIT_ERR_OVERHEAT, pos, STS_DATA_LEN_16BIT, rt_pos_hw);
    use_len_bus(steps, step_count, read_retries);
}

static sts_result_t rt_read(uint16_t *pos) {
    *pos = LEN_POSITION_SENTINEL;
    return STS_GetPresentPosition(&len_servo, pos);
}

static sts_result_t rt_write(void) {
    return STS_Write16(&len_servo, STS_REG_GOAL_POSITION, RT_STEPS | STS_SPEED_DIRECTION_BIT);
}

void test_STS_Read_Valid_Reply_One_Attempt(void) {
    const mock_step_t steps[] = { {len_valid, EXPECTED_READ16_ACK_LEN, STS_OK} };
    use_rt_bus(steps, 1U, LEN_RETRIES);
    uint16_t pos;

    TEST_ASSERT_EQUAL_INT(STS_OK, rt_read(&pos));
    TEST_ASSERT_EQUAL_HEX16(LEN_POSITION_VALUE, pos);
    assert_len_outcome(len_read_position, sizeof(len_read_position), 1U, 0U, (len_counters_t){1U, 0U, 0U, 0U}, NULL);
}

void test_STS_Write_Valid_Ack_One_Attempt(void) {
    const mock_step_t steps[] = { {rt_ack, EXPECTED_WRITE_ACK_LEN, STS_OK} };
    use_rt_bus(steps, 1U, LEN_RETRIES);

    TEST_ASSERT_EQUAL_INT(STS_OK, rt_write());
    assert_len_outcome(rt_step_packet, sizeof(rt_step_packet), 1U, 0U, (len_counters_t){1U, 0U, 0U, 0U}, NULL);
}

void test_STS_Read_Retried_After_Lost_Reply(void) {
    const mock_step_t steps[] = { {NULL, 0U, STS_OK}, {len_valid, EXPECTED_READ16_ACK_LEN, STS_OK} };
    use_rt_bus(steps, 2U, LEN_RETRIES);
    uint16_t pos;

    TEST_ASSERT_EQUAL_INT(STS_OK, rt_read(&pos));
    TEST_ASSERT_EQUAL_HEX16(LEN_POSITION_VALUE, pos);
    assert_len_outcome(len_read_position, sizeof(len_read_position), 2U, 1U, (len_counters_t){1U, 1U, 1U, 0U}, NULL);
}

/* The servo may have moved: a lost acknowledgement must not resend a relative step. */
void test_STS_Write_Not_Retried_After_Lost_Ack(void) {
    const mock_step_t steps[] = { {NULL, 0U, STS_OK}, {rt_ack, EXPECTED_WRITE_ACK_LEN, STS_OK} };
    use_rt_bus(steps, 2U, LEN_RETRIES);

    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, rt_write());
    assert_len_outcome(rt_step_packet, sizeof(rt_step_packet), 1U, 0U, (len_counters_t){1U, 0U, 0U, 1U}, NULL);
}

void test_STS_Read_Every_Attempt_Lost(void) {
    use_rt_bus(NULL, 0U, LEN_RETRIES);
    uint16_t pos;

    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, rt_read(&pos));
    TEST_ASSERT_EQUAL_HEX16(LEN_POSITION_SENTINEL, pos);
    assert_len_outcome(len_read_position, sizeof(len_read_position), 3U, 2U, (len_counters_t){1U, 2U, 0U, 1U}, NULL);
}

void test_STS_Write_Every_Ack_Lost(void) {
    use_rt_bus(NULL, 0U, LEN_RETRIES);

    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, rt_write());
    assert_len_outcome(rt_step_packet, sizeof(rt_step_packet), 1U, 0U, (len_counters_t){1U, 0U, 0U, 1U}, NULL);
}

void test_STS_Read_Hardware_Status_Not_Retried(void) {
    const mock_step_t steps[] = { {rt_pos_hw, EXPECTED_READ16_ACK_LEN, STS_OK}, {len_valid, EXPECTED_READ16_ACK_LEN, STS_OK} };
    use_rt_bus(steps, 2U, LEN_RETRIES);
    uint16_t pos;

    TEST_ASSERT_EQUAL_INT(STS_ERR_HARDWARE, rt_read(&pos));
    assert_len_outcome(len_read_position, sizeof(len_read_position), 1U, 0U, (len_counters_t){1U, 0U, 0U, 0U}, NULL);
}

void test_STS_Write_Hardware_Status_Not_Retried(void) {
    const mock_step_t steps[] = { {rt_ack_hw, EXPECTED_WRITE_ACK_LEN, STS_OK}, {rt_ack, EXPECTED_WRITE_ACK_LEN, STS_OK} };
    use_rt_bus(steps, 2U, LEN_RETRIES);

    TEST_ASSERT_EQUAL_INT(STS_ERR_HARDWARE, rt_write());
    assert_len_outcome(rt_step_packet, sizeof(rt_step_packet), 1U, 0U, (len_counters_t){1U, 0U, 0U, 0U}, NULL);
}

/* --- One failure class on the first attempt, then a valid reply --- */

typedef enum {
    RT_TX_FAIL, RT_TX_BUSY, RT_TX_RX_FAIL, RT_LOST, RT_STAGE1_RX_FAIL, RT_LEN_MISMATCH, RT_LEN_OVERSIZE,
    RT_STAGE2_TIMEOUT, RT_STAGE2_RX_FAIL, RT_CHECKSUM, RT_HEADER, RT_ID_MISMATCH,
    RT_TX_HARDWARE, RT_STAGE1_HARDWARE, RT_STAGE2_HARDWARE, RT_CLASS_COUNT
} rt_class_t;

typedef struct {
    const char  *name;
    sts_result_t code;           /* What the failing attempt returns */
    uint32_t     engine_flushes; /* Flushes inside the failing attempt (length mismatch path) */
} rt_class_info_t;

static const rt_class_info_t rt_classes[RT_CLASS_COUNT] = {
    [RT_TX_FAIL]        = {"transmit TX_FAIL", STS_ERR_TX_FAIL, 0U},
    [RT_TX_BUSY]        = {"transmit BUSY", STS_ERR_BUSY, 0U},
    [RT_TX_RX_FAIL]     = {"transmit RX_FAIL", STS_ERR_RX_FAIL, 0U},
    [RT_LOST]           = {"reply lost", STS_ERR_TIMEOUT, 0U},
    [RT_STAGE1_RX_FAIL] = {"stage 1 RX_FAIL", STS_ERR_RX_FAIL, 0U},
    [RT_LEN_MISMATCH]   = {"length mismatch", STS_ERR_MALFORMED, 1U},
    [RT_LEN_OVERSIZE]   = {"oversize length", STS_ERR_MALFORMED, 1U},
    [RT_STAGE2_TIMEOUT] = {"stage 2 timeout", STS_ERR_TIMEOUT, 0U},
    [RT_STAGE2_RX_FAIL] = {"stage 2 RX_FAIL", STS_ERR_RX_FAIL, 0U},
    [RT_CHECKSUM]       = {"checksum", STS_ERR_CHECKSUM, 0U},
    [RT_HEADER]         = {"header", STS_ERR_HEADER, 0U},
    [RT_ID_MISMATCH]    = {"ID mismatch", STS_ERR_ID_MISMATCH, 0U},
    /* A port must not return STS_ERR_HARDWARE. One that does has failed: the servo flagged nothing. */
    [RT_TX_HARDWARE]     = {"transmit HARDWARE", STS_ERR_RX_FAIL, 0U},
    [RT_STAGE1_HARDWARE] = {"stage 1 HARDWARE", STS_ERR_RX_FAIL, 0U},
    [RT_STAGE2_HARDWARE] = {"stage 2 HARDWARE", STS_ERR_RX_FAIL, 0U},
};

/* First step for class c, corrupting a copy of the valid reply where the class needs it. */
static mock_step_t rt_failing_step(rt_class_t c, const uint8_t *valid, uint16_t len) {
    memcpy(rt_bad, valid, len);
    mock_step_t step = { rt_bad, len, STS_OK };
    switch (c) {
        case RT_TX_FAIL:        step = (mock_step_t){ NULL, 0U, STS_ERR_TX_FAIL }; break;
        case RT_TX_BUSY:        step = (mock_step_t){ NULL, 0U, STS_ERR_BUSY }; break;
        case RT_TX_RX_FAIL:     step = (mock_step_t){ NULL, 0U, STS_ERR_RX_FAIL }; break;
        case RT_LOST:           step = (mock_step_t){ NULL, 0U, STS_OK }; break;
        case RT_STAGE1_RX_FAIL: script.rx_fail_call = 1U; script.rx_fail_result = STS_ERR_RX_FAIL; break;
        case RT_LEN_MISMATCH:   rt_bad[IDX_LENGTH_BYTE] = LEN_MISMATCH_BYTE; break;
        case RT_LEN_OVERSIZE:   rt_bad[IDX_LENGTH_BYTE] = LEN_OVERSIZE_BYTE; break;
        case RT_STAGE2_TIMEOUT: step.reply_len = RT_STAGE1_ONLY; break;
        case RT_STAGE2_RX_FAIL: script.rx_fail_call = 2U; script.rx_fail_result = STS_ERR_RX_FAIL; break;
        case RT_CHECKSUM:       rt_bad[len - 1U] ^= CORRUPT_CHECKSUM_MASK; break;
        case RT_HEADER:         rt_bad[IDX_HEADER_START] = RT_CORRUPT_BYTE; break;
        case RT_ID_MISMATCH:    rt_bad[STS_IDX_ID] = RT_FOREIGN_ID; break;
        case RT_TX_HARDWARE:     step = (mock_step_t){ NULL, 0U, STS_ERR_HARDWARE }; break;
        case RT_STAGE1_HARDWARE: script.rx_fail_call = 1U; script.rx_fail_result = STS_ERR_HARDWARE; break;
        case RT_STAGE2_HARDWARE: script.rx_fail_call = 2U; script.rx_fail_result = STS_ERR_HARDWARE; break;
        default: break;
    }
    return step;
}

void test_STS_Read_Retried_After_Every_Failure_Class(void) {
    for (uint32_t c = 0U; c < RT_CLASS_COUNT; c++) {
        mock_step_t steps[2] = { { NULL, 0U, STS_OK }, {len_valid, EXPECTED_READ16_ACK_LEN, STS_OK} };
        use_rt_bus(NULL, 0U, LEN_RETRIES);     /* builds len_valid before it is copied */
        steps[0] = rt_failing_step((rt_class_t)c, len_valid, EXPECTED_READ16_ACK_LEN);
        script.steps = steps;
        script.step_count = 2U;
        uint16_t pos;

        TEST_ASSERT_EQUAL_INT_MESSAGE(STS_OK, rt_read(&pos), rt_classes[c].name);
        TEST_ASSERT_EQUAL_HEX16_MESSAGE(LEN_POSITION_VALUE, pos, rt_classes[c].name);
        assert_len_outcome(len_read_position, sizeof(len_read_position), 2U, 1U + rt_classes[c].engine_flushes,
                           (len_counters_t){1U, 1U, 1U, 0U}, rt_classes[c].name);
    }
}

void test_STS_Write_Not_Retried_After_Any_Failure_Class(void) {
    for (uint32_t c = 0U; c < RT_CLASS_COUNT; c++) {
        mock_step_t steps[2] = { { NULL, 0U, STS_OK }, {rt_ack, EXPECTED_WRITE_ACK_LEN, STS_OK} };
        use_rt_bus(NULL, 0U, LEN_RETRIES);
        steps[0] = rt_failing_step((rt_class_t)c, rt_ack, EXPECTED_WRITE_ACK_LEN);
        script.steps = steps;
        script.step_count = 2U;

        TEST_ASSERT_EQUAL_INT_MESSAGE(rt_classes[c].code, rt_write(), rt_classes[c].name);
        assert_len_outcome(rt_step_packet, sizeof(rt_step_packet), 1U, rt_classes[c].engine_flushes,
                           (len_counters_t){1U, 0U, 0U, 1U}, rt_classes[c].name);
    }
}

void test_STS_Read_Not_Retried_With_Zero_Read_Retries(void) {
    const mock_step_t steps[] = { {NULL, 0U, STS_OK}, {len_valid, EXPECTED_READ16_ACK_LEN, STS_OK} };
    use_rt_bus(steps, 2U, 0U);
    uint16_t pos;

    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, rt_read(&pos));
    assert_len_outcome(len_read_position, sizeof(len_read_position), 1U, 0U, (len_counters_t){1U, 0U, 0U, 1U}, NULL);
}

void test_STS_Write_Not_Retried_With_Zero_Read_Retries(void) {
    const mock_step_t steps[] = { {NULL, 0U, STS_OK}, {rt_ack, EXPECTED_WRITE_ACK_LEN, STS_OK} };
    use_rt_bus(steps, 2U, 0U);

    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, rt_write());
    assert_len_outcome(rt_step_packet, sizeof(rt_step_packet), 1U, 0U, (len_counters_t){1U, 0U, 0U, 1U}, NULL);
}

/* A corrupted ID byte (0xFF) in a reply from ID 4 parses as INVALID_LEN: a wire fault, so a read retries it. */
#define RT_INVALID_LEN_ID           4U
void test_STS_Read_Retried_After_Invalid_Length_Reply(void) {
    const uint8_t pos[STS_DATA_LEN_16BIT] = { 0x00U, 0x08U };
    uint8_t good[EXPECTED_READ16_ACK_LEN];
    simulate_servo_response(RT_INVALID_LEN_ID, STS_STATUS_OK, pos, STS_DATA_LEN_16BIT, good);
    memcpy(rt_bad, good, sizeof(good));
    rt_bad[STS_IDX_ID] = TEST_DUMMY_BYTE_FF;

    /* Without retries the corrupted reply alone gives INVALID_LEN. */
    const mock_step_t once[] = { {rt_bad, EXPECTED_READ16_ACK_LEN, STS_OK} };
    use_rt_bus(once, 1U, 0U);
    (void)STS_Servo_Init(&len_servo, &len_bus.bus, RT_INVALID_LEN_ID);
    uint16_t pos_out;
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_LEN, rt_read(&pos_out));

    const mock_step_t steps[] = { {rt_bad, EXPECTED_READ16_ACK_LEN, STS_OK}, {good, EXPECTED_READ16_ACK_LEN, STS_OK} };
    use_rt_bus(steps, 2U, LEN_RETRIES);
    memcpy(rt_bad, good, sizeof(good));
    rt_bad[STS_IDX_ID] = TEST_DUMMY_BYTE_FF;
    (void)STS_Servo_Init(&len_servo, &len_bus.bus, RT_INVALID_LEN_ID);

    TEST_ASSERT_EQUAL_INT(STS_OK, rt_read(&pos_out));
    TEST_ASSERT_EQUAL_HEX16(LEN_POSITION_VALUE, pos_out);
    assert_len_outcome(NULL, 0U, 2U, 1U, (len_counters_t){1U, 1U, 1U, 0U}, NULL);
}

/* --- Caller errors and reported codes --- */

void test_STS_Read_Stops_On_Transport_Null_Pointer(void) {
    const mock_step_t steps[] = { {NULL, 0U, STS_ERR_NULL_PTR}, {len_valid, EXPECTED_READ16_ACK_LEN, STS_OK} };
    use_rt_bus(steps, 2U, LEN_RETRIES);
    uint16_t pos;

    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, rt_read(&pos));
    assert_len_outcome(len_read_position, sizeof(len_read_position), 1U, 0U, (len_counters_t){1U, 0U, 0U, 1U}, NULL);
}

/* Another port may reject an argument with INVALID_PARAM: it would fail the same way again. */
void test_STS_Read_Stops_On_Transport_Invalid_Param(void) {
    const mock_step_t steps[] = { {NULL, 0U, STS_ERR_INVALID_PARAM}, {len_valid, EXPECTED_READ16_ACK_LEN, STS_OK} };
    use_rt_bus(steps, 2U, LEN_RETRIES);
    uint16_t pos;

    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, rt_read(&pos));
    assert_len_outcome(len_read_position, sizeof(len_read_position), 1U, 0U, (len_counters_t){1U, 0U, 0U, 1U}, NULL);
}

void test_STS_Write_Returns_Transport_Null_Pointer(void) {
    const mock_step_t steps[] = { {NULL, 0U, STS_ERR_NULL_PTR}, {rt_ack, EXPECTED_WRITE_ACK_LEN, STS_OK} };
    use_rt_bus(steps, 2U, LEN_RETRIES);

    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, rt_write());
    assert_len_outcome(rt_step_packet, sizeof(rt_step_packet), 1U, 0U, (len_counters_t){1U, 0U, 0U, 1U}, NULL);
}

/* An output buffer too small for the reply fails the same way every time: one attempt. */
void test_STS_Read_Stops_On_Caller_Buffer_Too_Small(void) {
    const mock_step_t steps[] = { {len_valid, EXPECTED_READ16_ACK_LEN, STS_OK},
                                  {len_valid, EXPECTED_READ16_ACK_LEN, STS_OK},
                                  {len_valid, EXPECTED_READ16_ACK_LEN, STS_OK} };
    use_rt_bus(steps, 3U, LEN_RETRIES);
    const uint8_t params[] = { 0x38U, STS_DATA_LEN_16BIT };
    uint8_t out[1] = {0};
    uint16_t out_len = 0U;
    sts_cmd_t cmd = {
        .instruction      = STS_INST_READ,
        .tx_params        = params,
        .tx_param_len     = sizeof(params),
        .expected_rx_len  = EXPECTED_READ16_ACK_LEN,
        .rx_params_out    = out,
        .rx_params_size   = sizeof(out),
        .rx_param_len_out = &out_len
    };

    TEST_ASSERT_EQUAL_INT(STS_ERR_BUF_TOO_SMALL, sts_execute_read(&len_servo, &cmd));
    assert_len_outcome(len_read_position, sizeof(len_read_position), 1U, 0U, (len_counters_t){1U, 0U, 0U, 1U}, NULL);
}

void test_STS_Read_Reports_Last_Attempt_Code(void) {
    const mock_step_t steps[] = { {rt_bad, EXPECTED_READ16_ACK_LEN, STS_OK}, {NULL, 0U, STS_OK}, {NULL, 0U, STS_OK} };
    use_rt_bus(NULL, 0U, LEN_RETRIES);
    memcpy(rt_bad, len_valid, EXPECTED_READ16_ACK_LEN);
    rt_bad[EXPECTED_READ16_ACK_LEN - 1U] ^= CORRUPT_CHECKSUM_MASK;
    script.steps = steps;
    script.step_count = 3U;
    uint16_t pos;

    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, rt_read(&pos));
    assert_len_outcome(len_read_position, sizeof(len_read_position), 3U, 2U, (len_counters_t){1U, 2U, 0U, 1U}, NULL);
}

void test_STS_Write_Reports_First_And_Only_Code(void) {
    const mock_step_t steps[] = { {rt_bad, EXPECTED_WRITE_ACK_LEN, STS_OK}, {NULL, 0U, STS_OK}, {NULL, 0U, STS_OK} };
    use_rt_bus(NULL, 0U, LEN_RETRIES);
    memcpy(rt_bad, rt_ack, EXPECTED_WRITE_ACK_LEN);
    rt_bad[EXPECTED_WRITE_ACK_LEN - 1U] ^= CORRUPT_CHECKSUM_MASK;
    script.steps = steps;
    script.step_count = 3U;

    TEST_ASSERT_EQUAL_INT(STS_ERR_CHECKSUM, rt_write());
    assert_len_outcome(rt_step_packet, sizeof(rt_step_packet), 1U, 0U, (len_counters_t){1U, 0U, 0U, 1U}, NULL);
}

void test_STS_Read_Hardware_Status_After_Lost_Reply(void) {
    const mock_step_t steps[] = { {NULL, 0U, STS_OK}, {rt_pos_hw, EXPECTED_READ16_ACK_LEN, STS_OK} };
    use_rt_bus(steps, 2U, LEN_RETRIES);
    uint16_t pos;

    TEST_ASSERT_EQUAL_INT(STS_ERR_HARDWARE, rt_read(&pos));
    assert_len_outcome(len_read_position, sizeof(len_read_position), 2U, 1U, (len_counters_t){1U, 1U, 0U, 0U}, NULL);
}

void test_STS_Write_Lost_Ack_Hides_Later_Hardware_Status(void) {
    const mock_step_t steps[] = { {NULL, 0U, STS_OK}, {rt_ack_hw, EXPECTED_WRITE_ACK_LEN, STS_OK} };
    use_rt_bus(steps, 2U, LEN_RETRIES);

    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, rt_write());
    assert_len_outcome(rt_step_packet, sizeof(rt_step_packet), 1U, 0U, (len_counters_t){1U, 0U, 0U, 1U}, NULL);
}

/* --- A corrupted acknowledgement must not resend the write --- */

void test_STS_Write_Not_Retried_After_Any_Ack_Length_Bit_Flip(void) {
    char msg[24];
    for (uint32_t bit = 0U; bit < RT_LEN_BITS; bit++) {
        mock_step_t steps[2] = { { rt_bad, EXPECTED_WRITE_ACK_LEN, STS_OK }, {rt_ack, EXPECTED_WRITE_ACK_LEN, STS_OK} };
        use_rt_bus(steps, 2U, LEN_RETRIES);
        memcpy(rt_bad, rt_ack, EXPECTED_WRITE_ACK_LEN);
        rt_bad[IDX_LENGTH_BYTE] = (uint8_t)(RT_ACK_LEN_BYTE ^ (1U << bit));
        (void)snprintf(msg, sizeof(msg), "length byte 0x%02X", (unsigned)rt_bad[IDX_LENGTH_BYTE]);

        TEST_ASSERT_EQUAL_INT_MESSAGE(STS_ERR_MALFORMED, rt_write(), msg);
        assert_len_outcome(rt_step_packet, sizeof(rt_step_packet), 1U, 1U, (len_counters_t){1U, 0U, 0U, 1U}, msg);
    }
}

/* --- Every API function --- */

typedef sts_result_t (*rt_call_t)(sts_servo_t *servo);
typedef struct {
    const char *name;
    rt_call_t   call;
    uint16_t    reply_len;
} rt_api_t;

/* Each read starts with RT_UNTOUCHED in its variable; rt_value shows what is in there afterwards. */
#define RT_UNTOUCHED                99
static int32_t rt_value;
#define RT_READ(fn, type, call) \
    static sts_result_t fn(sts_servo_t *s) { type v = RT_UNTOUCHED; sts_result_t res = (call); rt_value = v; return res; }

RT_READ(rt_get_position, uint16_t, STS_GetPresentPosition(s, &v))
RT_READ(rt_get_speed, int16_t, STS_GetPresentSpeed(s, &v))
RT_READ(rt_get_load, int16_t, STS_GetPresentLoad(s, &v))
RT_READ(rt_get_voltage, uint8_t, STS_GetPresentVoltage(s, &v))
RT_READ(rt_get_temp, uint8_t, STS_GetPresentTemperature(s, &v))
RT_READ(rt_get_moving, uint8_t, STS_GetMovingStatus(s, &v))
RT_READ(rt_read8, uint8_t, STS_Read8(s, STS_REG_PRESENT_TEMP, &v))
RT_READ(rt_read16, uint16_t, STS_Read16(s, STS_REG_PRESENT_POSITION, &v))
static sts_result_t rt_ping(sts_servo_t *s) { return STS_servo_ping(s); }

static const rt_api_t rt_reads[] = {
    {"GetPresentPosition", rt_get_position, EXPECTED_READ16_ACK_LEN},
    {"GetPresentSpeed", rt_get_speed, EXPECTED_READ16_ACK_LEN},
    {"GetPresentLoad", rt_get_load, EXPECTED_READ16_ACK_LEN},
    {"GetPresentVoltage", rt_get_voltage, EXPECTED_READ8_ACK_LEN},
    {"GetPresentTemperature", rt_get_temp, EXPECTED_READ8_ACK_LEN},
    {"GetMovingStatus", rt_get_moving, EXPECTED_READ8_ACK_LEN},
    {"Read8", rt_read8, EXPECTED_READ8_ACK_LEN},
    {"Read16", rt_read16, EXPECTED_READ16_ACK_LEN},
    {"servo_ping", rt_ping, EXPECTED_WRITE_ACK_LEN},
};

static sts_result_t rt_torque(sts_servo_t *s)  { return STS_SetTorqueEnable(s, STS_TORQUE_DISABLE); }
static sts_result_t rt_speed(sts_servo_t *s)   { return STS_SetTargetSpeed(s, RT_STEPS, STS_DIR_CW); }
static sts_result_t rt_accel(sts_servo_t *s)   { return STS_SetTargetAcceleration(s, TEST_VAL_8BIT); }
static sts_result_t rt_pwm(sts_servo_t *s)     { return STS_SetTargetPWM(s, RT_STEPS, STS_DIR_CW); }
static sts_result_t rt_limit(sts_servo_t *s)   { return STS_SetTorqueLimit(s, RT_STEPS); }
static sts_result_t rt_write8(sts_servo_t *s)  { return STS_Write8(s, STS_REG_TORQUE_ENABLE, STS_TORQUE_ENABLE); }
static sts_result_t rt_write16(sts_servo_t *s) { return STS_Write16(s, STS_REG_GOAL_POSITION, LEN_POSITION_VALUE); }

/* The functions that write to a setting read the servo's lock first and have their own tests. */
static const rt_api_t rt_writes[] = {
    {"SetTorqueEnable", rt_torque, 0U}, {"SetTargetSpeed", rt_speed, 0U}, {"SetTargetAcceleration", rt_accel, 0U},
    {"SetTargetPWM", rt_pwm, 0U}, {"SetTorqueLimit", rt_limit, 0U}, {"Write8", rt_write8, 0U}, {"Write16", rt_write16, 0U},
};

void test_STS_Every_Read_Function_Retried(void) {
    for (uint32_t i = 0U; i < (uint32_t)(sizeof(rt_reads) / sizeof(rt_reads[0])); i++) {
        uint8_t reply[EXPECTED_READ16_ACK_LEN] = {0};
        const uint8_t zeros[STS_DATA_LEN_16BIT] = {0};
        simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, zeros, (uint16_t)(rt_reads[i].reply_len - EXPECTED_WRITE_ACK_LEN), reply);
        const mock_step_t steps[] = { {NULL, 0U, STS_OK}, {reply, rt_reads[i].reply_len, STS_OK} };
        use_rt_bus(steps, 2U, LEN_RETRIES);

        TEST_ASSERT_EQUAL_INT_MESSAGE(STS_OK, rt_reads[i].call(&len_servo), rt_reads[i].name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(2U, script.tx_count, rt_reads[i].name);
        TEST_ASSERT_EQUAL_UINT16_MESSAGE(script.tx_log_len[0], script.tx_log_len[1], rt_reads[i].name);
        TEST_ASSERT_EQUAL_HEX8_ARRAY_MESSAGE(script.tx_log[0], script.tx_log[1], script.tx_log_len[0], rt_reads[i].name);
        assert_len_outcome(NULL, 0U, 2U, 1U, (len_counters_t){1U, 1U, 1U, 0U}, rt_reads[i].name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(EXPECTED_REPLY_TIMEOUT_MS, script.last_timeout_ms, rt_reads[i].name);
    }
}

/* 0 would look like a servo at rest, so a failed read writes nothing, whatever went wrong. */
void test_STS_Telemetry_Preserves_State_On_Any_Failure(void) {
    const uint8_t one = 1U;
    uint8_t valid8[EXPECTED_READ8_ACK_LEN];
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, &one, PAYLOAD_LEN_1_BYTE, valid8);

    for (uint32_t i = 0U; rt_reads[i].call != rt_ping; i++) {   /* the ping is the last one and has no value */
        const uint16_t len = rt_reads[i].reply_len;
        for (uint32_t c = 0U; c < RT_CLASS_COUNT; c++) {
            use_rt_bus(NULL, 0U, 0U);     /* builds len_valid before it is copied */
            const mock_step_t step = rt_failing_step((rt_class_t)c, (len == EXPECTED_READ8_ACK_LEN) ? valid8 : len_valid, len);
            script.steps = &step;
            script.step_count = 1U;

            TEST_ASSERT_EQUAL_INT_MESSAGE(rt_classes[c].code, rt_reads[i].call(&len_servo), rt_reads[i].name);
            TEST_ASSERT_EQUAL_INT32_MESSAGE(RT_UNTOUCHED, rt_value, rt_reads[i].name);
        }
    }
}

/* Address and length from Feetech's table: another register would bring a wrong value that looks right. */
void test_STS_Every_Read_Function_Asks_For_Its_Register(void) {
    static const uint8_t asked[][2] = {
        {0x38U, 2U}, {0x3AU, 2U}, {0x3CU, 2U}, {0x3EU, 1U}, {0x3FU, 1U}, {0x42U, 1U}, {0x3FU, 1U}, {0x38U, 2U},
    };
    for (uint32_t i = 0U; i < (uint32_t)(sizeof(asked) / sizeof(asked[0])); i++) {
        use_rt_bus(NULL, 0U, 0U);

        TEST_ASSERT_EQUAL_INT_MESSAGE(STS_ERR_TIMEOUT, rt_reads[i].call(&len_servo), rt_reads[i].name);
        TEST_ASSERT_EQUAL_HEX8_ARRAY_MESSAGE(asked[i], &script.tx_log[0][STS_IDX_PARAM_START], 2U, rt_reads[i].name);
    }
}

void test_STS_Every_Write_Function_Single_Attempt(void) {
    for (uint32_t i = 0U; i < (uint32_t)(sizeof(rt_writes) / sizeof(rt_writes[0])); i++) {
        use_rt_bus(NULL, 0U, LEN_RETRIES);

        TEST_ASSERT_EQUAL_INT_MESSAGE(STS_ERR_TIMEOUT, rt_writes[i].call(&len_servo), rt_writes[i].name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(EXPECTED_INST_WRITE, script.tx_log[0][STS_IDX_INSTRUCTION], rt_writes[i].name);
        assert_len_outcome(NULL, 0U, 1U, 0U, (len_counters_t){1U, 0U, 0U, 1U}, rt_writes[i].name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(EXPECTED_REPLY_TIMEOUT_MS, script.last_timeout_ms, rt_writes[i].name);
    }
}


/* --- Engine state between attempts --- */

static uint16_t short_rx_cut;   /* 0 = normal; otherwise a stage-2 receive gets this many bytes but reports OK */

/* Like the STM32 port on a short frame: returns OK although fewer bytes arrived than were requested. */
static sts_result_t short_ok_rx(sts_bus_t *bus, uint8_t *data, uint16_t len, uint32_t timeout_ms) {
    if (short_rx_cut != 0U && data != bus->rx_buf && len > short_rx_cut) {   /* stage 2 only */
        (void)mock_script_rx(bus, data, short_rx_cut, timeout_ms);
        return STS_OK;
    }
    return mock_script_rx(bus, data, len, timeout_ms);
}

/* A repeated read cut short must not be completed by the previous reply's bytes left in rx_buf. */
void test_STS_Read_Short_Reply_Not_Completed_By_Stale_Buffer(void) {
    const mock_step_t steps[] = { {len_valid, EXPECTED_READ16_ACK_LEN, STS_OK},
                                  {len_valid, EXPECTED_READ16_ACK_LEN - 2U, STS_OK} };
    use_rt_bus(steps, 2U, 0U);
    len_bus.bus.receive = short_ok_rx;
    uint16_t pos;

    short_rx_cut = 0U;
    TEST_ASSERT_EQUAL_INT(STS_OK, rt_read(&pos));
    TEST_ASSERT_EQUAL_HEX16(LEN_POSITION_VALUE, pos);

    short_rx_cut = STS_DATA_LEN_16BIT;   /* stage 2 wants 4 bytes, gets 2 */
    sts_result_t res = rt_read(&pos);
    short_rx_cut = 0U;
    TEST_ASSERT_NOT_EQUAL_INT(STS_OK, res);
    TEST_ASSERT_EQUAL_HEX16(LEN_POSITION_SENTINEL, pos);
}

/* Cuts stage 2 short on the second attempt only. */
static sts_result_t short_ok_rx_second_attempt(sts_bus_t *bus, uint8_t *data, uint16_t len, uint32_t timeout_ms) {
    short_rx_cut = (script.tx_count == 2U) ? STS_DATA_LEN_16BIT : 0U;
    return short_ok_rx(bus, data, len, timeout_ms);
}

/* A retry cut short must not be completed by the failed attempt's bytes left in rx_buf. */
void test_STS_Read_Retry_Short_Reply_Not_Completed_By_Failed_Attempt(void) {
    const mock_step_t steps[] = { {rt_bad, EXPECTED_READ16_ACK_LEN, STS_OK},
                                  {len_valid, EXPECTED_READ16_ACK_LEN - 2U, STS_OK} };
    use_rt_bus(steps, 2U, 1U);
    memcpy(rt_bad, len_valid, EXPECTED_READ16_ACK_LEN);
    rt_bad[IDX_HEADER_START] = RT_CORRUPT_BYTE;   /* attempt 1: full reply, header hit by noise */
    len_bus.bus.receive = short_ok_rx_second_attempt;
    uint16_t pos;

    sts_result_t res = rt_read(&pos);
    short_rx_cut = 0U;
    TEST_ASSERT_EQUAL_UINT32(2U, script.tx_count);
    TEST_ASSERT_NOT_EQUAL_INT(STS_OK, res);
    TEST_ASSERT_EQUAL_HEX16(LEN_POSITION_SENTINEL, pos);
}

/* ID 0xFF cannot be framed: the write is rejected and nothing is sent or counted. */
void test_STS_Write_Not_Sent_When_Packet_Cannot_Be_Built(void) {
    use_rt_bus(NULL, 0U, LEN_RETRIES);
    len_servo.id = STS_ID_BROADCAST_ASYNC;
    sts_bus_t snapshot;
    memcpy(&snapshot, &len_bus.bus, sizeof(snapshot));

    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_Write8(&len_servo, STS_REG_TORQUE_ENABLE, STS_TORQUE_ENABLE));
    TEST_ASSERT_EQUAL_UINT32(0U, script.tx_count);
    TEST_ASSERT_EQUAL_UINT32(snapshot.total_transactions, len_bus.bus.total_transactions);
    TEST_ASSERT_EQUAL_UINT32(snapshot.hard_failures, len_bus.bus.hard_failures);
}

/* ==========================================================================
 * VERIFIED WRITES
 * ========================================================================== */

#define VW_INST_READ                0x02U
#define VW_IDX_ADDRESS              5U
#define VW_IDX_VALUE                6U
#define VW_TORQUE_ON                1U
#define VW_TORQUE_OFF               0U
#define VW_ENABLE_INVALID           7U
#define VW_LIMIT                    500U
#define VW_LIMIT_OTHER              400U
#define VW_LIMIT_TOO_HIGH           1001U
#define VW_MODE_TOO_HIGH            9U
#define VW_NEW_ID                   11U
#define VW_REPLY_SLOTS              4U

static uint8_t vw_rb8[VW_REPLY_SLOTS][EXPECTED_READ8_ACK_LEN];
static uint8_t vw_rb16[VW_REPLY_SLOTS][EXPECTED_READ16_ACK_LEN];
static uint8_t vw_lock_closed[EXPECTED_READ8_ACK_LEN];

/* 8-bit read reply from ID 10 carrying v, in a slot. */
static const uint8_t *vw_read8(uint8_t slot, uint8_t v) {
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, &v, PAYLOAD_LEN_1_BYTE, vw_rb8[slot]);
    return vw_rb8[slot];
}

/* 16-bit read reply from ID 10 carrying v (little-endian), in a slot. */
static const uint8_t *vw_read16(uint8_t slot, uint16_t v) {
    const uint8_t p[STS_DATA_LEN_16BIT] = { (uint8_t)(v & 0xFFU), (uint8_t)(v >> 8U) };
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, p, STS_DATA_LEN_16BIT, vw_rb16[slot]);
    return vw_rb16[slot];
}

static void use_vw_bus(const mock_step_t *steps, uint16_t step_count) {
    const uint8_t closed = EXPECTED_LOCK_CLOSED;
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, &closed, PAYLOAD_LEN_1_BYTE, vw_lock_closed);
    use_rt_bus(steps, step_count, LEN_RETRIES);
}

/* Packets sent, in order: 'W' write and 'R' read at `reg`, 'L' read of the lock; each addressed to `ids[i]`. */
static void assert_vw_traffic(const char *kinds, const uint8_t *ids, uint8_t reg) {
    uint32_t n = (uint32_t)strlen(kinds);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(n, script.tx_count, "packet count");
    for (uint32_t i = 0U; i < n; i++) {
        uint8_t inst = (kinds[i] == 'W') ? EXPECTED_INST_WRITE : VW_INST_READ;
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(inst, script.tx_log[i][STS_IDX_INSTRUCTION], "instruction");
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(ids[i], script.tx_log[i][STS_IDX_ID], "packet id");
        TEST_ASSERT_EQUAL_HEX8_MESSAGE((kinds[i] == 'L') ? EXPECTED_REG_LOCK : reg, script.tx_log[i][VW_IDX_ADDRESS], "register");
    }
}

static const uint8_t vw_id10[] = {10U, 10U, 10U, 10U, 10U, 10U, 10U, 10U};

#define VW_ACK                      {rt_ack, EXPECTED_WRITE_ACK_LEN, STS_OK}
#define VW_LOST                     {NULL, 0U, STS_OK}
#define VW_CLOSED                   {vw_lock_closed, EXPECTED_READ8_ACK_LEN, STS_OK}
#define VW_RB8(slot, v)             {vw_read8((slot), (v)), EXPECTED_READ8_ACK_LEN, STS_OK}
#define VW_RB16(slot, v)            {vw_read16((slot), (v)), EXPECTED_READ16_ACK_LEN, STS_OK}
#define VW_COUNT(a)                 ((uint16_t)(sizeof(a) / sizeof((a)[0])))

/* --- Generic primitives: one write, one read-back, never a re-send --- */

void test_STS_Write8Verified_Confirmed(void) {
    const mock_step_t steps[] = { VW_ACK, VW_RB8(0U, VW_TORQUE_ON) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_Write8Verified(&len_servo, STS_REG_TORQUE_ENABLE, VW_TORQUE_ON));
    assert_vw_traffic("WR", vw_id10, STS_REG_TORQUE_ENABLE);
    TEST_ASSERT_EQUAL_HEX8(VW_TORQUE_ON, script.tx_log[0][VW_IDX_VALUE]);
}

void test_STS_Write8Verified_Mismatch_Not_Resent(void) {
    const mock_step_t steps[] = { VW_ACK, VW_RB8(0U, VW_TORQUE_OFF), VW_ACK, VW_RB8(1U, VW_TORQUE_ON) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_ERR_VERIFY, STS_Write8Verified(&len_servo, STS_REG_TORQUE_ENABLE, VW_TORQUE_ON));
    assert_vw_traffic("WR", vw_id10, STS_REG_TORQUE_ENABLE);
}

/* The acknowledgement was lost but the write took effect: the read-back proves it. */
void test_STS_Write8Verified_Lost_Ack_Confirmed_By_Read_Back(void) {
    const mock_step_t steps[] = { VW_LOST, VW_RB8(0U, VW_TORQUE_ON) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_Write8Verified(&len_servo, STS_REG_TORQUE_ENABLE, VW_TORQUE_ON));
    assert_vw_traffic("WR", vw_id10, STS_REG_TORQUE_ENABLE);
}

void test_STS_Write8Verified_Lost_Ack_Not_Applied(void) {
    const mock_step_t steps[] = { VW_LOST, VW_RB8(0U, VW_TORQUE_OFF), VW_ACK, VW_RB8(1U, VW_TORQUE_ON) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_ERR_VERIFY, STS_Write8Verified(&len_servo, STS_REG_TORQUE_ENABLE, VW_TORQUE_ON));
    assert_vw_traffic("WR", vw_id10, STS_REG_TORQUE_ENABLE);
}

void test_STS_Write8Verified_Read_Back_Failure_Reported(void) {
    const mock_step_t steps[] = { VW_ACK, VW_LOST, VW_LOST, VW_LOST, VW_ACK, VW_RB8(0U, VW_TORQUE_ON) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, STS_Write8Verified(&len_servo, STS_REG_TORQUE_ENABLE, VW_TORQUE_ON));
    assert_vw_traffic("WRRR", vw_id10, STS_REG_TORQUE_ENABLE);
}

void test_STS_Write16Verified_Confirmed(void) {
    const mock_step_t steps[] = { VW_ACK, VW_RB16(0U, VW_LIMIT) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_Write16Verified(&len_servo, STS_REG_TORQUE_LIMIT, VW_LIMIT));
    assert_vw_traffic("WR", vw_id10, STS_REG_TORQUE_LIMIT);
    TEST_ASSERT_EQUAL_UINT16(EXPECTED_WRITE16_PACKET_LEN, script.tx_log_len[0]);
    TEST_ASSERT_EQUAL_HEX8(STS_DATA_LEN_16BIT, script.tx_log[1][VW_IDX_VALUE]);
}

void test_STS_Write16Verified_Mismatch_Not_Resent(void) {
    const mock_step_t steps[] = { VW_ACK, VW_RB16(0U, VW_LIMIT_OTHER), VW_ACK, VW_RB16(1U, VW_LIMIT) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_ERR_VERIFY, STS_Write16Verified(&len_servo, STS_REG_TORQUE_LIMIT, VW_LIMIT));
    assert_vw_traffic("WR", vw_id10, STS_REG_TORQUE_LIMIT);
}

/* Nothing can be read back from a broadcast handle, so nothing is sent. */
void test_STS_WriteVerified_Rejects_Null_And_Broadcast(void) {
    use_vw_bus(NULL, 0U);
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, STS_Write8Verified(NULL, STS_REG_TORQUE_ENABLE, VW_TORQUE_ON));
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, STS_Write16Verified(NULL, STS_REG_TORQUE_LIMIT, VW_LIMIT));
    len_servo.id = STS_ID_BROADCAST_SYNC;
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_Write8Verified(&len_servo, STS_REG_TORQUE_ENABLE, VW_TORQUE_ON));
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_Write16Verified(&len_servo, STS_REG_TORQUE_LIMIT, VW_LIMIT));
    TEST_ASSERT_EQUAL_UINT32(0U, script.tx_count);
}

/* --- Absolute registers: re-sent once when the read-back differs or fails --- */

void test_STS_SetTorqueEnableVerified_Confirmed(void) {
    const mock_step_t steps[] = { VW_ACK, VW_RB8(0U, VW_TORQUE_OFF) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTorqueEnableVerified(&len_servo, VW_TORQUE_OFF));
    assert_vw_traffic("WR", vw_id10, STS_REG_TORQUE_ENABLE);
}

void test_STS_SetTorqueEnableVerified_Resent_Once_After_Mismatch(void) {
    const mock_step_t steps[] = { VW_ACK, VW_RB8(0U, VW_TORQUE_ON), VW_ACK, VW_RB8(1U, VW_TORQUE_OFF) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTorqueEnableVerified(&len_servo, VW_TORQUE_OFF));
    assert_vw_traffic("WRWR", vw_id10, STS_REG_TORQUE_ENABLE);
}

void test_STS_SetTorqueEnableVerified_Second_Mismatch_Final(void) {
    const mock_step_t steps[] = { VW_ACK, VW_RB8(0U, VW_TORQUE_ON), VW_ACK, VW_RB8(1U, VW_TORQUE_ON),
                                  VW_ACK, VW_RB8(2U, VW_TORQUE_OFF) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_ERR_VERIFY, STS_SetTorqueEnableVerified(&len_servo, VW_TORQUE_OFF));
    assert_vw_traffic("WRWR", vw_id10, STS_REG_TORQUE_ENABLE);
}

void test_STS_SetTorqueEnableVerified_Lost_Ack_Not_Resent_When_Applied(void) {
    const mock_step_t steps[] = { VW_LOST, VW_RB8(0U, VW_TORQUE_OFF) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTorqueEnableVerified(&len_servo, VW_TORQUE_OFF));
    assert_vw_traffic("WR", vw_id10, STS_REG_TORQUE_ENABLE);
}

void test_STS_SetTorqueEnableVerified_Resent_After_Failed_Read_Back(void) {
    const mock_step_t steps[] = { VW_ACK, VW_LOST, VW_LOST, VW_LOST, VW_ACK, VW_RB8(0U, VW_TORQUE_OFF) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTorqueEnableVerified(&len_servo, VW_TORQUE_OFF));
    assert_vw_traffic("WRRRWR", vw_id10, STS_REG_TORQUE_ENABLE);
}

void test_STS_SetTorqueEnableVerified_Second_Read_Back_Failure_Final(void) {
    const mock_step_t steps[] = { VW_ACK, VW_LOST, VW_LOST, VW_LOST, VW_ACK, VW_LOST, VW_LOST, VW_LOST,
                                  VW_ACK, VW_RB8(0U, VW_TORQUE_OFF) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, STS_SetTorqueEnableVerified(&len_servo, VW_TORQUE_OFF));
    assert_vw_traffic("WRRRWRRR", vw_id10, STS_REG_TORQUE_ENABLE);
}

void test_STS_SetTorqueEnableVerified_Rejects_Value_Other_Than_0_Or_1(void) {
    use_vw_bus(NULL, 0U);
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetTorqueEnableVerified(&len_servo, 2U));
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetTorqueEnableVerified(&len_servo, VW_ENABLE_INVALID));
    TEST_ASSERT_EQUAL_UINT32(0U, script.tx_count);
    TEST_ASSERT_EQUAL_UINT32(0U, script.rx_count);
}

void test_STS_SetTorqueEnableVerified_Rejects_Value_Wider_Than_8_Bits(void) {
    const uint32_t wide_enable     = 0x00000101U; /* 257: the low 8 bits are 1, the on value */
    const int32_t  negative_enable = -131071;     /* 0xFFFE0001 once unsigned: the low 16 bits are 1 */

    use_vw_bus(NULL, 0U);
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetTorqueEnableVerified(&len_servo, wide_enable));
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM,
                          STS_SetTorqueEnableVerified(&len_servo, (uint32_t)negative_enable));
    TEST_ASSERT_EQUAL_UINT32(0U, script.tx_count);
    TEST_ASSERT_EQUAL_UINT32(0U, script.rx_count);
}

void test_STS_SetOperatingModeVerified_Resends_Once(void) {
    const mock_step_t steps[] = { VW_CLOSED, VW_ACK, VW_RB8(0U, STS_MODE_POSITION),
                                  VW_CLOSED, VW_ACK, VW_RB8(1U, STS_MODE_SPEED) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetOperatingModeVerified(&len_servo, STS_MODE_SPEED));
    assert_vw_traffic("LWRLWR", vw_id10, STS_REG_OPERATION_MODE);
    TEST_ASSERT_EQUAL_HEX8(STS_MODE_SPEED, script.tx_log[4][VW_IDX_VALUE]);
}

void test_STS_SetOperatingModeVerified_Rejects_Invalid_Mode(void) {
    use_vw_bus(NULL, 0U);
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetOperatingModeVerified(&len_servo, (sts_operating_mode_t)VW_MODE_TOO_HIGH));
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, STS_SetOperatingModeVerified(NULL, STS_MODE_SPEED));
    TEST_ASSERT_EQUAL_UINT32(0U, script.tx_count);
}

void test_STS_SetTorqueLimitVerified_Resent_Once_After_Mismatch(void) {
    const mock_step_t steps[] = { VW_ACK, VW_RB16(0U, VW_LIMIT_OTHER), VW_ACK, VW_RB16(1U, VW_LIMIT) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTorqueLimitVerified(&len_servo, VW_LIMIT));
    assert_vw_traffic("WRWR", vw_id10, STS_REG_TORQUE_LIMIT);
}

void test_STS_SetTorqueLimitVerified_Rejects_Out_Of_Range(void) {
    use_vw_bus(NULL, 0U);
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetTorqueLimitVerified(&len_servo, VW_LIMIT_TOO_HIGH));
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, STS_SetTorqueLimitVerified(NULL, VW_LIMIT));
    TEST_ASSERT_EQUAL_UINT32(0U, script.tx_count);
}

void test_STS_SetTorqueLimitVerified_Rejects_Value_Wider_Than_16_Bits(void) {
    const uint32_t wide_limit     = 0x000101F4U; /* 66036: the low 16 bits are 500, a valid limit */
    const int32_t  negative_limit = -130572;     /* 0xFFFE01F4 once unsigned: the low 16 bits are 500 */

    use_vw_bus(NULL, 0U);
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetTorqueLimitVerified(&len_servo, wide_limit));
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM,
                          STS_SetTorqueLimitVerified(&len_servo, (uint32_t)negative_limit));
    TEST_ASSERT_EQUAL_UINT32(0U, script.tx_count);
    TEST_ASSERT_EQUAL_UINT32(0U, script.rx_count);
}

/* The maximum itself is a valid limit. */
void test_STS_SetTorqueLimitVerified_Accepts_Maximum(void) {
    const mock_step_t steps[] = { VW_ACK, VW_RB16(0U, STS_MAX_TORQUE) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTorqueLimitVerified(&len_servo, STS_MAX_TORQUE));
    assert_vw_traffic("WR", vw_id10, STS_REG_TORQUE_LIMIT);
}

void test_STS_SetTorqueEnableVerified_Rejects_Null(void) {
    use_vw_bus(NULL, 0U);
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, STS_SetTorqueEnableVerified(NULL, VW_TORQUE_ON));
    TEST_ASSERT_EQUAL_UINT32(0U, script.tx_count);
}

/* --- 16-bit fault paths --- */

void test_STS_Write16Verified_Lost_Ack_Confirmed_By_Read_Back(void) {
    const mock_step_t steps[] = { VW_LOST, VW_RB16(0U, VW_LIMIT) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_Write16Verified(&len_servo, STS_REG_TORQUE_LIMIT, VW_LIMIT));
    assert_vw_traffic("WR", vw_id10, STS_REG_TORQUE_LIMIT);
}

void test_STS_Write16Verified_Lost_Ack_Not_Applied(void) {
    const mock_step_t steps[] = { VW_LOST, VW_RB16(0U, VW_LIMIT_OTHER), VW_ACK, VW_RB16(1U, VW_LIMIT) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_ERR_VERIFY, STS_Write16Verified(&len_servo, STS_REG_TORQUE_LIMIT, VW_LIMIT));
    assert_vw_traffic("WR", vw_id10, STS_REG_TORQUE_LIMIT);
}

void test_STS_Write16Verified_Read_Back_Failure_Reported(void) {
    const mock_step_t steps[] = { VW_ACK, VW_LOST, VW_LOST, VW_LOST, VW_ACK, VW_RB16(0U, VW_LIMIT) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, STS_Write16Verified(&len_servo, STS_REG_TORQUE_LIMIT, VW_LIMIT));
    assert_vw_traffic("WRRR", vw_id10, STS_REG_TORQUE_LIMIT);
}

void test_STS_SetTorqueLimitVerified_Second_Mismatch_Final(void) {
    const mock_step_t steps[] = { VW_ACK, VW_RB16(0U, VW_LIMIT_OTHER), VW_ACK, VW_RB16(1U, VW_LIMIT_OTHER),
                                  VW_ACK, VW_RB16(2U, VW_LIMIT) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_ERR_VERIFY, STS_SetTorqueLimitVerified(&len_servo, VW_LIMIT));
    assert_vw_traffic("WRWR", vw_id10, STS_REG_TORQUE_LIMIT);
}

void test_STS_SetTorqueLimitVerified_Lost_Ack_Not_Resent_When_Applied(void) {
    const mock_step_t steps[] = { VW_LOST, VW_RB16(0U, VW_LIMIT) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTorqueLimitVerified(&len_servo, VW_LIMIT));
    assert_vw_traffic("WR", vw_id10, STS_REG_TORQUE_LIMIT);
}

void test_STS_SetTorqueLimitVerified_Resent_After_Failed_Read_Back(void) {
    const mock_step_t steps[] = { VW_ACK, VW_LOST, VW_LOST, VW_LOST, VW_ACK, VW_RB16(0U, VW_LIMIT) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTorqueLimitVerified(&len_servo, VW_LIMIT));
    assert_vw_traffic("WRRRWR", vw_id10, STS_REG_TORQUE_LIMIT);
}

void test_STS_SetTorqueLimitVerified_Second_Read_Back_Failure_Final(void) {
    const mock_step_t steps[] = { VW_ACK, VW_LOST, VW_LOST, VW_LOST, VW_ACK, VW_LOST, VW_LOST, VW_LOST,
                                  VW_ACK, VW_RB16(0U, VW_LIMIT) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, STS_SetTorqueLimitVerified(&len_servo, VW_LIMIT));
    assert_vw_traffic("WRRRWRRR", vw_id10, STS_REG_TORQUE_LIMIT);
}

/* --- Boundaries and handle checks --- */

#define VW_LAST_UNICAST_ID          253U
static const uint8_t vw_id253[] = {VW_LAST_UNICAST_ID, VW_LAST_UNICAST_ID};

static void vw_from_id(uint8_t id) {
    (void)STS_Servo_Init(&len_servo, &len_bus.bus, id);
}

void test_STS_SetOperatingModeVerified_Accepts_Step_Mode(void) {
    const mock_step_t steps[] = { VW_CLOSED, VW_ACK, VW_RB8(0U, STS_MODE_STEP) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetOperatingModeVerified(&len_servo, STS_MODE_STEP));
    assert_vw_traffic("LWR", vw_id10, STS_REG_OPERATION_MODE);
}

void test_STS_SetOperatingModeVerified_Rejects_First_Invalid_Mode(void) {
    use_vw_bus(NULL, 0U);
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetOperatingModeVerified(&len_servo, (sts_operating_mode_t)(STS_MODE_STEP + 1U)));
    TEST_ASSERT_EQUAL_UINT32(0U, script.tx_count);
}

/* --- Entering PWM mode: 0x2C is cleared first, or a value left there starts the motor at the next torque on --- */

#define VW_LEFT_OVER_PWM            300U

static uint8_t vw_ack_hw[EXPECTED_WRITE_ACK_LEN];

/* Packets sent to ID 10, in order: 'c' and 'm' write 0 to 0x2C and the PWM mode to 0x21; 'C' and 'M' read them, and 'L'
 * the lock. */
static void assert_pwm_entry(const char *packets) {
    uint32_t n = (uint32_t)strlen(packets);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(n, script.tx_count, "packet count");
    for (uint32_t i = 0U; i < n; i++) {
        const uint8_t *sent = script.tx_log[i];
        uint8_t is_clear = (packets[i] == 'c' || packets[i] == 'C') ? 1U : 0U;
        uint8_t is_write = (packets[i] == 'c' || packets[i] == 'm') ? 1U : 0U;
        uint8_t reg = (is_clear != 0U) ? EXPECTED_REG_GOAL_PWM : (packets[i] == 'L') ? EXPECTED_REG_LOCK : EXPECTED_REG_OPERATION_MODE;
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(TEST_VALID_ID, sent[STS_IDX_ID], "packet id");
        TEST_ASSERT_EQUAL_HEX8_MESSAGE((is_write != 0U) ? EXPECTED_INST_WRITE : VW_INST_READ, sent[STS_IDX_INSTRUCTION], "instruction");
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(reg, sent[VW_IDX_ADDRESS], "register");
        if (packets[i] == 'c') {
            TEST_ASSERT_EQUAL_UINT16_MESSAGE(EXPECTED_WRITE16_PACKET_LEN, script.tx_log_len[i], "clear length");
            TEST_ASSERT_EQUAL_HEX8_MESSAGE(0x00U, sent[VW_IDX_VALUE], "clear low byte");
            TEST_ASSERT_EQUAL_HEX8_MESSAGE(0x00U, sent[VW_IDX_VALUE + 1U], "clear high byte");
        } else if (packets[i] == 'm') {
            TEST_ASSERT_EQUAL_HEX8_MESSAGE(0x02U, sent[VW_IDX_VALUE], "mode value");
        }
    }
}

void test_STS_SetOperatingMode_PWM_Clears_Goal_PWM_First(void) {
    const mock_step_t steps[] = { VW_ACK, VW_CLOSED, VW_ACK };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetOperatingMode(&len_servo, STS_MODE_PWM));
    assert_pwm_entry("cLm");
}

void test_STS_SetOperatingMode_PWM_Not_Entered_When_Clear_Fails(void) {
    const mock_step_t lost[] = { VW_LOST, VW_ACK };
    use_vw_bus(lost, VW_COUNT(lost));
    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, STS_SetOperatingMode(&len_servo, STS_MODE_PWM));
    assert_pwm_entry("c");

    uint8_t corrupt[EXPECTED_WRITE_ACK_LEN];
    simulate_servo_response(TEST_VALID_ID, STS_STATUS_OK, NULL, PAYLOAD_LEN_NONE, corrupt);
    corrupt[EXPECTED_WRITE_ACK_LEN - 1U] ^= 0xFFU;
    const mock_step_t bad_checksum[] = { {corrupt, EXPECTED_WRITE_ACK_LEN, STS_OK}, VW_ACK };
    use_vw_bus(bad_checksum, VW_COUNT(bad_checksum));
    TEST_ASSERT_EQUAL_INT(STS_ERR_CHECKSUM, STS_SetOperatingMode(&len_servo, STS_MODE_PWM));
    assert_pwm_entry("c");
}

/* A fault flag on the clear is not a failure: the mode is written and the fault is reported. */
void test_STS_SetOperatingMode_PWM_Entered_When_Servo_Flags_Fault(void) {
    simulate_servo_response(TEST_VALID_ID, STS_BIT_ERR_OVERHEAT, NULL, PAYLOAD_LEN_NONE, vw_ack_hw);
    const mock_step_t steps[] = { {vw_ack_hw, EXPECTED_WRITE_ACK_LEN, STS_OK}, VW_CLOSED, {vw_ack_hw, EXPECTED_WRITE_ACK_LEN, STS_OK} };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_ERR_HARDWARE, STS_SetOperatingMode(&len_servo, STS_MODE_PWM));
    assert_pwm_entry("cLm");
}

/* The fault is on the clear only: the result is the mode write's own, clean or lost. */
void test_STS_SetOperatingMode_PWM_Returns_Mode_Result_After_Faulted_Clear(void) {
    simulate_servo_response(TEST_VALID_ID, STS_BIT_ERR_OVERHEAT, NULL, PAYLOAD_LEN_NONE, vw_ack_hw);
    const mock_step_t clean[] = { {vw_ack_hw, EXPECTED_WRITE_ACK_LEN, STS_OK}, VW_CLOSED, VW_ACK };
    use_vw_bus(clean, VW_COUNT(clean));
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetOperatingMode(&len_servo, STS_MODE_PWM));
    assert_pwm_entry("cLm");

    const mock_step_t lost[] = { {vw_ack_hw, EXPECTED_WRITE_ACK_LEN, STS_OK}, VW_CLOSED, VW_LOST };
    use_vw_bus(lost, VW_COUNT(lost));
    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, STS_SetOperatingMode(&len_servo, STS_MODE_PWM));
    assert_pwm_entry("cLm");
}

void test_STS_SetOperatingMode_PWM_Reports_Failed_Mode_Write(void) {
    const mock_step_t steps[] = { VW_ACK, VW_CLOSED, VW_LOST, VW_ACK };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, STS_SetOperatingMode(&len_servo, STS_MODE_PWM));
    assert_pwm_entry("cLm");
}

void test_STS_SetOperatingModeVerified_PWM_Confirms_Clear_Then_Mode(void) {
    const mock_step_t steps[] = { VW_ACK, VW_RB16(0U, 0U), VW_CLOSED, VW_ACK, VW_RB8(0U, STS_MODE_PWM) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetOperatingModeVerified(&len_servo, STS_MODE_PWM));
    assert_pwm_entry("cCLmM");
}

void test_STS_SetOperatingModeVerified_PWM_Clear_Resent_Once(void) {
    const mock_step_t steps[] = { VW_LOST, VW_RB16(0U, VW_LEFT_OVER_PWM), VW_ACK, VW_RB16(1U, 0U),
                                  VW_CLOSED, VW_ACK, VW_RB8(0U, STS_MODE_PWM) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetOperatingModeVerified(&len_servo, STS_MODE_PWM));
    assert_pwm_entry("cCcCLmM");
}

void test_STS_SetOperatingModeVerified_PWM_Not_Entered_When_Clear_Unconfirmed(void) {
    const mock_step_t steps[] = { VW_ACK, VW_RB16(0U, VW_LEFT_OVER_PWM), VW_ACK, VW_RB16(1U, VW_LEFT_OVER_PWM),
                                  VW_ACK, VW_RB8(0U, STS_MODE_PWM) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_ERR_VERIFY, STS_SetOperatingModeVerified(&len_servo, STS_MODE_PWM));
    assert_pwm_entry("cCcC");

    const mock_step_t no_read_back[] = { VW_ACK, VW_LOST, VW_LOST, VW_LOST, VW_ACK, VW_LOST, VW_LOST, VW_LOST,
                                         VW_ACK, VW_RB8(0U, STS_MODE_PWM) };
    use_vw_bus(no_read_back, VW_COUNT(no_read_back));
    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, STS_SetOperatingModeVerified(&len_servo, STS_MODE_PWM));
    assert_pwm_entry("cCCCcCCC");
}

/* STS_ERR_HARDWARE means the mode is confirmed, so a clear confirmed with a fault flag goes on to the mode. */
void test_STS_SetOperatingModeVerified_PWM_Fault_Flag_Still_Confirms_Mode(void) {
    const uint8_t zero[STS_DATA_LEN_16BIT] = {0U, 0U};
    const uint8_t mode = STS_MODE_PWM;
    simulate_servo_response(TEST_VALID_ID, STS_BIT_ERR_OVERHEAT, zero, STS_DATA_LEN_16BIT, vw_rb16[0]);
    simulate_servo_response(TEST_VALID_ID, STS_BIT_ERR_OVERHEAT, &mode, PAYLOAD_LEN_1_BYTE, vw_rb8[0]);
    const mock_step_t steps[] = { VW_ACK, {vw_rb16[0], EXPECTED_READ16_ACK_LEN, STS_OK},
                                  VW_CLOSED, VW_ACK, {vw_rb8[0], EXPECTED_READ8_ACK_LEN, STS_OK} };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_ERR_HARDWARE, STS_SetOperatingModeVerified(&len_servo, STS_MODE_PWM));
    assert_pwm_entry("cCLmM");
}

/* The fault is on the clear only: an unconfirmed mode must not be reported as confirmed with a fault. */
void test_STS_SetOperatingModeVerified_PWM_Returns_Mode_Result_After_Faulted_Clear(void) {
    const uint8_t zero[STS_DATA_LEN_16BIT] = {0U, 0U};
    simulate_servo_response(TEST_VALID_ID, STS_BIT_ERR_OVERHEAT, zero, STS_DATA_LEN_16BIT, vw_rb16[0]);
    const mock_step_t clean[] = { VW_ACK, {vw_rb16[0], EXPECTED_READ16_ACK_LEN, STS_OK},
                                  VW_CLOSED, VW_ACK, VW_RB8(0U, STS_MODE_PWM) };
    use_vw_bus(clean, VW_COUNT(clean));
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetOperatingModeVerified(&len_servo, STS_MODE_PWM));
    assert_pwm_entry("cCLmM");

    const mock_step_t not_applied[] = { VW_ACK, {vw_rb16[0], EXPECTED_READ16_ACK_LEN, STS_OK},
                                        VW_CLOSED, VW_ACK, VW_RB8(0U, STS_MODE_POSITION),
                                        VW_CLOSED, VW_ACK, VW_RB8(1U, STS_MODE_POSITION) };
    use_vw_bus(not_applied, VW_COUNT(not_applied));
    TEST_ASSERT_EQUAL_INT(STS_ERR_VERIFY, STS_SetOperatingModeVerified(&len_servo, STS_MODE_PWM));
    assert_pwm_entry("cCLmMLmM");
}

/* ID 253 is the last unicast ID: a valid handle and a valid target. */
void test_STS_Write8Verified_Works_From_Id_253(void) {
    uint8_t one = VW_TORQUE_ON;
    uint8_t rb[EXPECTED_READ8_ACK_LEN];
    uint8_t ack[EXPECTED_WRITE_ACK_LEN];
    simulate_servo_response(VW_LAST_UNICAST_ID, STS_STATUS_OK, NULL, PAYLOAD_LEN_NONE, ack);
    simulate_servo_response(VW_LAST_UNICAST_ID, STS_STATUS_OK, &one, PAYLOAD_LEN_1_BYTE, rb);
    const mock_step_t steps[] = { {ack, EXPECTED_WRITE_ACK_LEN, STS_OK}, {rb, EXPECTED_READ8_ACK_LEN, STS_OK} };
    use_vw_bus(steps, VW_COUNT(steps));
    vw_from_id(VW_LAST_UNICAST_ID);

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_Write8Verified(&len_servo, STS_REG_TORQUE_ENABLE, VW_TORQUE_ON));
    assert_vw_traffic("WR", vw_id253, STS_REG_TORQUE_ENABLE);
}

void test_STS_Write16Verified_Works_From_Id_253(void) {
    const uint8_t p[STS_DATA_LEN_16BIT] = { (uint8_t)(VW_LIMIT & 0xFFU), (uint8_t)(VW_LIMIT >> 8U) };
    uint8_t rb[EXPECTED_READ16_ACK_LEN];
    uint8_t ack[EXPECTED_WRITE_ACK_LEN];
    simulate_servo_response(VW_LAST_UNICAST_ID, STS_STATUS_OK, NULL, PAYLOAD_LEN_NONE, ack);
    simulate_servo_response(VW_LAST_UNICAST_ID, STS_STATUS_OK, p, STS_DATA_LEN_16BIT, rb);
    const mock_step_t steps[] = { {ack, EXPECTED_WRITE_ACK_LEN, STS_OK}, {rb, EXPECTED_READ16_ACK_LEN, STS_OK} };
    use_vw_bus(steps, VW_COUNT(steps));
    vw_from_id(VW_LAST_UNICAST_ID);

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_Write16Verified(&len_servo, STS_REG_TORQUE_LIMIT, VW_LIMIT));
    assert_vw_traffic("WR", vw_id253, STS_REG_TORQUE_LIMIT);
}

/* --- A servo flagging a fault still answers: a matching read-back is confirmed --- */

static uint8_t vw_rb8_hw[VW_REPLY_SLOTS][EXPECTED_READ8_ACK_LEN];
static uint8_t vw_rb16_hw[VW_REPLY_SLOTS][EXPECTED_READ16_ACK_LEN];

static const uint8_t *vw_read8_hw(uint8_t slot, uint8_t v) {
    simulate_servo_response(TEST_VALID_ID, STS_BIT_ERR_OVERHEAT, &v, PAYLOAD_LEN_1_BYTE, vw_rb8_hw[slot]);
    return vw_rb8_hw[slot];
}

static const uint8_t *vw_read16_hw(uint8_t slot, uint16_t v) {
    const uint8_t p[STS_DATA_LEN_16BIT] = { (uint8_t)(v & 0xFFU), (uint8_t)(v >> 8U) };
    simulate_servo_response(TEST_VALID_ID, STS_BIT_ERR_OVERHEAT, p, STS_DATA_LEN_16BIT, vw_rb16_hw[slot]);
    return vw_rb16_hw[slot];
}

#define VW_RB8_HW(slot, v)          {vw_read8_hw((slot), (v)), EXPECTED_READ8_ACK_LEN, STS_OK}
#define VW_RB16_HW(slot, v)         {vw_read16_hw((slot), (v)), EXPECTED_READ16_ACK_LEN, STS_OK}

void test_STS_Write8Verified_Faulted_Servo_Match_Reports_Hardware(void) {
    const mock_step_t steps[] = { VW_ACK, VW_RB8_HW(0U, VW_TORQUE_ON) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_ERR_HARDWARE, STS_Write8Verified(&len_servo, STS_REG_TORQUE_ENABLE, VW_TORQUE_ON));
    assert_vw_traffic("WR", vw_id10, STS_REG_TORQUE_ENABLE);
}

void test_STS_Write8Verified_Faulted_Servo_Mismatch_Is_Verify(void) {
    const mock_step_t steps[] = { VW_ACK, VW_RB8_HW(0U, VW_TORQUE_OFF) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_ERR_VERIFY, STS_Write8Verified(&len_servo, STS_REG_TORQUE_ENABLE, VW_TORQUE_ON));
    assert_vw_traffic("WR", vw_id10, STS_REG_TORQUE_ENABLE);
}

void test_STS_Write16Verified_Faulted_Servo_Match_Reports_Hardware(void) {
    const mock_step_t steps[] = { VW_ACK, VW_RB16_HW(0U, VW_LIMIT) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_ERR_HARDWARE, STS_Write16Verified(&len_servo, STS_REG_TORQUE_LIMIT, VW_LIMIT));
    assert_vw_traffic("WR", vw_id10, STS_REG_TORQUE_LIMIT);
}

void test_STS_Write16Verified_Faulted_Servo_Mismatch_Is_Verify(void) {
    const mock_step_t steps[] = { VW_ACK, VW_RB16_HW(0U, VW_LIMIT_OTHER) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_ERR_VERIFY, STS_Write16Verified(&len_servo, STS_REG_TORQUE_LIMIT, VW_LIMIT));
    assert_vw_traffic("WR", vw_id10, STS_REG_TORQUE_LIMIT);
}

/* Torque off on an overheated servo: confirmed and not re-sent, with the fault still reported. */
void test_STS_SetTorqueEnableVerified_Off_On_Faulted_Servo_Not_Resent(void) {
    const mock_step_t steps[] = { {rt_ack_hw, EXPECTED_WRITE_ACK_LEN, STS_OK}, VW_RB8_HW(0U, VW_TORQUE_OFF),
                                  VW_ACK, VW_RB8(1U, VW_TORQUE_OFF) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_ERR_HARDWARE, STS_SetTorqueEnableVerified(&len_servo, VW_TORQUE_OFF));
    assert_vw_traffic("WR", vw_id10, STS_REG_TORQUE_ENABLE);
}

void test_STS_SetTorqueEnableVerified_Faulted_Servo_Mismatch_Resent(void) {
    const mock_step_t steps[] = { VW_ACK, VW_RB8_HW(0U, VW_TORQUE_ON), VW_ACK, VW_RB8_HW(1U, VW_TORQUE_OFF) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_ERR_HARDWARE, STS_SetTorqueEnableVerified(&len_servo, VW_TORQUE_OFF));
    assert_vw_traffic("WRWR", vw_id10, STS_REG_TORQUE_ENABLE);
}

void test_STS_SetTorqueLimitVerified_Faulted_Servo_Match_Not_Resent(void) {
    const mock_step_t steps[] = { VW_ACK, VW_RB16_HW(0U, VW_LIMIT), VW_ACK, VW_RB16(1U, VW_LIMIT) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_ERR_HARDWARE, STS_SetTorqueLimitVerified(&len_servo, VW_LIMIT));
    assert_vw_traffic("WR", vw_id10, STS_REG_TORQUE_LIMIT);
}

/* A noise byte ahead of a status packet without data. The packet's ID (3) then stands where the length byte is
 * expected and passes for the length of an 8-bit read. The length check lets the reply through, but it holds no
 * value. */
#define VW_NOISE_ID                 3U
static uint8_t vw_no_data[EXPECTED_READ8_ACK_LEN];

static mock_step_t vw_no_data_reply(uint8_t status) {
    vw_no_data[0] = 0x00U;                              /* noise byte */
    simulate_servo_response(VW_NOISE_ID, status, NULL, PAYLOAD_LEN_NONE, &vw_no_data[1]);
    return (mock_step_t){vw_no_data, EXPECTED_READ8_ACK_LEN, STS_OK};
}

/* Torque off must not count as confirmed by a reply that does not tell. */
void test_STS_Write8Verified_Reply_Without_Value_Is_Not_Confirmed(void) {
    uint8_t ack[EXPECTED_WRITE_ACK_LEN];
    simulate_servo_response(VW_NOISE_ID, STS_STATUS_OK, NULL, PAYLOAD_LEN_NONE, ack);
    const uint8_t statuses[] = {STS_STATUS_OK, STS_BIT_ERR_OVERHEAT};
    const uint8_t ids[] = {VW_NOISE_ID, VW_NOISE_ID, VW_NOISE_ID, VW_NOISE_ID};
    for (uint32_t i = 0U; i < VW_COUNT(statuses); i++) {
        const mock_step_t no_data = vw_no_data_reply(statuses[i]);
        const mock_step_t steps[] = { {ack, EXPECTED_WRITE_ACK_LEN, STS_OK}, no_data, no_data, no_data };
        use_vw_bus(steps, VW_COUNT(steps));
        vw_from_id(VW_NOISE_ID);

        TEST_ASSERT_EQUAL_INT(STS_ERR_MALFORMED, STS_Write8Verified(&len_servo, STS_REG_TORQUE_ENABLE, VW_TORQUE_OFF));
        assert_vw_traffic("WRRR", ids, STS_REG_TORQUE_ENABLE);
    }
}

/* Such a reply is no answer, so the read is repeated, and without a better one it writes nothing. */
void test_STS_Read_Reply_Without_Value_Is_Retried(void) {
    const uint8_t data[STS_DATA_LEN_16BIT] = {0x34U, 0x12U};
    const uint8_t statuses[] = {STS_STATUS_OK, STS_BIT_ERR_OVERHEAT};
    for (uint32_t i = 0U; i < VW_COUNT(statuses); i++) {
        uint8_t good8[EXPECTED_READ8_ACK_LEN];
        uint8_t value8 = TEST_SENTINEL_GARBAGE_U8;
        simulate_servo_response(VW_NOISE_ID, STS_STATUS_OK, data, STS_DATA_LEN_8BIT, good8);
        const mock_step_t no_data = vw_no_data_reply(statuses[i]);
        const mock_step_t steps8[] = { no_data, no_data, no_data, no_data, {good8, EXPECTED_READ8_ACK_LEN, STS_OK} };
        use_vw_bus(steps8, VW_COUNT(steps8));
        vw_from_id(VW_NOISE_ID);

        TEST_ASSERT_EQUAL_INT(STS_ERR_MALFORMED, STS_Read8(&len_servo, STS_REG_PRESENT_TEMP, &value8));
        TEST_ASSERT_EQUAL_UINT8(TEST_SENTINEL_GARBAGE_U8, value8);
        TEST_ASSERT_EQUAL_INT(STS_OK, STS_Read8(&len_servo, STS_REG_PRESENT_TEMP, &value8));
        TEST_ASSERT_EQUAL_HEX8(0x34U, value8);
        assert_len_outcome(NULL, 0U, 5U, 3U, (len_counters_t){2U, 3U, 1U, 1U}, "8 bits");

        /* The same for 16 bits, with half the value: here the ID is 4. */
        const uint8_t id16 = VW_NOISE_ID + 1U;
        uint8_t  half[EXPECTED_READ16_ACK_LEN] = {0};
        uint8_t  good16[EXPECTED_READ16_ACK_LEN];
        uint16_t value16 = LEN_POSITION_SENTINEL;
        simulate_servo_response(id16, statuses[i], data, STS_DATA_LEN_8BIT, &half[1]);
        simulate_servo_response(id16, STS_STATUS_OK, data, STS_DATA_LEN_16BIT, good16);
        const mock_step_t cut = {half, EXPECTED_READ16_ACK_LEN, STS_OK};
        const mock_step_t steps16[] = { cut, cut, cut, cut, {good16, EXPECTED_READ16_ACK_LEN, STS_OK} };
        use_vw_bus(steps16, VW_COUNT(steps16));
        vw_from_id(id16);

        TEST_ASSERT_EQUAL_INT(STS_ERR_MALFORMED, STS_Read16(&len_servo, STS_REG_PRESENT_POSITION, &value16));
        TEST_ASSERT_EQUAL_HEX16(LEN_POSITION_SENTINEL, value16);
        TEST_ASSERT_EQUAL_INT(STS_OK, STS_Read16(&len_servo, STS_REG_PRESENT_POSITION, &value16));
        TEST_ASSERT_EQUAL_HEX16(0x1234U, value16);
        assert_len_outcome(NULL, 0U, 5U, 3U, (len_counters_t){2U, 3U, 1U, 1U}, "16 bits");
    }
}

/* A transport caller error fails the same way again: reported, with no re-send. */
void test_STS_SetTorqueEnableVerified_Caller_Error_Not_Resent(void) {
    const mock_step_t steps[] = { {NULL, 0U, STS_ERR_NULL_PTR}, {NULL, 0U, STS_ERR_NULL_PTR},
                                  VW_ACK, VW_RB8(0U, VW_TORQUE_OFF) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, STS_SetTorqueEnableVerified(&len_servo, VW_TORQUE_OFF));
    assert_vw_traffic("WR", vw_id10, STS_REG_TORQUE_ENABLE);
}

void test_STS_SetTorqueLimitVerified_Caller_Error_Not_Resent(void) {
    const mock_step_t steps[] = { {NULL, 0U, STS_ERR_INVALID_PARAM}, {NULL, 0U, STS_ERR_INVALID_PARAM},
                                  VW_ACK, VW_RB16(0U, VW_LIMIT) };
    use_vw_bus(steps, VW_COUNT(steps));

    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetTorqueLimitVerified(&len_servo, VW_LIMIT));
    assert_vw_traffic("WR", vw_id10, STS_REG_TORQUE_LIMIT);
}

/* ==========================================================================
 * GAP AFTER A MOTION WRITE
 * The servo can drop a goal, speed or acceleration write that another write follows at once, although it
 * acknowledges it. The driver keeps a gap after every write to 0x29-0x2F.
 * ========================================================================== */

#define GAP_TICKS                   2U   /* Required: 1 to 2 ms, above the 0.67 ms at which writes were still lost */
#define GAP_MAX_TX                  48U
#define GAP_SLOW_RX_MS              5U
#define GAP_READS_PER_TICK          40000U    /* One read every 25 ns */
#define GAP_POSITION                2048U
#define GAP_SPEED                   1000U
#define GAP_ID_A                    1U
#define GAP_ID_B                    2U     /* Shares a byte of the ID maps with ID 1 */
#define GAP_ID_C                    129U   /* Same low seven bits as ID 1 */

/* A goal written alone: one packet. */
static sts_result_t write_goal(sts_servo_t *servo, uint16_t position) {
    return STS_Write16(servo, STS_REG_GOAL_POSITION, position);
}

static uint32_t gap_tx_tick[GAP_MAX_TX];    /* Last clock value the driver had read when it transmitted */
static uint32_t gap_end_tick[GAP_MAX_TX];   /* Clock when that transaction was over */
static uint32_t gap_rx_ms;                  /* Clock time each receive takes */

/* Notes when the next packet goes out. */
static void gap_log_tx(void) {
    uint32_t i = script.tx_count;
    TEST_ASSERT_LESS_THAN_UINT32(GAP_MAX_TX, i);
    gap_tx_tick[i]  = mock_clock.last;
    gap_end_tick[i] = mock_clock.now;
}

/* Logs the packet. Past the scripted steps, the addressed servo sends a valid reply: its lock is closed, all else is 0. */
static sts_result_t gap_tx(sts_bus_t *bus, const uint8_t *data, uint16_t len) {
    const uint8_t values[STS_DATA_LEN_16BIT] = {(data[VW_IDX_ADDRESS] == EXPECTED_REG_LOCK) ? EXPECTED_LOCK_CLOSED : 0U, 0U};
    uint32_t i = script.tx_count;
    gap_log_tx();

    sts_result_t res = mock_script_tx(bus, data, len);
    if (i >= script.step_count && data[STS_IDX_ID] < STS_ID_BROADCAST_SYNC) {
        uint16_t n = (data[STS_IDX_INSTRUCTION] == VW_INST_READ) ? data[VW_IDX_VALUE] : 0U;
        simulate_servo_response(data[STS_IDX_ID], STS_STATUS_OK, values, n, script.queue);
        script.queue_len = (uint16_t)(EXPECTED_WRITE_ACK_LEN + n);
    }
    return res;
}

/* The reply takes time after the packet is out, and the write returns only then. */
static sts_result_t gap_rx(sts_bus_t *bus, uint8_t *data, uint16_t len, uint32_t timeout_ms) {
    mock_clock.now += gap_rx_ms;
    gap_end_tick[script.tx_count - 1U] = mock_clock.now;
    return mock_script_rx(bus, data, len, timeout_ms);
}

/* Fresh bus with a running clock and no gap due; len_servo is ID 10, no read retries. */
static void use_gap_bus(void) {
    use_rt_bus(NULL, 0U, 0U);
    len_bus.bus.transmit = gap_tx;
    len_bus.bus.receive  = gap_rx;
    memset(gap_tx_tick, 0, sizeof(gap_tx_tick));
    memset(gap_end_tick, 0, sizeof(gap_end_tick));
    gap_rx_ms  = 0U;
    mock_clock = (mock_clock_t){ .now = 100U, .step = 1U };
}

static void stop_clock(void) {
    mock_clock.step = 0U;
}

static sts_servo_t gap_servo(uint8_t id) {
    sts_servo_t servo = { .bus = &len_bus.bus, .id = id, .is_online = STS_OFFLINE };
    return servo;
}

static void assert_gap_sent(uint32_t count, const char *msg) {
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(count, script.tx_count, msg);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(TEST_SEED_TRANSACTIONS + count, len_bus.bus.total_transactions, msg);
}

/* The write that follows: torque on as a plain register write, one packet that starts no gap itself. */
static sts_result_t next_write(sts_servo_t *servo) {
    return STS_Write8(servo, STS_REG_TORQUE_ENABLE, VW_TORQUE_ON);
}

void test_STS_Bus_Init_Null_Clock(void) {
    sts_bus_t bus = {0};
    bus.port_handle = MOCK_GARBAGE_PTR_A;
    sts_bus_t snapshot;
    memcpy(&snapshot, &bus, sizeof(sts_bus_t));

    TEST_ASSERT_EQUAL(STS_ERR_NULL_PTR, STS_Bus_Init(&bus, &dummy_uart_port, mock_tx, mock_rx, NULL));
    TEST_ASSERT_STRUCT_UNCHANGED(&snapshot, &bus, sts_bus_t);
}

/* A bus filled in by hand, without its clock, is refused like one without its transmit function. */
void test_STS_Bus_Without_Clock_Is_Rejected(void) {
    use_gap_bus();
    len_bus.bus.get_tick_ms = NULL;
    sts_servo_t servo = {0};
    uint8_t found = TEST_SENTINEL_GARBAGE_U8;

    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_Servo_Init(&servo, &len_bus.bus, TEST_VALID_ID));
    TEST_ASSERT_NULL(servo.bus);
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_Bus_Scan(&len_bus.bus, 1U, 2U, NULL, NULL, &found));
    TEST_ASSERT_EQUAL_UINT8(TEST_SENTINEL_GARBAGE_U8, found);
    assert_gap_sent(0U, "nothing sent");
}

/* Acceleration, a goal, a newer goal and torque on, called with nothing between them. */
void test_STS_Gap_Back_To_Back_Writes_Are_Spaced(void) {
    use_gap_bus();
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTargetAcceleration(&len_servo, 50U));
    TEST_ASSERT_EQUAL_INT(STS_OK, write_goal(&len_servo, GAP_POSITION));
    TEST_ASSERT_EQUAL_INT(STS_OK, write_goal(&len_servo, GAP_POSITION + 1U));
    TEST_ASSERT_EQUAL_INT(STS_OK, next_write(&len_servo));

    assert_gap_sent(4U, "each write goes out once");
    TEST_ASSERT_EQUAL_UINT32(gap_end_tick[0] + GAP_TICKS, gap_tx_tick[1]);
    TEST_ASSERT_EQUAL_UINT32(gap_end_tick[1] + GAP_TICKS, gap_tx_tick[2]);
    TEST_ASSERT_EQUAL_UINT32(gap_end_tick[2] + GAP_TICKS, gap_tx_tick[3]);
}

/* A millisecond clock can tick right after the write: one tick may be no time at all, two are at least 1 ms. */
void test_STS_Gap_One_Tick_Is_Not_Enough(void) {
    use_gap_bus();
    stop_clock();
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTargetSpeed(&len_servo, GAP_SPEED, STS_DIR_CCW));
    mock_clock.now += GAP_TICKS - 1U;
    TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, write_goal(&len_servo, GAP_POSITION));
    mock_clock.now += 1U;
    TEST_ASSERT_EQUAL_INT(STS_OK, write_goal(&len_servo, GAP_POSITION));
    assert_gap_sent(2U, "sent once the gap is over");
}

/* The clock can tick while the driver stores the time of the write: that must not shorten the gap of the servo just
 * written, nor that of one that moved earlier in the same tick. */
void test_STS_Gap_Not_Shortened_By_A_Tick_While_It_Starts(void) {
    sts_servo_t all = gap_servo(STS_ID_BROADCAST_SYNC);
    sts_servo_t *const moved[] = {&len_servo, &all};
    sts_servo_t earlier = gap_servo(GAP_ID_A);
    for (size_t i = 0U; i < 2U; i++) {
        use_gap_bus();
        TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTargetSpeed(&earlier, GAP_SPEED, STS_DIR_CCW));
        mock_clock.now = gap_end_tick[0];
        TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTargetSpeed(moved[i], GAP_SPEED, STS_DIR_CCW));
        stop_clock();
        mock_clock.now = gap_end_tick[1] + GAP_TICKS - 1U;
        TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, next_write(&len_servo));
        TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, next_write(&earlier));
    }
}

/* Shows each value for GAP_READS_PER_TICK reads; use with the mock clock stopped. */
static uint32_t gap_fast_processor_clock(void) {
    uint32_t now = mock_get_tick();
    if (mock_clock.reads % GAP_READS_PER_TICK == 0U) {
        mock_clock.now++;
    }
    return now;
}

/* A fast processor reads the clock many times per tick: the wait must not give up on it, for torque off either. */
void test_STS_Gap_Kept_On_A_Fast_Processor(void) {
    const uint8_t torque[] = {VW_TORQUE_ON, VW_TORQUE_OFF};
    for (size_t i = 0U; i < sizeof(torque); i++) {
        use_gap_bus();
        stop_clock();
        len_bus.bus.get_tick_ms = gap_fast_processor_clock;
        TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTargetSpeed(&len_servo, GAP_SPEED, STS_DIR_CCW));
        TEST_ASSERT_EQUAL_INT(STS_OK, STS_Write8(&len_servo, STS_REG_TORQUE_ENABLE, torque[i]));
        TEST_ASSERT_EQUAL_UINT32(gap_end_tick[0] + GAP_TICKS, gap_tx_tick[1]);
    }
}

/* The gap runs from when the earlier write returned, so a slow reply does not use it up. */
void test_STS_Gap_Counts_From_The_End_Of_The_Earlier_Write(void) {
    use_gap_bus();
    gap_rx_ms = GAP_SLOW_RX_MS;
    TEST_ASSERT_EQUAL_INT(STS_OK, write_goal(&len_servo, GAP_POSITION));
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTargetSpeed(&len_servo, GAP_SPEED, STS_DIR_CCW));
    TEST_ASSERT_EQUAL_UINT32(gap_end_tick[0] + GAP_TICKS, gap_tx_tick[1]);
}

/* With the clock stopped, a write inside a gap is refused and any other goes out: shows which writes start a gap.
 * The data is all ones: in a signed byte that is -1, the driver's mark for "not written". */
void test_STS_Gap_Starts_Only_After_A_Motion_Register(void) {
    const struct { uint8_t reg; uint8_t bytes; sts_result_t next; const char *msg; } cases[] = {
        { STS_REG_ACCELERATION,  1U, STS_ERR_CLOCK, "acceleration" },
        { STS_REG_GOAL_POSITION, 2U, STS_ERR_CLOCK, "goal position" },
        { STS_REG_GOAL_PWM,      2U, STS_ERR_CLOCK, "goal PWM" },
        { STS_REG_GOAL_SPEED,    2U, STS_ERR_CLOCK, "goal speed" },
        { 0x2FU,                 1U, STS_ERR_CLOCK, "last motion byte" },
        { STS_REG_TORQUE_ENABLE, 2U, STS_ERR_CLOCK, "16-bit write reaching acceleration" },
        { STS_REG_TORQUE_ENABLE, 1U, STS_OK,        "torque enable" },
        { STS_REG_TORQUE_LIMIT,  2U, STS_OK,        "torque limit" },
        { STS_REG_OPERATION_MODE, 1U, STS_OK,       "mode" },
    };
    for (size_t i = 0U; i < sizeof(cases) / sizeof(cases[0]); i++) {
        use_gap_bus();
        stop_clock();
        sts_result_t first = (cases[i].bytes == 1U) ? STS_Write8(&len_servo, cases[i].reg, 0xFFU)
                                                    : STS_Write16(&len_servo, cases[i].reg, 0xFFFFU);
        TEST_ASSERT_EQUAL_INT_MESSAGE(STS_OK, first, cases[i].msg);
        TEST_ASSERT_EQUAL_INT_MESSAGE(cases[i].next, next_write(&len_servo), cases[i].msg);
    }
}

/* A goal whose transaction goes as the step says, then a speed at once. */
static void check_gap_after(mock_step_t step, sts_result_t result, const char *msg) {
    script.steps      = &step;
    script.step_count = 1U;
    TEST_ASSERT_EQUAL_INT_MESSAGE(result, write_goal(&len_servo, GAP_POSITION), msg);
    TEST_ASSERT_EQUAL_INT_MESSAGE(STS_OK, STS_SetTargetSpeed(&len_servo, GAP_SPEED, STS_DIR_CCW), msg);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(gap_end_tick[0] + GAP_TICKS, gap_tx_tick[1], msg);
}

/* The servo may have got the write whatever the result, so every failure and a fault flag start the gap too. */
void test_STS_Gap_Starts_Whatever_The_Write_Returned(void) {
    for (uint32_t c = 0U; c < RT_CLASS_COUNT; c++) {
        use_gap_bus();
        check_gap_after(rt_failing_step((rt_class_t)c, rt_ack, EXPECTED_WRITE_ACK_LEN), rt_classes[c].code, rt_classes[c].name);
    }
    use_gap_bus();
    check_gap_after((mock_step_t){rt_ack_hw, EXPECTED_WRITE_ACK_LEN, STS_OK}, STS_ERR_HARDWARE, "fault flag");
}

/* Only the servo that got the motion write is held back, for IDs across the whole range. */
void test_STS_Gap_Holds_Back_Only_The_Same_Servo(void) {
    const uint8_t ids[] = {0U, GAP_ID_A, GAP_ID_B, 7U, 8U, GAP_ID_C, TEST_MAX_ID};
    for (size_t m = 0U; m < sizeof(ids); m++) {
        use_gap_bus();
        stop_clock();
        sts_servo_t moved = gap_servo(ids[m]);
        TEST_ASSERT_EQUAL_INT(STS_OK, write_goal(&moved, GAP_POSITION));
        for (size_t o = 0U; o < sizeof(ids); o++) {
            sts_servo_t other = gap_servo(ids[o]);
            TEST_ASSERT_EQUAL_INT((o == m) ? STS_ERR_CLOCK : STS_OK, next_write(&other));
        }
    }
}

/* Two servos moved one tick apart, then the first again: each waits for its own last write, also at the clock wrap. */
void test_STS_Gap_Runs_From_The_Servos_Own_Write(void) {
    const uint32_t starts[] = {100U, UINT32_MAX - 1U, UINT32_MAX};
    sts_servo_t a = gap_servo(GAP_ID_A);
    sts_servo_t b = gap_servo(GAP_ID_B);
    for (size_t i = 0U; i < sizeof(starts) / sizeof(starts[0]); i++) {
        use_gap_bus();
        stop_clock();
        mock_clock.now = starts[i];
        TEST_ASSERT_EQUAL_INT(STS_OK, write_goal(&a, GAP_POSITION));
        mock_clock.now += GAP_TICKS - 1U;
        TEST_ASSERT_EQUAL_INT(STS_OK, write_goal(&b, GAP_POSITION));
        TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, next_write(&a));
        mock_clock.now += 1U;
        TEST_ASSERT_EQUAL_INT(STS_OK, next_write(&a));
        TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, next_write(&b));
        TEST_ASSERT_EQUAL_INT(STS_OK, write_goal(&a, GAP_POSITION));
        TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, next_write(&a));
    }
}

/* Three servos moved 0 to 3 ticks apart, in every combination: each is held back for 2 ticks from its own write, and a
 * broadcast for 2 ticks from the last one. */
void test_STS_Gap_Three_Servos_Any_Ticks_Apart(void) {
    const uint8_t ids[3] = {TEST_MAX_ID, TEST_MIN_ID, GAP_ID_C};
    for (uint32_t pattern = 0U; pattern < 64U; pattern++) {
        const uint32_t pause[3] = {pattern % 4U, (pattern / 4U) % 4U, pattern / 16U};
        uint32_t moved_at[3];
        use_gap_bus();
        stop_clock();
        for (size_t i = 0U; i < 3U; i++) {
            sts_servo_t servo = gap_servo(ids[i]);
            TEST_ASSERT_EQUAL_INT(STS_OK, write_goal(&servo, GAP_POSITION));
            moved_at[i] = mock_clock.now;
            mock_clock.now += pause[i];
        }
        for (size_t i = 0U; i < 3U; i++) {
            sts_servo_t servo = gap_servo(ids[i]);
            sts_result_t expected = (mock_clock.now - moved_at[i] < GAP_TICKS) ? STS_ERR_CLOCK : STS_OK;
            TEST_ASSERT_EQUAL_INT(expected, next_write(&servo));
        }
        sts_servo_t all = gap_servo(STS_ID_BROADCAST_SYNC);
        TEST_ASSERT_EQUAL_INT((pause[2] < GAP_TICKS) ? STS_ERR_CLOCK : STS_OK, next_write(&all));
    }
}

/* Two servos that moved one tick apart, then a pause: neither is held back because a third one just moved. */
void test_STS_Gap_Ignores_An_Old_Motion_Write(void) {
    const uint32_t idle_ms[] = {GAP_TICKS, 256U, 257U, 65536U};
    sts_servo_t a = gap_servo(TEST_MAX_ID);
    sts_servo_t b = gap_servo(TEST_MIN_ID);
    sts_servo_t c = gap_servo(GAP_ID_C);
    for (size_t i = 0U; i < sizeof(idle_ms) / sizeof(idle_ms[0]); i++) {
        use_gap_bus();
        stop_clock();
        TEST_ASSERT_EQUAL_INT(STS_OK, write_goal(&a, GAP_POSITION));
        mock_clock.now += 1U;
        TEST_ASSERT_EQUAL_INT(STS_OK, write_goal(&b, GAP_POSITION));
        mock_clock.now += idle_ms[i];
        TEST_ASSERT_EQUAL_INT(STS_OK, write_goal(&c, GAP_POSITION));
        TEST_ASSERT_EQUAL_INT(STS_OK, next_write(&a));
        TEST_ASSERT_EQUAL_INT(STS_OK, next_write(&b));
        TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, next_write(&c));
    }
}

/* The gap belongs to the servo, so a handle made after the write does not start without it. */
void test_STS_Gap_Shared_By_Handles_With_One_Id(void) {
    use_gap_bus();
    stop_clock();
    TEST_ASSERT_EQUAL_INT(STS_OK, write_goal(&len_servo, GAP_POSITION));
    sts_servo_t second = {0};
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_Servo_Init(&second, &len_bus.bus, TEST_VALID_ID));
    TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, next_write(&second));
}

/* A broadcast reaches every servo, so it starts every servo's gap and waits for any of them. From clock 0, which an
 * RTOS tick shows before the scheduler starts and which a fresh bus holds as well. */
void test_STS_Gap_Broadcast_Counts_For_Every_Servo(void) {
    use_gap_bus();
    stop_clock();
    mock_clock.now = 0U;
    sts_servo_t all   = gap_servo(STS_ID_BROADCAST_SYNC);
    sts_servo_t first = gap_servo(TEST_MIN_ID);
    sts_servo_t last  = gap_servo(TEST_MAX_ID);
    TEST_ASSERT_EQUAL_INT(STS_OK, next_write(&all));
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTargetSpeed(&all, GAP_SPEED, STS_DIR_CCW));
    TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, write_goal(&all, GAP_POSITION));
    TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, next_write(&first));
    TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, next_write(&last));
    mock_clock.now += GAP_TICKS;
    TEST_ASSERT_EQUAL_INT(STS_OK, next_write(&first));
    TEST_ASSERT_EQUAL_INT(STS_OK, next_write(&last));

    sts_servo_t *const moved[] = {&first, &last};
    for (size_t i = 0U; i < 2U; i++) {
        use_gap_bus();
        stop_clock();
        mock_clock.now = 0U;
        TEST_ASSERT_EQUAL_INT(STS_OK, write_goal(moved[i], GAP_POSITION));
        mock_clock.now += GAP_TICKS - 1U;
        TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, next_write(&all));
        mock_clock.now += 1U;
        TEST_ASSERT_EQUAL_INT(STS_OK, next_write(&all));
    }
}

void test_STS_Gap_Broadcast_Holds_Back_Every_Id(void) {
    sts_servo_t all = gap_servo(STS_ID_BROADCAST_SYNC);
    for (uint32_t id = TEST_MIN_ID; id <= TEST_MAX_ID; id++) {
        sts_servo_t one = gap_servo((uint8_t)id);
        use_gap_bus();
        TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTargetSpeed(&all, GAP_SPEED, STS_DIR_CCW));
        TEST_ASSERT_EQUAL_INT(STS_OK, next_write(&one));
        TEST_ASSERT_EQUAL_UINT32(gap_end_tick[0] + GAP_TICKS, gap_tx_tick[1]);
    }
}

/* After two servos moved one tick apart, a broadcast waits for the later one, also where the clock wraps between. */
void test_STS_Gap_Broadcast_Waits_For_The_Last_Motion_Write(void) {
    const uint32_t starts[] = {100U, UINT32_MAX};
    sts_servo_t all = gap_servo(STS_ID_BROADCAST_SYNC);
    sts_servo_t a   = gap_servo(GAP_ID_A);
    sts_servo_t b   = gap_servo(GAP_ID_B);
    for (size_t i = 0U; i < sizeof(starts) / sizeof(starts[0]); i++) {
        use_gap_bus();
        stop_clock();
        mock_clock.now = starts[i];
        TEST_ASSERT_EQUAL_INT(STS_OK, write_goal(&a, GAP_POSITION));
        mock_clock.now += GAP_TICKS - 1U;
        TEST_ASSERT_EQUAL_INT(STS_OK, write_goal(&b, GAP_POSITION));
        mock_clock.now += GAP_TICKS - 1U;
        TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, next_write(&all));
        mock_clock.now += 1U;
        TEST_ASSERT_EQUAL_INT(STS_OK, next_write(&all));
    }
}

/* Reads were never seen to lose a write: they go out at once, and they neither start nor end a gap. */
void test_STS_Gap_Does_Not_Apply_To_Reads(void) {
    use_gap_bus();
    stop_clock();
    uint16_t position = 0U;
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_GetPresentPosition(&len_servo, &position));
    TEST_ASSERT_EQUAL_INT(STS_OK, write_goal(&len_servo, GAP_POSITION));
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_GetPresentPosition(&len_servo, &position));
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_servo_ping(&len_servo));
    assert_gap_sent(4U, "reads are not held back");
    TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, STS_SetTargetSpeed(&len_servo, GAP_SPEED, STS_DIR_CCW));

    const mock_step_t steps[] = {{rt_ack, EXPECTED_WRITE_ACK_LEN, STS_OK}, {rt_ack_hw, EXPECTED_WRITE_ACK_LEN, STS_OK},
                                 rt_failing_step(RT_CHECKSUM, rt_ack, EXPECTED_WRITE_ACK_LEN)};
    use_gap_bus();
    stop_clock();
    script.steps      = steps;
    script.step_count = 3U;
    TEST_ASSERT_EQUAL_INT(STS_OK, write_goal(&len_servo, GAP_POSITION));
    TEST_ASSERT_EQUAL_INT(STS_ERR_HARDWARE, STS_servo_ping(&len_servo));
    TEST_ASSERT_EQUAL_INT(STS_ERR_CHECKSUM, STS_servo_ping(&len_servo));
    TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, next_write(&len_servo));
    assert_gap_sent(3U, "a ping that fails does not end the gap");
}

/* A clock about to wrap neither ends the gap early nor keeps it open. */
void test_STS_Gap_Survives_Clock_Wrap(void) {
    for (uint32_t before = 0U; before < GAP_TICKS; before++) {
        use_gap_bus();
        stop_clock();
        mock_clock.now = UINT32_MAX - before;
        TEST_ASSERT_EQUAL_INT(STS_OK, write_goal(&len_servo, GAP_POSITION));
        TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, next_write(&len_servo));
        mock_clock.now += GAP_TICKS;
        TEST_ASSERT_EQUAL_INT(STS_OK, next_write(&len_servo));
    }
}

/* A machine left powered for more than 2^31 ms (25 days) between two writes. */
void test_STS_Gap_Is_Over_After_A_Long_Idle_Time(void) {
    use_gap_bus();
    TEST_ASSERT_EQUAL_INT(STS_OK, write_goal(&len_servo, GAP_POSITION));
    mock_clock.now += 0x90000000U;
    stop_clock();
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTargetSpeed(&len_servo, GAP_SPEED, STS_DIR_CCW));
}

/* A clock that is not running, such as an RTOS tick before the scheduler starts: a clear error, and no endless wait. */
void test_STS_Gap_Stopped_Clock_Refuses_The_Write(void) {
    use_gap_bus();
    stop_clock();
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTargetSpeed(&len_servo, GAP_SPEED, STS_DIR_CCW));

    uint32_t reads = mock_clock.reads;
    TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, write_goal(&len_servo, GAP_POSITION));
    TEST_ASSERT_EQUAL_UINT32(STS_CLOCK_MAX_POLLS, mock_clock.reads - reads);
    assert_gap_sent(1U, "the refused write is neither sent nor counted");
    TEST_ASSERT_EQUAL_UINT32(TEST_SEED_HARD_FAILURES, len_bus.bus.hard_failures);

    mock_clock.step = 1U;
    TEST_ASSERT_EQUAL_INT(STS_OK, write_goal(&len_servo, GAP_POSITION));
    assert_gap_sent(2U, "sent once the clock runs");
}

/* Torque off is the stop command: it goes out whatever the clock does. Nothing else does, whatever its value. */
void test_STS_Gap_Stopped_Clock_Still_Sends_Torque_Off(void) {
    use_gap_bus();
    stop_clock();
    TEST_ASSERT_EQUAL_INT(STS_OK, write_goal(&len_servo, GAP_POSITION));
    TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, STS_SetTorqueEnable(&len_servo, VW_TORQUE_ON));
    TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, STS_SetTargetAcceleration(&len_servo, 0U));
    TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, STS_SetTargetPWM(&len_servo, 0U, STS_DIR_CCW));
    TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, STS_SetOperatingMode(&len_servo, STS_MODE_POSITION));
    assert_gap_sent(3U, "only the goal, the mode read of the torque on and the lock read of the mode change");

    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTorqueEnable(&len_servo, VW_TORQUE_OFF));
    assert_gap_sent(4U, "torque off is sent and counted");
    TEST_ASSERT_EQUAL_HEX8(EXPECTED_REG_TORQUE_ENABLE, script.tx_log[3][VW_IDX_ADDRESS]);
    TEST_ASSERT_EQUAL_HEX8(VW_TORQUE_OFF, script.tx_log[3][VW_IDX_VALUE]);

    /* The goal's gap is still due. */
    TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, STS_SetTorqueEnable(&len_servo, VW_TORQUE_ON));

    sts_servo_t all = gap_servo(STS_ID_BROADCAST_SYNC);
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTorqueEnable(&all, VW_TORQUE_OFF));
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTorqueEnableVerified(&len_servo, VW_TORQUE_OFF));
}

/* A stop that got no reply must not look like one that worked. */
void test_STS_Gap_Stopped_Clock_Torque_Off_Reports_A_Lost_Reply(void) {
    const mock_step_t steps[] = {{rt_ack, EXPECTED_WRITE_ACK_LEN, STS_OK}, {NULL, 0U, STS_OK}};
    use_gap_bus();
    stop_clock();
    script.steps      = steps;
    script.step_count = 2U;
    TEST_ASSERT_EQUAL_INT(STS_OK, write_goal(&len_servo, GAP_POSITION));
    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, STS_SetTorqueEnable(&len_servo, VW_TORQUE_OFF));
    assert_gap_sent(2U, "torque off is sent");
}

/* A 16-bit write that includes the torque register is judged by the byte that lands in it. */
void test_STS_Gap_Torque_Off_Inside_A_16_Bit_Write(void) {
    use_gap_bus();
    stop_clock();
    TEST_ASSERT_EQUAL_INT(STS_OK, write_goal(&len_servo, GAP_POSITION));
    TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, STS_Write16(&len_servo, STS_REG_TORQUE_ENABLE, 0x0001U));
    TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, STS_Write16(&len_servo, STS_REG_TORQUE_ENABLE - 1U, 0x0100U));
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_Write16(&len_servo, STS_REG_TORQUE_ENABLE, 0x3200U));
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_Write16(&len_servo, STS_REG_TORQUE_ENABLE - 1U, 0x0001U));
}

/* Torque off still leaves the gap when the clock runs: sent at once it would undo an earlier speed or acceleration. */
void test_STS_Gap_Torque_Off_Waits_While_The_Clock_Runs(void) {
    sts_servo_t all = gap_servo(STS_ID_BROADCAST_SYNC);
    sts_servo_t *const stopped[] = {&len_servo, &all};

    for (size_t i = 0U; i < 2U; i++) {
        use_gap_bus();
        TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTargetSpeed(&len_servo, GAP_SPEED, STS_DIR_CCW));
        TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTorqueEnable(stopped[i], VW_TORQUE_OFF));
        TEST_ASSERT_EQUAL_UINT32(gap_end_tick[0] + GAP_TICKS, gap_tx_tick[1]);
    }
}

/* Entering PWM mode writes 0 to 0x2C, a motion register, reads the lock and then writes the mode. */
void test_STS_Gap_Between_PWM_Clear_And_Mode(void) {
    use_gap_bus();
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetOperatingMode(&len_servo, STS_MODE_PWM));
    assert_gap_sent(3U, "clear, lock read, mode");
    TEST_ASSERT_EQUAL_UINT32(gap_end_tick[0] + GAP_TICKS, gap_tx_tick[2]);

    use_gap_bus();
    stop_clock();
    TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, STS_SetOperatingMode(&len_servo, STS_MODE_PWM));
    assert_gap_sent(2U, "the clear and the lock read are sent, the mode is not");

    use_gap_bus();
    stop_clock();
    TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, STS_SetOperatingModeVerified(&len_servo, STS_MODE_PWM));
    assert_gap_sent(3U, "the clear, its read-back and the lock read are sent, the mode is not");

    use_gap_bus();
    stop_clock();
    TEST_ASSERT_EQUAL_INT(STS_OK, write_goal(&len_servo, GAP_POSITION));
    uint32_t reads = mock_clock.reads;
    TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, STS_SetOperatingMode(&len_servo, STS_MODE_PWM));
    TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, STS_SetOperatingModeVerified(&len_servo, STS_MODE_PWM));
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(2U * STS_CLOCK_MAX_POLLS, mock_clock.reads - reads, "one wait each: the mode is not tried");
    assert_gap_sent(1U, "after a goal the clear has to wait too: neither is sent");
}

/* A write that was never sent has nothing to read back, and a second try would only wait again. */
void test_STS_Gap_Verified_Writes_Report_The_Stopped_Clock(void) {
    use_gap_bus();
    stop_clock();
    TEST_ASSERT_EQUAL_INT(STS_OK, write_goal(&len_servo, GAP_POSITION));
    uint32_t reads = mock_clock.reads;
    TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, STS_Write8Verified(&len_servo, STS_REG_ACCELERATION, 0U));
    TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, STS_Write16Verified(&len_servo, STS_REG_GOAL_SPEED, 0U));
    TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, STS_SetTorqueEnableVerified(&len_servo, VW_TORQUE_ON));
    TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, STS_SetTorqueLimitVerified(&len_servo, 0U));
    TEST_ASSERT_EQUAL_UINT32(4U * STS_CLOCK_MAX_POLLS, mock_clock.reads - reads);
    assert_gap_sent(2U, "the mode read of the torque on, but no write and no read-back");
}

/* A clock pointer lost after init is handled like a stopped clock, not called. */
void test_STS_Gap_Missing_Clock_Refuses_The_Write(void) {
    use_gap_bus();
    len_bus.bus.get_tick_ms = NULL;
    TEST_ASSERT_EQUAL_INT(STS_OK, write_goal(&len_servo, GAP_POSITION));
    TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, STS_SetTargetSpeed(&len_servo, GAP_SPEED, STS_DIR_CCW));
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTorqueEnable(&len_servo, VW_TORQUE_OFF));
}

/* ==========================================================================
 * TORQUE ON
 * In speed and PWM mode the goal outlives torque off, and torque on starts the motor with it. The driver therefore
 * reads the mode and sets that goal to 0 before it turns torque on.
 * ========================================================================== */

#define TON_OLD_SPEED               512U   /* 0x0200: only the high byte tells it from 0 */
#define TON_OLD_PWM                 300U
#define TON_MAX_PACKETS             GAP_MAX_TX

typedef sts_result_t (*ton_call_t)(sts_servo_t *servo, uint32_t enable);
static const ton_call_t ton_plain    = STS_SetTorqueEnable;
static const ton_call_t ton_verified = STS_SetTorqueEnableVerified;

#define SIM_SETTINGS_LAST           0x27U
#define SIM_SAVE_MS                 400U   /* The longest erase that the data sheet of the servo's processor allows */

/* A servo as measured on the bench: goals outlive torque off, a goal write of the active mode turns torque on, and in
 * speed and PWM mode torque on turns the motor unless the goal is 0. A setting is used at once. With the lock open the
 * servo also saves it, unless that value is saved already, and answers when that is done. A packet can go wrong. */
static struct {
    uint8_t     reg[EXPECTED_REG_LOCK + 1U];
    uint8_t     saved[EXPECTED_REG_LOCK + 1U];   /* Settings in use again after a power-up */
    uint32_t    saves;
    uint32_t    answer_ms;     /* Until the servo answers this packet */
    uint32_t    busy_until;    /* Clock when the save is over */
    uint8_t     other_id;      /* Another servo, which answers a ping; ID 10 for none */
    uint8_t     status;        /* Status byte of every reply */
    uint8_t     started;       /* 1 once a write has started the motor */
    uint32_t    bad_at;        /* First packet that goes wrong, counted from 1; 0 = none */
    uint32_t    bad_more;      /* How many packets after that one go wrong too */
    rt_class_t  bad_class;     /* How the driver misses the reply. RT_CLASS_COUNT: it gets this instead: */
    mock_step_t bad;
    uint8_t     bad_arrives;   /* 1 = the servo got the packet all the same */
    uint8_t     bad_restarts;  /* 1 = its supply fails then: it starts again with what it has saved */
} sim;

static uint32_t sim_limit_ms[GAP_MAX_TX];   /* Time the driver allowed for each reply */

static uint16_t sim_get16(uint8_t reg) {
    return (uint16_t)(sim.reg[reg] | ((uint16_t)sim.reg[reg + 1U] << 8U));
}

static void sim_set16(uint8_t reg, uint16_t value) {
    sim.reg[reg]      = (uint8_t)(value & 0xFFU);
    sim.reg[reg + 1U] = (uint8_t)(value >> 8U);
}

/* The register that turns the motor in the servo's mode; the goal position in position and step mode. */
static uint8_t sim_goal_reg(void) {
    uint8_t mode = sim.reg[EXPECTED_REG_OPERATION_MODE];
    return (mode == STS_MODE_SPEED) ? EXPECTED_REG_GOAL_SPEED : (mode == STS_MODE_PWM) ? EXPECTED_REG_GOAL_PWM : EXPECTED_REG_GOAL_POSITION;
}

static void sim_write(uint8_t reg, const uint8_t *data, uint16_t len) {
    uint8_t goal = sim_goal_reg();
    memcpy(&sim.reg[reg], data, len);
    if (reg <= SIM_SETTINGS_LAST && sim.reg[EXPECTED_REG_LOCK] == EXPECTED_LOCK_OPEN && memcmp(&sim.saved[reg], data, len) != 0) {
        memcpy(&sim.saved[reg], data, len);
        sim.saves++;
        sim.answer_ms  = SIM_SAVE_MS;
        sim.busy_until = mock_clock.now + SIM_SAVE_MS;
    }
    if (reg <= goal && goal < reg + len) {
        sim.reg[EXPECTED_REG_TORQUE_ENABLE] = STS_TORQUE_ENABLE;
    }
    if (goal != EXPECTED_REG_GOAL_POSITION && sim_get16(goal) != 0U && sim.reg[EXPECTED_REG_TORQUE_ENABLE] != 0U) {
        sim.started = 1U;
    }
}

static void sim_restart(void) {
    memcpy(sim.reg, sim.saved, SIM_SETTINGS_LAST + 1U);
    sim.reg[EXPECTED_REG_TORQUE_ENABLE] = STS_TORQUE_DISABLE;
    sim.reg[EXPECTED_REG_LOCK]          = EXPECTED_LOCK_CLOSED;
    sim.busy_until = 0U;
}

/* What the driver gets instead of the reply in script.queue, which sim.bad_class spoils. */
static sts_result_t sim_bad_reply(void) {
    if (sim.bad_class != RT_CLASS_COUNT) {
        script.rx_fail_call = 0U;
        sim.bad = rt_failing_step(sim.bad_class, script.queue, script.queue_len);
        script.rx_fail_call += (script.rx_fail_call != 0U) ? script.rx_count : 0U;
    }
    if (sim.bad.reply != NULL) {
        memcpy(script.queue, sim.bad.reply, sim.bad.reply_len);
    }
    script.queue_len = sim.bad.reply_len;
    if (sim.bad_restarts != 0U) {
        sim_restart();
    }
    return sim.bad.tx_result;
}

static sts_result_t sim_tx(sts_bus_t *bus, const uint8_t *data, uint16_t len) {
    const uint8_t  id     = data[STS_IDX_ID];
    const uint8_t  inst   = data[STS_IDX_INSTRUCTION];
    const uint8_t  own_id = sim.reg[EXPECTED_REG_ID];
    const uint8_t  reg    = (inst == EXPECTED_INST_PING) ? 0U : data[VW_IDX_ADDRESS];
    const uint16_t sent   = (inst == EXPECTED_INST_WRITE) ? (uint16_t)(len - VW_IDX_VALUE - 1U) : 0U;
    const uint16_t wanted = (inst == VW_INST_READ) ? data[VW_IDX_VALUE] : 0U;
    gap_log_tx();
    TEST_ASSERT_EQUAL_INT(STS_OK, mock_script_tx(bus, data, len));
    TEST_ASSERT_LESS_OR_EQUAL_size_t(sizeof(sim.reg), (size_t)reg + sent + wanted);
    TEST_ASSERT_TRUE_MESSAGE(mock_clock.step == 0U || mock_clock.now >= sim.busy_until, "a packet during a save");

    const uint8_t is_bad = (sim.bad_at != 0U && script.tx_count >= sim.bad_at && script.tx_count - sim.bad_at <= sim.bad_more) ? 1U : 0U;
    sim.answer_ms = 0U;
    if (sent != 0U && (id == own_id || id == STS_ID_BROADCAST_SYNC) && (is_bad == 0U || sim.bad_arrives != 0U)) {
        sim_write(reg, &data[VW_IDX_VALUE], sent);
    }
    simulate_servo_response(id, sim.status, &sim.reg[reg], wanted, script.queue);
    script.queue_len = (uint16_t)(EXPECTED_WRITE_ACK_LEN + wanted);
    if (is_bad != 0U) {
        return sim_bad_reply();
    }
    if (id != own_id && (id != sim.other_id || inst != EXPECTED_INST_PING)) {
        script.queue_len = 0U;
    }
    return STS_OK;
}

/* A save is answered once it is over, and waiting for a missing reply takes the whole limit. */
static sts_result_t sim_rx(sts_bus_t *bus, uint8_t *data, uint16_t len, uint32_t timeout_ms) {
    const uint32_t i = script.tx_count - 1U;
    sts_result_t res = STS_ERR_TIMEOUT;
    sim_limit_ms[i] = timeout_ms;
    if (sim.answer_ms <= timeout_ms) {
        res = gap_rx(bus, data, len, timeout_ms);
    }
    if (mock_clock.step != 0U) {
        mock_clock.now += (res == STS_OK) ? sim.answer_ms : (res == STS_ERR_TIMEOUT) ? timeout_ms : 0U;
    }
    sim.answer_ms   = 0U;
    gap_end_tick[i] = mock_clock.now;
    return res;
}

/* ID 10 in the given mode with torque off, the lock closed and a goal left over in each register; no read retries. */
static void use_sim_bus(uint8_t mode) {
    use_gap_bus();
    len_bus.bus.transmit = sim_tx;
    len_bus.bus.receive  = sim_rx;
    memset(&sim, 0, sizeof(sim));
    memset(sim_limit_ms, 0, sizeof(sim_limit_ms));
    sim.bad_class = RT_CLASS_COUNT;
    sim.other_id  = TEST_VALID_ID;
    sim.reg[EXPECTED_REG_ID]             = TEST_VALID_ID;
    sim.reg[EXPECTED_REG_OPERATION_MODE] = mode;
    sim.reg[EXPECTED_REG_LOCK]           = EXPECTED_LOCK_CLOSED;
    memcpy(sim.saved, sim.reg, SIM_SETTINGS_LAST + 1U);
    sim_set16(EXPECTED_REG_GOAL_SPEED, TON_OLD_SPEED);
    sim_set16(EXPECTED_REG_GOAL_PWM, TON_OLD_PWM);
}

/* Packet nr fails as class c says. */
static void sim_fail_at(uint32_t nr, rt_class_t c) {
    sim.bad_at    = nr;
    sim.bad_class = c;
}

/* Packet i as a letter. Lower case writes: s 0 to goal speed, p 0 to goal PWM, t 1 to torque enable, m a move (0x29 to
 * 0x2F), c and o the lock closed and open, i VW_NEW_ID, v any other setting. Upper case reads the same registers, with L for
 * the lock, and M reads the mode. n is a ping and '?' any other packet. */
static char packet_letter(uint32_t i) {
    static const struct { char key; uint8_t len; uint8_t body[4]; } known[] = {
        { 'M', 3U, { VW_INST_READ, EXPECTED_REG_OPERATION_MODE, 1U } },
        { 's', 4U, { EXPECTED_INST_WRITE, EXPECTED_REG_GOAL_SPEED, 0U, 0U } },
        { 'S', 3U, { VW_INST_READ, EXPECTED_REG_GOAL_SPEED, 2U } },
        { 'p', 4U, { EXPECTED_INST_WRITE, EXPECTED_REG_GOAL_PWM, 0U, 0U } },
        { 'P', 3U, { VW_INST_READ, EXPECTED_REG_GOAL_PWM, 2U } },
        { 't', 3U, { EXPECTED_INST_WRITE, EXPECTED_REG_TORQUE_ENABLE, 1U } },
        { 'T', 3U, { VW_INST_READ, EXPECTED_REG_TORQUE_ENABLE, 1U } },
        { 'c', 3U, { EXPECTED_INST_WRITE, EXPECTED_REG_LOCK, EXPECTED_LOCK_CLOSED } },
        { 'o', 3U, { EXPECTED_INST_WRITE, EXPECTED_REG_LOCK, EXPECTED_LOCK_OPEN } },
        { 'L', 3U, { VW_INST_READ, EXPECTED_REG_LOCK, 1U } },
        { 'i', 3U, { EXPECTED_INST_WRITE, EXPECTED_REG_ID, VW_NEW_ID } },
        { 'I', 3U, { VW_INST_READ, EXPECTED_REG_ID, 1U } },
        { 'n', 1U, { EXPECTED_INST_PING } },
    };
    const uint8_t *body = &script.tx_log[i][STS_IDX_INSTRUCTION];
    const uint16_t len  = (uint16_t)(script.tx_log_len[i] - STS_IDX_INSTRUCTION - 1U);
    for (size_t k = 0U; k < sizeof(known) / sizeof(known[0]); k++) {
        if (len == known[k].len && memcmp(body, known[k].body, len) == 0) {
            return known[k].key;
        }
    }
    if (body[0] == EXPECTED_INST_WRITE && body[1] == EXPECTED_REG_ACCELERATION && script.tx_log_len[i] == EXPECTED_MOVE_PACKET_LEN) {
        return 'm';
    }
    if (body[1] > EXPECTED_REG_ID && body[1] <= SIM_SETTINGS_LAST) {
        return (body[0] == EXPECTED_INST_WRITE) ? 'v' : 'V';
    }
    return '?';
}

/* The packets sent, and the ID each went to: 0 for ID 10, 1 for VW_NEW_ID, a for all servos. */
static void assert_packets_to(const char *expected, const char *ids, const char *msg) {
    char sent[GAP_MAX_TX + 1U] = {0};
    char to[GAP_MAX_TX + 1U]   = {0};
    TEST_ASSERT_LESS_OR_EQUAL_UINT32_MESSAGE(GAP_MAX_TX, script.tx_count, msg);
    for (uint32_t i = 0U; i < script.tx_count; i++) {
        const uint8_t id = script.tx_log[i][STS_IDX_ID];
        sent[i] = packet_letter(i);
        to[i]   = (id == TEST_VALID_ID) ? '0' : (id == VW_NEW_ID) ? '1' : (id == STS_ID_BROADCAST_SYNC) ? 'a' : '?';
    }
    TEST_ASSERT_EQUAL_STRING_MESSAGE(expected, sent, msg);
    TEST_ASSERT_EQUAL_STRING_MESSAGE(ids, to, msg);
}

/* The packets sent, all to ID 10. */
static void assert_packets(const char *expected, const char *msg) {
    char ids[GAP_MAX_TX + 1U] = {0};
    TEST_ASSERT_LESS_OR_EQUAL_UINT32_MESSAGE(GAP_MAX_TX, script.tx_count, msg);
    memset(ids, '0', script.tx_count);
    assert_packets_to(expected, ids, msg);
}

/* Speed and PWM mode: the old goal goes to 0 first, also with torque on already. Position and step mode: no extra write,
 * so the speed limit in the goal speed register stays. */
void test_STS_Torque_On_Leaves_The_Motor_At_Rest(void) {
    const struct { uint8_t mode; const char *plain; const char *verified; uint16_t speed; uint16_t pwm; } cases[] = {
        { STS_MODE_POSITION, "Mt",  "MtT",   TON_OLD_SPEED, TON_OLD_PWM },
        { STS_MODE_SPEED,    "Mst", "MsStT", 0U,            TON_OLD_PWM },
        { STS_MODE_PWM,      "Mpt", "MpPtT", TON_OLD_SPEED, 0U },
        { STS_MODE_STEP,     "Mt",  "MtT",   TON_OLD_SPEED, TON_OLD_PWM },
    };
    for (size_t i = 0U; i < 4U * (sizeof(cases) / sizeof(cases[0])); i++) {
        uint8_t verified = (uint8_t)(i % 2U);
        const char *packets = (verified != 0U) ? cases[i / 4U].verified : cases[i / 4U].plain;
        use_sim_bus(cases[i / 4U].mode);
        sim.reg[EXPECTED_REG_TORQUE_ENABLE] = (uint8_t)((i / 2U) % 2U);

        TEST_ASSERT_EQUAL_INT_MESSAGE(STS_OK, ((verified != 0U) ? ton_verified : ton_plain)(&len_servo, VW_TORQUE_ON), packets);
        assert_packets(packets, packets);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(0U, sim.started, packets);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(STS_TORQUE_ENABLE, sim.reg[EXPECTED_REG_TORQUE_ENABLE], packets);
        TEST_ASSERT_EQUAL_UINT16_MESSAGE(cases[i / 4U].speed, sim_get16(EXPECTED_REG_GOAL_SPEED), packets);
        TEST_ASSERT_EQUAL_UINT16_MESSAGE(cases[i / 4U].pwm, sim_get16(EXPECTED_REG_GOAL_PWM), packets);
    }
}

/* Without the mode there is no telling whether the motor would start: the error is returned and nothing is written. */
void test_STS_Torque_On_Not_Sent_Without_The_Mode(void) {
    for (uint32_t c = 0U; c < RT_CLASS_COUNT; c++) {
        use_sim_bus(STS_MODE_SPEED);
        sim_fail_at(1U, (rt_class_t)c);
        TEST_ASSERT_EQUAL_INT_MESSAGE(rt_classes[c].code, STS_SetTorqueEnable(&len_servo, VW_TORQUE_ON), rt_classes[c].name);
        assert_packets("M", rt_classes[c].name);

        use_sim_bus(STS_MODE_SPEED);
        sim_fail_at(1U, (rt_class_t)c);
        TEST_ASSERT_EQUAL_INT_MESSAGE(STS_OK, STS_SetTorqueEnableVerified(&len_servo, VW_TORQUE_ON), rt_classes[c].name);
        assert_packets("MMsStT", rt_classes[c].name);
    }

    const uint8_t unknown[] = {STS_MODE_STEP + 1U, 0xFFU};
    for (size_t i = 0U; i < sizeof(unknown); i++) {
        use_sim_bus(unknown[i]);
        TEST_ASSERT_EQUAL_INT(STS_ERR_MODE, STS_SetTorqueEnable(&len_servo, VW_TORQUE_ON));
        TEST_ASSERT_EQUAL_INT(STS_ERR_MODE, STS_SetTorqueEnableVerified(&len_servo, VW_TORQUE_ON));
        assert_packets("MMM", "a mode this driver does not know");
    }
}

/* A write is sent once. If the 0 fails, torque on is not sent at all. */
void test_STS_Torque_On_Failed_Write_Not_Repeated(void) {
    const struct { uint8_t mode; uint32_t bad_at; const char *packets; } cases[] = {
        { STS_MODE_SPEED, 2U, "Ms" }, { STS_MODE_PWM, 2U, "Mp" }, { STS_MODE_SPEED, 3U, "Mst" }, { STS_MODE_POSITION, 2U, "Mt" },
    };
    for (size_t i = 0U; i < sizeof(cases) / sizeof(cases[0]); i++) {
        for (uint32_t c = 0U; c < RT_CLASS_COUNT; c++) {
            use_sim_bus(cases[i].mode);
            sim_fail_at(cases[i].bad_at, (rt_class_t)c);
            TEST_ASSERT_EQUAL_INT_MESSAGE(rt_classes[c].code, STS_SetTorqueEnable(&len_servo, VW_TORQUE_ON), rt_classes[c].name);
            assert_packets(cases[i].packets, rt_classes[c].name);
        }
    }
}

/* A fault flag is no failure: the servo answered, with the mode as well, and it got the write. */
void test_STS_Torque_On_When_Servo_Flags_Fault(void) {
    use_sim_bus(STS_MODE_SPEED);
    sim.status = STS_BIT_ERR_OVERHEAT;
    TEST_ASSERT_EQUAL_INT(STS_ERR_HARDWARE, STS_SetTorqueEnable(&len_servo, VW_TORQUE_ON));
    assert_packets("Mst", "plain");

    use_sim_bus(STS_MODE_PWM);
    sim.status = STS_BIT_ERR_OVERHEAT;
    TEST_ASSERT_EQUAL_INT(STS_ERR_HARDWARE, STS_SetTorqueEnableVerified(&len_servo, VW_TORQUE_ON));
    assert_packets("MpPtT", "verified, confirmed and so not repeated");

    /* The flag is on the 0 only: the result is the torque write's own. */
    use_sim_bus(STS_MODE_SPEED);
    sim.bad_at      = 2U;
    sim.bad         = (mock_step_t){rt_ack_hw, EXPECTED_WRITE_ACK_LEN, STS_OK};
    sim.bad_arrives = 1U;
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTorqueEnable(&len_servo, VW_TORQUE_ON));
    assert_packets("Mst", "flag on the 0 only");
}

/* A flagged reply without the mode in it: STS_ERR_HARDWARE would read as "torque is on". */
void test_STS_Torque_On_Faulted_Reply_Without_Mode_Is_Malformed(void) {
    const mock_step_t no_data = vw_no_data_reply(STS_BIT_ERR_OVERHEAT);
    const mock_step_t steps[] = { no_data, no_data, no_data, no_data, no_data, no_data, no_data, no_data, no_data };
    uint8_t ids[VW_COUNT(steps)];
    memset(ids, VW_NOISE_ID, sizeof(ids));
    use_vw_bus(steps, VW_COUNT(steps));
    vw_from_id(VW_NOISE_ID);

    /* Three attempts at the mode each time; the verified form asks for it twice. */
    TEST_ASSERT_EQUAL_INT(STS_ERR_MALFORMED, STS_SetTorqueEnable(&len_servo, VW_TORQUE_ON));
    TEST_ASSERT_EQUAL_INT(STS_ERR_MALFORMED, STS_SetTorqueEnableVerified(&len_servo, VW_TORQUE_ON));
    assert_vw_traffic("RRRRRRRRR", ids, STS_REG_OPERATION_MODE);
}

/* No servo answers a broadcast, so nobody's mode is known. Torque off by broadcast still goes out. */
void test_STS_Torque_On_Refuses_Broadcast(void) {
    const uint8_t ids[] = {STS_ID_BROADCAST_SYNC, STS_ID_BROADCAST_ASYNC};
    use_vw_bus(NULL, 0U);
    for (size_t i = 0U; i < sizeof(ids); i++) {
        len_servo.id = ids[i];
        TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetTorqueEnable(&len_servo, VW_TORQUE_ON));
        TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetTorqueEnableVerified(&len_servo, VW_TORQUE_ON));
    }
    TEST_ASSERT_EQUAL_UINT32(0U, script.tx_count);

    len_servo.id = STS_ID_BROADCAST_SYNC;
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTorqueEnable(&len_servo, VW_TORQUE_OFF));
    assert_vw_traffic("W", ids, STS_REG_TORQUE_ENABLE);
}

/* The verified form repeats everything once, from the mode on: the servo may have restarted in another mode. */
void test_STS_Torque_On_Verified_Repeats_From_The_Mode(void) {
    const mock_step_t other_mode[] = { VW_RB8(0U, STS_MODE_SPEED), VW_ACK, VW_RB16(0U, 0U), VW_ACK, VW_RB8(1U, VW_TORQUE_OFF),
                                       VW_RB8(2U, STS_MODE_PWM), VW_ACK, VW_RB16(1U, 0U), VW_ACK, VW_RB8(3U, VW_TORQUE_ON) };
    use_vw_bus(other_mode, VW_COUNT(other_mode));
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTorqueEnableVerified(&len_servo, VW_TORQUE_ON));
    assert_packets("MsStTMpPtT", "came back in PWM mode");

    const mock_step_t stays_off[] = { VW_RB8(0U, STS_MODE_SPEED), VW_ACK, VW_RB16(0U, 0U), VW_ACK, VW_RB8(1U, VW_TORQUE_OFF),
                                      VW_RB8(0U, STS_MODE_SPEED), VW_ACK, VW_RB16(0U, 0U), VW_ACK, VW_RB8(1U, VW_TORQUE_OFF) };
    use_vw_bus(stays_off, VW_COUNT(stays_off));
    TEST_ASSERT_EQUAL_INT(STS_ERR_VERIFY, STS_SetTorqueEnableVerified(&len_servo, VW_TORQUE_ON));
    assert_packets("MsStTMsStT", "one repeat, then final");

    const mock_step_t goal_stays[] = { VW_RB8(0U, STS_MODE_SPEED), VW_ACK, VW_RB16(0U, TON_OLD_SPEED),
                                       VW_RB8(0U, STS_MODE_SPEED), VW_ACK, VW_RB16(0U, TON_OLD_SPEED) };
    use_vw_bus(goal_stays, VW_COUNT(goal_stays));
    TEST_ASSERT_EQUAL_INT(STS_ERR_VERIFY, STS_SetTorqueEnableVerified(&len_servo, VW_TORQUE_ON));
    assert_packets("MsSMsS", "0 not confirmed: torque on not sent");

    const mock_step_t no_read_back[] = { VW_RB8(0U, STS_MODE_SPEED), VW_LOST, VW_LOST, VW_LOST, VW_LOST,
                                         VW_RB8(0U, STS_MODE_SPEED), VW_LOST, VW_LOST, VW_LOST, VW_LOST };
    use_vw_bus(no_read_back, VW_COUNT(no_read_back));
    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, STS_SetTorqueEnableVerified(&len_servo, VW_TORQUE_ON));
    assert_packets("MsSSSMsSSS", "no answer about the 0: torque on not sent");

    const mock_step_t no_answer_on[] = { VW_RB8(0U, STS_MODE_POSITION), VW_ACK, VW_LOST, VW_LOST, VW_LOST,
                                         VW_RB8(0U, STS_MODE_POSITION), VW_ACK, VW_LOST, VW_LOST, VW_LOST };
    use_vw_bus(no_answer_on, VW_COUNT(no_answer_on));
    TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, STS_SetTorqueEnableVerified(&len_servo, VW_TORQUE_ON));
    assert_packets("MtTTTMtTTT", "no answer about torque: repeated once, not reported as on");
}

/* One packet lost anywhere, the command or only its reply: the motor never starts, and the verified form succeeds.
 * So does the plain form if the mode read was hit, because reads are retried. */
void test_STS_Torque_On_Never_Starts_The_Motor_When_A_Packet_Is_Lost(void) {
    const uint8_t modes[] = {STS_MODE_SPEED, STS_MODE_PWM};
    for (uint32_t i = 0U; i < 8U * TON_MAX_PACKETS; i++) {
        uint8_t mode     = modes[i % 2U];
        uint8_t verified = (uint8_t)((i / 2U) % 2U);
        char msg[48];
        use_sim_bus(mode);
        len_bus.bus.max_read_retries = 1U;
        sim.bad_arrives = (uint8_t)((i / 4U) % 2U);
        sim.bad_at      = 1U + (i / 8U);
        (void)snprintf(msg, sizeof(msg), "mode %u, verified %u, packet %u, arrives %u", (unsigned)mode, (unsigned)verified,
                       (unsigned)sim.bad_at, (unsigned)sim.bad_arrives);

        sts_result_t res = ((verified != 0U) ? ton_verified : ton_plain)(&len_servo, VW_TORQUE_ON);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(0U, sim.started, msg);
        if (verified != 0U || sim.bad_at == 1U) {
            TEST_ASSERT_EQUAL_INT_MESSAGE(STS_OK, res, msg);
        }
        if (res == STS_OK) {
            TEST_ASSERT_EQUAL_UINT8_MESSAGE(STS_TORQUE_ENABLE, sim.reg[EXPECTED_REG_TORQUE_ENABLE], msg);
            TEST_ASSERT_EQUAL_UINT16_MESSAGE(0U, sim_get16(sim_goal_reg()), msg);
        }
    }
}

/* A speed just written keeps the 0 waiting, and the 0 keeps torque on waiting. */
void test_STS_Torque_On_Keeps_The_Gap_Around_The_0(void) {
    use_sim_bus(STS_MODE_SPEED);
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTargetSpeed(&len_servo, GAP_SPEED, STS_DIR_CCW));
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTorqueEnable(&len_servo, VW_TORQUE_ON));
    assert_packets("?Mst", "speed, then torque on");
    TEST_ASSERT_EQUAL_UINT32(gap_end_tick[0] + GAP_TICKS, gap_tx_tick[2]);
    TEST_ASSERT_EQUAL_UINT32(gap_end_tick[2] + GAP_TICKS, gap_tx_tick[3]);
}

/* With a stopped clock torque on is refused: before the 0 if a gap is open, otherwise after it. */
void test_STS_Torque_On_Stopped_Clock(void) {
    const ton_call_t calls[]  = {ton_plain, ton_verified};
    const char *const after_0[] = {"Ms", "MsS"};
    for (size_t i = 0U; i < 2U; i++) {
        use_sim_bus(STS_MODE_SPEED);
        stop_clock();
        TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTargetAcceleration(&len_servo, 0U));
        TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, calls[i](&len_servo, VW_TORQUE_ON));
        assert_packets("?M", "gap open: nothing written");

        use_sim_bus(STS_MODE_SPEED);
        stop_clock();
        TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, calls[i](&len_servo, VW_TORQUE_ON));
        assert_packets(after_0[i], "no gap open: the 0 is written, torque on is not");
        TEST_ASSERT_EQUAL_UINT8(0U, sim.started);
    }
}

/* ==========================================================================
 * MOVES
 * One write carries ramp, goal and speed limit. The driver reads the mode first: in speed mode the same write turns the
 * wheel, and a step sent to a servo in position mode would be a place.
 * ========================================================================== */

#define MOVE_POSITION               0x0BB8U   /* 3000 */
#define MOVE_STEPS                  400U
#define MOVE_STEPS_CW               0x8190U   /* 400 with the direction bit */
#define MOVE_OLD_RAMP               7U
#define MOVE_OLD_GOAL               0x0123U

typedef sts_result_t (*move_call_t)(sts_servo_t *servo, uint32_t speed_limit, uint32_t acceleration);

static sts_result_t move_to(sts_servo_t *servo, uint32_t speed_limit, uint32_t acceleration) {
    return STS_SetTargetPosition(servo, MOVE_POSITION, speed_limit, acceleration);
}

static sts_result_t move_by(sts_servo_t *servo, uint32_t speed_limit, uint32_t acceleration) {
    return STS_SetTargetStep(servo, MOVE_STEPS, STS_DIR_CW, speed_limit, acceleration);
}

static const struct { const char *name; move_call_t call; uint8_t mode; uint16_t goal; } moves[] = {
    { "position", move_to, STS_MODE_POSITION, MOVE_POSITION },
    { "step",     move_by, STS_MODE_STEP,     MOVE_STEPS_CW },
};
#define MOVE_COUNT                  (sizeof(moves) / sizeof(moves[0]))

/* The simulated servo in the given mode, with an old value in every motion register. */
static void use_move_bus(uint8_t mode) {
    use_sim_bus(mode);
    sim.reg[EXPECTED_REG_ACCELERATION] = MOVE_OLD_RAMP;
    sim_set16(EXPECTED_REG_GOAL_POSITION, MOVE_OLD_GOAL);
}

static void assert_motion_registers(uint8_t ramp, uint16_t goal, uint16_t pwm, uint16_t limit, const char *msg) {
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(ramp, sim.reg[EXPECTED_REG_ACCELERATION], msg);
    TEST_ASSERT_EQUAL_HEX16_MESSAGE(goal, sim_get16(EXPECTED_REG_GOAL_POSITION), msg);
    TEST_ASSERT_EQUAL_HEX16_MESSAGE(pwm, sim_get16(EXPECTED_REG_GOAL_PWM), msg);
    TEST_ASSERT_EQUAL_HEX16_MESSAGE(limit, sim_get16(EXPECTED_REG_GOAL_SPEED), msg);
}

static void assert_no_move(const char *msg) {
    assert_motion_registers(MOVE_OLD_RAMP, MOVE_OLD_GOAL, TON_OLD_PWM, TON_OLD_SPEED, msg);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(STS_TORQUE_DISABLE, sim.reg[EXPECTED_REG_TORQUE_ENABLE], msg);
}

/* Lowest, highest and named values; whatever was in the registers before is replaced. */
void test_STS_Move_Carries_Its_Limit_And_Ramp(void) {
    const struct { uint32_t limit; uint32_t ramp; uint16_t limit_reg; uint8_t ramp_reg; } cases[] = {
        { MOVE_LIMIT,         MOVE_RAMP,            MOVE_LIMIT, MOVE_RAMP },
        { 1U,                 1U,                   1U,         1U },
        { STS_MAX_SPEED,      STS_MAX_ACCELERATION, 3073U,      150U },
        { STS_SPEED_NO_LIMIT, MOVE_RAMP,            0U,         MOVE_RAMP },
        { MOVE_LIMIT,         STS_ACCEL_NO_RAMP,    MOVE_LIMIT, 0U },
    };
    for (size_t i = 0U; i < MOVE_COUNT; i++) {
        for (size_t c = 0U; c < sizeof(cases) / sizeof(cases[0]); c++) {
            use_move_bus(moves[i].mode);
            TEST_ASSERT_EQUAL_INT_MESSAGE(STS_OK, moves[i].call(&len_servo, cases[c].limit, cases[c].ramp), moves[i].name);
            assert_packets("Mm", moves[i].name);
            assert_motion_registers(cases[c].ramp_reg, moves[i].goal, 0U, cases[c].limit_reg, moves[i].name);
            TEST_ASSERT_EQUAL_UINT32_MESSAGE(EXPECTED_REPLY_TIMEOUT_MS, script.last_timeout_ms, moves[i].name);
        }
    }
}

/* 0 would remove a limit that the caller only forgot to give. The wide values hold a valid one in their low 8 or 16 bits.
 * Each name in the other's place is a limit and a ramp that were swapped: it must not run without a limit. */
void test_STS_Move_Refuses_A_Limit_Or_Ramp_Of_0_Or_Out_Of_Range(void) {
    const uint32_t bad_limits[] = {0U, STS_MAX_SPEED + 1U, 0xFFFFU, 0x10001U, 0x101F4U, STS_ACCEL_NO_RAMP, 0x30000U, 0xFFFFFFFFU};
    const uint32_t bad_ramps[]  = {0U, STS_MAX_ACCELERATION + 1U, 0xFFU, 0x100U, 0x119U, 0x10001U, STS_SPEED_NO_LIMIT, 0x30000U, 0xFFFFFFFFU};
    for (size_t i = 0U; i < MOVE_COUNT; i++) {
        use_move_bus(moves[i].mode);
        for (size_t v = 0U; v < sizeof(bad_limits) / sizeof(bad_limits[0]); v++) {
            TEST_ASSERT_EQUAL_INT_MESSAGE(STS_ERR_INVALID_PARAM, moves[i].call(&len_servo, bad_limits[v], MOVE_RAMP), moves[i].name);
        }
        for (size_t v = 0U; v < sizeof(bad_ramps) / sizeof(bad_ramps[0]); v++) {
            TEST_ASSERT_EQUAL_INT_MESSAGE(STS_ERR_INVALID_PARAM, moves[i].call(&len_servo, MOVE_LIMIT, bad_ramps[v]), moves[i].name);
        }
        assert_packets("", moves[i].name);
    }
}

/* Any other mode, known or not: only the mode is read. */
void test_STS_Move_Not_Sent_In_Another_Mode(void) {
    const uint8_t modes[] = {STS_MODE_POSITION, STS_MODE_SPEED, STS_MODE_PWM, STS_MODE_STEP, STS_MODE_STEP + 1U, 0xFFU};
    for (size_t i = 0U; i < MOVE_COUNT * sizeof(modes); i++) {
        uint8_t mode = modes[i / MOVE_COUNT];
        const char *name = moves[i % MOVE_COUNT].name;
        if (mode == moves[i % MOVE_COUNT].mode) {
            continue;
        }
        use_move_bus(mode);
        TEST_ASSERT_EQUAL_INT_MESSAGE(STS_ERR_MODE, moves[i % MOVE_COUNT].call(&len_servo, MOVE_LIMIT, MOVE_RAMP), name);
        assert_packets("M", name);
        assert_no_move(name);
    }
}

/* The read's own error is returned. A lost reply is read again, like any other read. */
void test_STS_Move_Not_Sent_Without_The_Mode(void) {
    for (uint32_t i = 0U; i < MOVE_COUNT * RT_CLASS_COUNT; i++) {
        const char *name = rt_classes[i / MOVE_COUNT].name;
        uint8_t mode = moves[i % MOVE_COUNT].mode;
        for (uint8_t retries = 0U; retries < 2U; retries++) {
            use_move_bus(mode);
            len_bus.bus.max_read_retries = retries;
            sim_fail_at(1U, (rt_class_t)(i / MOVE_COUNT));
            TEST_ASSERT_EQUAL_INT_MESSAGE((retries != 0U) ? STS_OK : rt_classes[i / MOVE_COUNT].code,
                                          moves[i % MOVE_COUNT].call(&len_servo, MOVE_LIMIT, MOVE_RAMP), name);
            assert_packets((retries != 0U) ? "MMm" : "M", name);
            if (retries == 0U) {
                assert_no_move(name);
            }
        }
    }
}

/* The write fails, with the command lost or only its reply: the servo has the whole move or nothing of it. */
void test_STS_Move_Whole_Or_Not_At_All_And_Sent_Once(void) {
    for (uint32_t i = 0U; i < 2U * MOVE_COUNT * RT_CLASS_COUNT; i++) {
        const uint32_t c = i / (2U * MOVE_COUNT);
        const uint32_t m = (i / 2U) % MOVE_COUNT;
        use_move_bus(moves[m].mode);
        len_bus.bus.max_read_retries = 1U;
        sim_fail_at(2U, (rt_class_t)c);
        sim.bad_arrives = (uint8_t)(i % 2U);
        TEST_ASSERT_EQUAL_INT_MESSAGE(rt_classes[c].code, moves[m].call(&len_servo, MOVE_LIMIT, MOVE_RAMP), rt_classes[c].name);
        assert_packets("Mm", rt_classes[c].name);
        assert_len_counters((len_counters_t){2U, 0U, 0U, 1U}, rt_classes[c].name);
        if (sim.bad_arrives != 0U) {
            assert_motion_registers(MOVE_RAMP, moves[m].goal, 0U, MOVE_LIMIT, rt_classes[c].name);
        } else {
            assert_no_move(rt_classes[c].name);
        }
    }
}

/* A flagged fault hides neither the mode nor the move: the servo got it, and the wrong mode is still noticed. */
void test_STS_Move_When_Servo_Flags_Fault(void) {
    for (size_t i = 0U; i < MOVE_COUNT; i++) {
        use_move_bus(moves[i].mode);
        sim.status = STS_BIT_ERR_OVERHEAT;
        TEST_ASSERT_EQUAL_INT_MESSAGE(STS_ERR_HARDWARE, moves[i].call(&len_servo, MOVE_LIMIT, MOVE_RAMP), moves[i].name);
        assert_packets("Mm", moves[i].name);

        use_move_bus(STS_MODE_SPEED);
        sim.status = STS_BIT_ERR_OVERHEAT;
        TEST_ASSERT_EQUAL_INT_MESSAGE(STS_ERR_MODE, moves[i].call(&len_servo, MOVE_LIMIT, MOVE_RAMP), moves[i].name);
        assert_packets("M", moves[i].name);
    }
}

/* No servo answers a broadcast, so nobody's mode is known. */
void test_STS_Move_Refuses_Broadcast(void) {
    const uint8_t ids[] = {STS_ID_BROADCAST_SYNC, STS_ID_BROADCAST_ASYNC};
    use_vw_bus(NULL, 0U);
    for (size_t i = 0U; i < MOVE_COUNT * sizeof(ids); i++) {
        len_servo.id = ids[i / MOVE_COUNT];
        TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, moves[i % MOVE_COUNT].call(&len_servo, MOVE_LIMIT, MOVE_RAMP));
    }
    TEST_ASSERT_EQUAL_UINT32(0U, script.tx_count);
}

/* The move waits for the gap after the write before it, and the next write waits for the move's. */
void test_STS_Move_Keeps_The_Gap(void) {
    use_move_bus(STS_MODE_POSITION);
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTargetAcceleration(&len_servo, MOVE_RAMP));
    TEST_ASSERT_EQUAL_INT(STS_OK, move_to(&len_servo, MOVE_LIMIT, MOVE_RAMP));
    TEST_ASSERT_EQUAL_INT(STS_OK, next_write(&len_servo));
    assert_packets("?Mmt", "acceleration, move, torque on");
    TEST_ASSERT_EQUAL_UINT32(gap_end_tick[0] + GAP_TICKS, gap_tx_tick[2]);
    TEST_ASSERT_EQUAL_UINT32(gap_end_tick[2] + GAP_TICKS, gap_tx_tick[3]);
}

void test_STS_Move_Stopped_Clock(void) {
    use_move_bus(STS_MODE_STEP);
    stop_clock();
    TEST_ASSERT_EQUAL_INT(STS_OK, move_by(&len_servo, MOVE_LIMIT, MOVE_RAMP));
    TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, move_by(&len_servo, MOVE_LIMIT, MOVE_RAMP));
    assert_packets("MmM", "the second step is not sent");
}

/* The names work here as well, and plain 0 stays valid: it stops the wheel in speed mode. */
void test_STS_Speed_And_Acceleration_Take_0_And_The_Names(void) {
    const uint32_t speeds[] = {0U, STS_SPEED_NO_LIMIT};
    const uint32_t ramps[]  = {0U, STS_ACCEL_NO_RAMP};
    const uint32_t bad_speeds[] = {0x10001U, STS_ACCEL_NO_RAMP};
    const uint32_t bad_ramps[]  = {0x20001U, STS_SPEED_NO_LIMIT};
    for (size_t i = 0U; i < 2U; i++) {
        use_move_bus(STS_MODE_POSITION);
        TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTargetSpeed(&len_servo, speeds[i], STS_DIR_CW));
        TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTargetAcceleration(&len_servo, ramps[i]));
        assert_motion_registers(0U, MOVE_OLD_GOAL, TON_OLD_PWM, STS_SPEED_DIRECTION_BIT, "CW");
        TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetTargetSpeed(&len_servo, speeds[i], STS_DIR_CCW));
        TEST_ASSERT_EQUAL_HEX16(0U, sim_get16(EXPECTED_REG_GOAL_SPEED));
        assert_packets("??s", "three writes");

        TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetTargetSpeed(&len_servo, bad_speeds[i], STS_DIR_CCW));
        TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, STS_SetTargetAcceleration(&len_servo, bad_ramps[i]));
        TEST_ASSERT_EQUAL_UINT32(3U, script.tx_count);
    }
}

/* ==========================================================================
 * SETTINGS
 * A servo uses a setting (0x05-0x27) at once. With its lock open it saves the setting too. The driver closes the lock
 * before it writes one; only STS_SaveSetting and STS_SetID open it, for a single write, and close it again.
 * ========================================================================== */

#define SET_REG8                    0x15U     /* P gain of the position loop */
#define SET_REG16                   0x09U     /* Minimum angle limit */
#define SET_VALUE8                  20U
#define SET_VALUE16                 0x0123U
#define SAVE_LIMIT_MS               500U      /* Required: longer than SIM_SAVE_MS, the longest save */
#define SAVE_PACKETS                7U        /* ToLvVcL */
#define SAVE_OPEN                   2U
#define SAVE_WRITE                  4U        /* The packet that the servo saves */
#define SAVE_CLOSE                  6U
#define ID_PACKETS                  13U       /* TnnLiIToLiIcL */
#define ID_CHANGE                   5U
#define ID_FOUND                    6U
#define ID_SAVE_WRITE               10U
#define SAVE_READS_PER_TICK         8000U

static sts_result_t set_8(sts_servo_t *s)             { return STS_Write8(s, SET_REG8, SET_VALUE8); }
static sts_result_t set_16(sts_servo_t *s)            { return STS_Write16(s, SET_REG16, SET_VALUE16); }
static sts_result_t set_mode(sts_servo_t *s)          { return STS_SetOperatingMode(s, STS_MODE_STEP); }
static sts_result_t set_8_verified(sts_servo_t *s)    { return STS_Write8Verified(s, SET_REG8, SET_VALUE8); }
static sts_result_t set_16_verified(sts_servo_t *s)   { return STS_Write16Verified(s, SET_REG16, SET_VALUE16); }
static sts_result_t set_mode_verified(sts_servo_t *s) { return STS_SetOperatingModeVerified(s, STS_MODE_STEP); }

typedef struct {
    const char  *name;
    sts_result_t (*call)(sts_servo_t *servo);
    uint8_t      reg;
    uint16_t     value;
    const char  *closed;   /* Packets if the lock is closed */
    const char  *open;     /* Packets if it is open */
} set_case_t;

#define SET_PLAIN_COUNT             3U
#define SET_SINGLE_COUNT            5U        /* All but the verified mode change, which starts again once after an error */
static const set_case_t sets[] = {
    { "Write8",                   set_8,             SET_REG8,                    SET_VALUE8,    "Lv",  "LcLv" },
    { "Write16",                  set_16,            SET_REG16,                   SET_VALUE16,   "Lv",  "LcLv" },
    { "SetOperatingMode",         set_mode,          EXPECTED_REG_OPERATION_MODE, STS_MODE_STEP, "Lv",  "LcLv" },
    { "Write8Verified",           set_8_verified,    SET_REG8,                    SET_VALUE8,    "LvV", "LcLvV" },
    { "Write16Verified",          set_16_verified,   SET_REG16,                   SET_VALUE16,   "LvV", "LcLvV" },
    { "SetOperatingModeVerified", set_mode_verified, EXPECTED_REG_OPERATION_MODE, STS_MODE_STEP, "LvM", "LcLvM" },
};
#define SET_COUNT                   (sizeof(sets) / sizeof(sets[0]))

/* All settings, in use or saved, are as at the start, except that the one at reg (one or two bytes) has the value. */
static void assert_settings(const uint8_t *settings, uint8_t reg, uint16_t value, const char *msg) {
    uint8_t expected[SIM_SETTINGS_LAST + 1U] = {0};
    expected[EXPECTED_REG_ID] = TEST_VALID_ID;
    expected[reg] = (uint8_t)(value & 0xFFU);
    if (value > 0xFFU) {
        expected[reg + 1U] = (uint8_t)(value >> 8U);
    }
    TEST_ASSERT_EQUAL_HEX8_ARRAY_MESSAGE(expected, settings, sizeof(expected), msg);
}

static void assert_no_setting_changed(const uint8_t *settings, const char *msg) {
    assert_settings(settings, EXPECTED_REG_ID, TEST_VALID_ID, msg);
}

/* The limit is long for packet long_one only, counted from 1; 0 = for none. */
static void assert_reply_limits(uint32_t long_one) {
    for (uint32_t i = 0U; i < script.tx_count; i++) {
        TEST_ASSERT_EQUAL_UINT32((i + 1U == long_one) ? SAVE_LIMIT_MS : EXPECTED_REPLY_TIMEOUT_MS, sim_limit_ms[i]);
    }
}

/* Every way to write a setting: it is in use and not saved, also if somebody has left the lock open. */
void test_STS_Setting_Is_Used_But_Not_Saved(void) {
    for (size_t i = 0U; i < 2U * SET_COUNT; i++) {
        const set_case_t *set = &sets[i / 2U];
        use_sim_bus(STS_MODE_POSITION);
        sim.reg[EXPECTED_REG_LOCK] = (uint8_t)(i % 2U);
        TEST_ASSERT_EQUAL_INT_MESSAGE(STS_OK, set->call(&len_servo), set->name);
        assert_packets((i % 2U == EXPECTED_LOCK_OPEN) ? set->open : set->closed, set->name);
        assert_reply_limits(0U);
        assert_settings(sim.reg, set->reg, set->value, set->name);
        assert_no_setting_changed(sim.saved, set->name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(EXPECTED_LOCK_CLOSED, sim.reg[EXPECTED_REG_LOCK], set->name);
    }
}

void test_STS_Setting_Null_Handle(void) {
    for (size_t i = 0U; i < SET_COUNT; i++) {
        TEST_ASSERT_EQUAL_INT_MESSAGE(STS_ERR_NULL_PTR, sets[i].call(NULL), sets[i].name);
    }
}

/* Where the settings end: 0x27 is the last one, and a 16-bit write that starts there still counts. */
void test_STS_Lock_Is_Read_Before_Settings_Only(void) {
    const struct { uint8_t reg; uint8_t bytes; uint32_t packets; } cases[] = {
        { EXPECTED_REG_ID + 1U, 1U, 2U }, { SIM_SETTINGS_LAST, 1U, 2U }, { SIM_SETTINGS_LAST, 2U, 2U },
        { SIM_SETTINGS_LAST + 1U, 1U, 1U }, { EXPECTED_REG_LOCK - 1U, 1U, 1U }, { EXPECTED_REG_LOCK - 2U, 2U, 1U },
    };
    for (size_t i = 0U; i < sizeof(cases) / sizeof(cases[0]); i++) {
        use_sim_bus(STS_MODE_POSITION);
        TEST_ASSERT_EQUAL_INT(STS_OK, (cases[i].bytes == 1U) ? STS_Write8(&len_servo, cases[i].reg, 0U)
                                                             : STS_Write16(&len_servo, cases[i].reg, 0U));
        TEST_ASSERT_EQUAL_UINT32(cases[i].packets, script.tx_count);
        TEST_ASSERT_EQUAL_HEX8(cases[i].reg, script.tx_log[cases[i].packets - 1U][VW_IDX_ADDRESS]);
    }
}

/* The lock cannot be read, or not be closed: the error is returned and the setting is not sent. If only the answer to the
 * closing write is missing, the read after it shows that the lock is closed. */
void test_STS_Setting_Not_Sent_Unless_The_Lock_Is_Closed(void) {
    for (uint32_t i = 0U; i < 8U * SET_COUNT * RT_CLASS_COUNT; i++) {
        const uint32_t    k       = (i / 8U) % SET_COUNT;
        const rt_class_t  c       = (rt_class_t)(i / (8U * SET_COUNT));
        const uint32_t    nr      = i % 4U;   /* 0: read, lock closed. 1 to 3: read, close and read again, lock open */
        const uint8_t     arrives = (uint8_t)((i / 4U) % 2U);
        const uint8_t     closed  = (nr == 2U && arrives != 0U) ? 1U : 0U;
        char msg[80];
        (void)snprintf(msg, sizeof(msg), "%s, %s, case %u, arrives %u", sets[k].name, rt_classes[c].name, (unsigned)nr, (unsigned)arrives);
        use_sim_bus(STS_MODE_POSITION);
        sim.reg[EXPECTED_REG_LOCK] = (nr == 0U) ? EXPECTED_LOCK_CLOSED : EXPECTED_LOCK_OPEN;
        sim_fail_at((nr == 0U) ? 1U : nr, c);
        sim.bad_arrives = arrives;

        sts_result_t res = sets[k].call(&len_servo);
        assert_no_setting_changed(sim.saved, msg);
        if (closed != 0U || k >= SET_SINGLE_COUNT) {
            TEST_ASSERT_EQUAL_INT_MESSAGE(STS_OK, res, msg);
            assert_settings(sim.reg, sets[k].reg, sets[k].value, msg);
        } else {
            TEST_ASSERT_EQUAL_INT_MESSAGE((nr == 2U) ? STS_ERR_VERIFY : rt_classes[c].code, res, msg);
            assert_packets((nr < 2U) ? "L" : "LcL", msg);
            assert_no_setting_changed(sim.reg, msg);
        }
    }
}

/* A flagged fault does not hide the lock: a wrong voltage limit, which raises one, can still be corrected. */
void test_STS_Setting_Written_When_Servo_Flags_Fault(void) {
    for (size_t i = 0U; i < SET_COUNT; i++) {
        use_sim_bus(STS_MODE_POSITION);
        sim.reg[EXPECTED_REG_LOCK] = EXPECTED_LOCK_OPEN;
        sim.status = STS_BIT_ERR_OVERHEAT;
        TEST_ASSERT_EQUAL_INT_MESSAGE(STS_ERR_HARDWARE, sets[i].call(&len_servo), sets[i].name);
        assert_packets(sets[i].open, sets[i].name);
        assert_settings(sim.reg, sets[i].reg, sets[i].value, sets[i].name);
        assert_no_setting_changed(sim.saved, sets[i].name);
    }
}

/* One attempt, as for every write, although reads are retried. */
void test_STS_Setting_Write_Not_Repeated(void) {
    for (uint32_t i = 0U; i < SET_PLAIN_COUNT * RT_CLASS_COUNT; i++) {
        const set_case_t *set = &sets[i % SET_PLAIN_COUNT];
        const rt_class_t  c   = (rt_class_t)(i / SET_PLAIN_COUNT);
        use_sim_bus(STS_MODE_POSITION);
        len_bus.bus.max_read_retries = LEN_RETRIES;
        sim_fail_at(2U, c);
        TEST_ASSERT_EQUAL_INT_MESSAGE(rt_classes[c].code, set->call(&len_servo), rt_classes[c].name);
        assert_packets(set->closed, rt_classes[c].name);
        assert_len_counters((len_counters_t){2U, 0U, 0U, 1U}, rt_classes[c].name);
    }
}

/* Nobody answers a broadcast, so the lock is closed every time, and the setting follows only if that was sent. */
void test_STS_Broadcast_Setting_Closes_The_Lock_First(void) {
    for (size_t i = 0U; i < SET_PLAIN_COUNT; i++) {
        sts_servo_t all = gap_servo(STS_ID_BROADCAST_SYNC);
        use_sim_bus(STS_MODE_POSITION);
        sim.reg[EXPECTED_REG_LOCK] = EXPECTED_LOCK_OPEN;
        TEST_ASSERT_EQUAL_INT_MESSAGE(STS_OK, sets[i].call(&all), sets[i].name);
        assert_packets_to("cv", "aa", sets[i].name);
        assert_settings(sim.reg, sets[i].reg, sets[i].value, sets[i].name);
        assert_no_setting_changed(sim.saved, sets[i].name);

        use_sim_bus(STS_MODE_POSITION);
        sim_fail_at(1U, RT_TX_FAIL);
        TEST_ASSERT_EQUAL_INT_MESSAGE(STS_ERR_TX_FAIL, sets[i].call(&all), sets[i].name);
        assert_packets_to("c", "a", sets[i].name);
    }
}

/* --- Saving --- */

static void assert_saved(uint32_t saves, const char *msg) {
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(saves, sim.saves, msg);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(EXPECTED_LOCK_CLOSED, sim.reg[EXPECTED_REG_LOCK], msg);
}

/* The lock is open for one write, and only that one may take long. */
void test_STS_SaveSetting_Opens_The_Lock_For_One_Write(void) {
    const struct { uint8_t reg; uint16_t value; const char *packets; } cases[] = {
        { SET_REG8, SET_VALUE8, "ToLvVcL" }, { SET_REG16, SET_VALUE16, "ToLvVcL" },
        { EXPECTED_REG_OPERATION_MODE, STS_MODE_STEP, "ToLvMcL" },
    };
    for (size_t i = 0U; i < 2U * (sizeof(cases) / sizeof(cases[0])); i++) {
        use_sim_bus(STS_MODE_POSITION);
        sim.reg[EXPECTED_REG_LOCK] = (uint8_t)(i % 2U);
        const uint32_t start = mock_clock.now;
        TEST_ASSERT_EQUAL_INT(STS_OK, STS_SaveSetting(&len_servo, cases[i / 2U].reg, cases[i / 2U].value));
        TEST_ASSERT_LESS_THAN_UINT32(SAVE_LIMIT_MS, mock_clock.now - start);
        assert_packets(cases[i / 2U].packets, "save");
        assert_reply_limits(SAVE_WRITE);
        assert_settings(sim.reg, cases[i / 2U].reg, cases[i / 2U].value, "in use");
        assert_settings(sim.saved, cases[i / 2U].reg, cases[i / 2U].value, "saved");
        assert_saved(1U, "saved once");
    }
}

/* Bytes of the setting at each address from 0x00 on, as in Feetech's register table. 0: the ID, the baud rate, what cannot
 * be written, and the second byte of a setting. 0x18 counts as one byte, because Feetech's tables differ there. */
void test_STS_SaveSetting_Knows_The_Size_Of_Each_Setting(void) {
    static const char sizes[] = "0000000" "11" "20" "20" "111" "20" "1111111111" "20" "1" "20" "1111111";
    TEST_ASSERT_EQUAL_UINT32(SIM_SETTINGS_LAST + 2U, sizeof(sizes));
    for (uint32_t reg = 0U; reg <= 0xFFU; reg++) {
        const uint32_t size = (reg <= SIM_SETTINGS_LAST) ? (uint32_t)(sizes[reg] - '0') : 0U;
        const uint32_t max  = (size == 2U) ? 0xFFFFU : 0xFFU;
        char msg[16];
        (void)snprintf(msg, sizeof(msg), "0x%02X", (unsigned)reg);
        use_sim_bus(STS_MODE_POSITION);
        TEST_ASSERT_EQUAL_INT_MESSAGE(STS_ERR_INVALID_PARAM, STS_SaveSetting(&len_servo, (uint8_t)reg, max + 1U), msg);
        if (size == 0U) {
            TEST_ASSERT_EQUAL_INT_MESSAGE(STS_ERR_INVALID_PARAM, STS_SaveSetting(&len_servo, (uint8_t)reg, 1U), msg);
        }
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0U, script.tx_count, msg);
        if (size != 0U) {
            TEST_ASSERT_EQUAL_INT_MESSAGE(STS_OK, STS_SaveSetting(&len_servo, (uint8_t)reg, max), msg);
            assert_settings(sim.saved, (uint8_t)reg, (uint16_t)max, msg);
            TEST_ASSERT_EQUAL_UINT16_MESSAGE(STS_IDX_INSTRUCTION + 3U + size, script.tx_log_len[SAVE_WRITE - 1U], msg);
        }
    }
}

typedef sts_result_t (*save_call_t)(sts_servo_t *servo, uint32_t value);
static sts_result_t save_8(sts_servo_t *s, uint32_t value)  { return STS_SaveSetting(s, SET_REG8, value); }
static sts_result_t save_16(sts_servo_t *s, uint32_t value) { return STS_SaveSetting(s, SET_REG16, value); }
static const save_call_t saves[] = { save_8, save_16, STS_SetID };
#define SAVE_CALLS                  (sizeof(saves) / sizeof(saves[0]))

/* The wide values hold a valid one in their low 8 or 16 bits. */
void test_STS_Save_Refuses_Wrong_Arguments(void) {
    const uint8_t  handles[] = { STS_ID_BROADCAST_SYNC, STS_ID_BROADCAST_ASYNC };
    const uint32_t wide[]    = { 0x10014U, 0xFFFF0014U };
    use_sim_bus(STS_MODE_POSITION);
    for (size_t i = 0U; i < SAVE_CALLS; i++) {
        TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, saves[i](NULL, VW_NEW_ID));
        for (size_t k = 0U; k < 2U; k++) {
            sts_servo_t all = gap_servo(handles[k]);
            TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, saves[i](&all, VW_NEW_ID));
            TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, saves[i](&len_servo, wide[k]));
        }
        sts_servo_t no_bus = gap_servo(TEST_VALID_ID);
        no_bus.bus = NULL;
        TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, saves[i](&no_bus, VW_NEW_ID));
    }
    TEST_ASSERT_EQUAL_INT(STS_ERR_INVALID_PARAM, save_8(&len_servo, 0x114U));
    TEST_ASSERT_EQUAL_INT(STS_ERR_NULL_PTR, STS_SaveSetting(NULL, STS_REG_ID, SET_VALUE8));   /* first of two errors */
    TEST_ASSERT_EQUAL_UINT32(0U, script.tx_count);
}

/* Nothing is written with torque on, with a fault flagged, or without a clock to time the save. */
void test_STS_Save_Refused_By_The_State_Of_The_Servo(void) {
    for (size_t i = 0U; i < SAVE_CALLS; i++) {
        use_sim_bus(STS_MODE_POSITION);
        sim.reg[EXPECTED_REG_TORQUE_ENABLE] = STS_TORQUE_ENABLE;
        TEST_ASSERT_EQUAL_INT(STS_ERR_TORQUE_ON, saves[i](&len_servo, VW_NEW_ID));
        assert_packets("T", "torque on");

        use_sim_bus(STS_MODE_POSITION);
        sim.status = STS_BIT_ERR_OVERHEAT;
        TEST_ASSERT_EQUAL_INT(STS_ERR_HARDWARE, saves[i](&len_servo, VW_NEW_ID));
        assert_packets("T", "fault flag");
    }
    use_sim_bus(STS_MODE_POSITION);
    len_bus.bus.get_tick_ms = NULL;
    TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, save_8(&len_servo, SET_VALUE8));
    assert_packets("T", "no clock");
}

/* Any packet fails in any way: the lock is closed again, STS_OK means saved, and the same call then succeeds. Only the save
 * itself needs its answer: a read is retried, and the lock is read back. */
void test_STS_SaveSetting_With_A_Failure_At_Any_Packet(void) {
    for (uint32_t i = 0U; i < 8U * SAVE_PACKETS * RT_CLASS_COUNT; i++) {
        const rt_class_t c     = (rt_class_t)((i / 8U) % RT_CLASS_COUNT);
        const uint8_t    reg   = ((i / 4U) % 2U == 0U) ? SET_REG8 : SET_REG16;
        const uint16_t   value = (reg == SET_REG8) ? SET_VALUE8 : SET_VALUE16;
        char msg[80];
        use_sim_bus(STS_MODE_POSITION);
        len_bus.bus.max_read_retries = (uint8_t)(i % 2U);
        sim_fail_at(1U + i / (8U * RT_CLASS_COUNT), c);
        sim.bad_arrives = (uint8_t)((i / 2U) % 2U);
        (void)snprintf(msg, sizeof(msg), "0x%02X, packet %u, %s, arrives %u, retries %u", (unsigned)reg, (unsigned)sim.bad_at,
                       rt_classes[c].name, (unsigned)sim.bad_arrives, (unsigned)(i % 2U));

        sts_result_t expected = (i % 2U != 0U || sim.bad_at >= SAVE_CLOSE) ? STS_OK : rt_classes[c].code;
        if (sim.bad_at == SAVE_OPEN) {
            expected = (sim.bad_arrives != 0U) ? STS_OK : STS_ERR_VERIFY;
        } else if (sim.bad_at == SAVE_WRITE) {
            expected = rt_classes[c].code;
        }
        sts_result_t res = STS_SaveSetting(&len_servo, reg, value);
        TEST_ASSERT_EQUAL_INT_MESSAGE(expected, res, msg);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(EXPECTED_LOCK_CLOSED, sim.reg[EXPECTED_REG_LOCK], msg);
        if (sim.bad_at == SAVE_WRITE) {
            TEST_ASSERT_GREATER_THAN_UINT32_MESSAGE(SAVE_LIMIT_MS, gap_tx_tick[SAVE_WRITE] - gap_tx_tick[SAVE_WRITE - 1U], msg);
        }
        if (res == STS_OK) {
            assert_settings(sim.saved, reg, value, msg);
        }
        sim.bad_at = 0U;
        TEST_ASSERT_EQUAL_INT_MESSAGE(STS_OK, STS_SaveSetting(&len_servo, reg, value), msg);
        assert_settings(sim.reg, reg, value, msg);
        assert_settings(sim.saved, reg, value, msg);
        assert_saved(1U, msg);
    }
}

/* An acknowledgement, perhaps a late one to something else, but the servo has not got the value. */
void test_STS_SaveSetting_Answer_Without_The_Value(void) {
    const struct { uint8_t reg; uint16_t value; } cases[] = {
        { SET_REG8, SET_VALUE8 }, { SET_REG16, SET_VALUE16 }, { SET_REG16, SET_VALUE16 & 0xFF00U },
    };
    for (size_t i = 0U; i < sizeof(cases) / sizeof(cases[0]); i++) {
        use_sim_bus(STS_MODE_POSITION);
        sim.bad_at = SAVE_WRITE;
        sim.bad    = (mock_step_t)VW_ACK;
        TEST_ASSERT_EQUAL_INT(STS_ERR_VERIFY, STS_SaveSetting(&len_servo, cases[i].reg, cases[i].value));
        assert_packets("ToLvVcL", "closed again");
        assert_saved(0U, "not saved");
    }
}

/* The fault comes up during the save: the servo has answered, so there is no long wait, and the value may be saved. */
void test_STS_SaveSetting_Fault_Flagged_During_The_Save(void) {
    use_sim_bus(STS_MODE_POSITION);
    sim.status = STS_BIT_ERR_VOLTAGE;
    sim.bad_at = 1U;
    sim.bad    = (mock_step_t)VW_RB8(0U, VW_TORQUE_OFF);
    const uint32_t start = mock_clock.now;
    TEST_ASSERT_EQUAL_INT(STS_ERR_HARDWARE, save_8(&len_servo, SET_VALUE8));
    TEST_ASSERT_LESS_THAN_UINT32(SAVE_LIMIT_MS, mock_clock.now - start);
    assert_packets("ToLvcL", "closed again");
    assert_saved(1U, "saved all the same");
}

/* A servo that answers no more, from any packet on: the call ends with an error, and the handle stays at the ID at which
 * the servo answered last. */
void test_STS_Save_Ends_When_The_Servo_Is_Gone(void) {
    for (size_t i = 0U; i < SAVE_CALLS; i++) {
        const uint32_t packets = (saves[i] == STS_SetID) ? ID_PACKETS : SAVE_PACKETS;
        for (uint32_t from = 1U; from <= packets; from++) {
            use_sim_bus(STS_MODE_POSITION);
            sim_fail_at(from, RT_LOST);
            sim.bad_more = UINT32_MAX;
            TEST_ASSERT_EQUAL_INT(STS_ERR_TIMEOUT, saves[i](&len_servo, VW_NEW_ID));
            TEST_ASSERT_EQUAL_UINT8((saves[i] == STS_SetID && from > ID_FOUND) ? VW_NEW_ID : TEST_VALID_ID, len_servo.id);
        }
    }
}

/* The lock is closed even if two closing writes in a row get lost. */
void test_STS_SaveSetting_Closes_The_Lock_At_The_Third_Try(void) {
    use_sim_bus(STS_MODE_POSITION);
    sim_fail_at(6U, RT_LOST);
    sim.bad_more = 2U;
    TEST_ASSERT_EQUAL_INT(STS_OK, save_8(&len_servo, SET_VALUE8));
    assert_packets("ToLvVcLcLcL", "third try");
    assert_saved(1U, "third try");
}

/* Shows each value for as many reads as the board makes in 1 ms, or more; use with the mock clock stopped. */
static uint32_t save_board_clock(void) {
    uint32_t now = mock_get_tick();
    if (mock_clock.reads % SAVE_READS_PER_TICK == 0U) {
        mock_clock.now++;
    }
    return now;
}

/* A servo that may still be saving is left alone for the whole time, however often the clock can be read meanwhile. */
void test_STS_Save_Failed_Wait_Is_As_Long_On_The_Board(void) {
    use_sim_bus(STS_MODE_POSITION);
    stop_clock();
    len_bus.bus.get_tick_ms = save_board_clock;
    sim_fail_at(SAVE_WRITE, RT_STAGE1_RX_FAIL);
    TEST_ASSERT_EQUAL_INT(STS_ERR_RX_FAIL, save_8(&len_servo, SET_VALUE8));
    assert_packets("ToLvcL", "closed again");
    TEST_ASSERT_EQUAL_UINT32(SAVE_LIMIT_MS + 1U, gap_tx_tick[SAVE_WRITE] - gap_tx_tick[SAVE_WRITE - 1U]);
}

/* The clock stops: the wait after a failed save ends all the same. After a goal the lock cannot even be opened. */
void test_STS_Save_Stopped_Clock(void) {
    use_sim_bus(STS_MODE_POSITION);
    stop_clock();
    sim_fail_at(SAVE_WRITE, RT_STAGE1_RX_FAIL);
    sim.bad_arrives = 1U;
    uint32_t reads = mock_clock.reads;
    TEST_ASSERT_EQUAL_INT(STS_ERR_RX_FAIL, save_8(&len_servo, SET_VALUE8));
    TEST_ASSERT_LESS_OR_EQUAL_UINT32(STS_CLOCK_MAX_POLLS + 1U, mock_clock.reads - reads);
    assert_packets("ToLvcL", "closed again");
    assert_saved(1U, "saved, but not acknowledged");

    use_sim_bus(STS_MODE_POSITION);
    stop_clock();
    TEST_ASSERT_EQUAL_INT(STS_OK, write_goal(&len_servo, GAP_POSITION));
    sim.reg[EXPECTED_REG_TORQUE_ENABLE] = STS_TORQUE_DISABLE;
    TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, save_8(&len_servo, SET_VALUE8));
    TEST_ASSERT_EQUAL_INT(STS_ERR_CLOCK, STS_SetID(&len_servo, VW_NEW_ID));
    assert_packets_to("?TTnnL", "000110", "no write but the goal");
    TEST_ASSERT_EQUAL_UINT8(TEST_VALID_ID, len_servo.id);
}

/* --- ID --- */

static void assert_id(uint8_t in_use, uint8_t saved, const char *msg) {
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(in_use, sim.reg[EXPECTED_REG_ID], msg);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(saved, sim.saved[EXPECTED_REG_ID], msg);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(in_use, len_servo.id, msg);
}

/* Free, changed, found at the new ID, and only then saved. A lock left open is closed before the change. */
void test_STS_SetID_Changes_Checks_Then_Saves(void) {
    use_sim_bus(STS_MODE_POSITION);
    len_servo.is_online = STS_ONLINE;
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetID(&len_servo, VW_NEW_ID));
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(STS_ONLINE, len_servo.is_online, "the pings at the free ID do not count");
    assert_packets_to("TnnLiIToLiIcL", "0110011111111", "lock closed");
    assert_reply_limits(ID_SAVE_WRITE);
    assert_id(VW_NEW_ID, VW_NEW_ID, "lock closed");
    assert_saved(1U, "lock closed");

    use_sim_bus(STS_MODE_POSITION);
    sim.reg[EXPECTED_REG_LOCK] = EXPECTED_LOCK_OPEN;
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetID(&len_servo, VW_NEW_ID));
    assert_packets_to("TnnLcLiIToLiIcL", "011000011111111", "lock open");
    assert_id(VW_NEW_ID, VW_NEW_ID, "lock open");
    assert_saved(1U, "lock open");
}

void test_STS_SetID_From_And_To_The_Lowest_And_Highest_ID(void) {
    const uint8_t ids[] = { TEST_MIN_ID, TEST_MAX_ID };
    for (size_t i = 0U; i < 2U; i++) {
        use_sim_bus(STS_MODE_POSITION);
        len_servo.id = sim.reg[EXPECTED_REG_ID] = sim.saved[EXPECTED_REG_ID] = ids[i];
        TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetID(&len_servo, ids[1U - i]));
        assert_id(ids[1U - i], ids[1U - i], "lowest and highest");
    }
}

/* The second call after an error: the servo has the new ID already, so it is saved and nothing else. */
void test_STS_SetID_Same_ID_Is_Only_Saved(void) {
    use_sim_bus(STS_MODE_POSITION);
    len_servo.id = sim.reg[EXPECTED_REG_ID] = VW_NEW_ID;
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetID(&len_servo, VW_NEW_ID));
    assert_packets_to("ToLiIcL", "1111111", "saved only");
    assert_id(VW_NEW_ID, VW_NEW_ID, "saved only");

    use_sim_bus(STS_MODE_POSITION);
    len_servo.id = sim.reg[EXPECTED_REG_ID] = VW_NEW_ID;
    sim.reg[EXPECTED_REG_TORQUE_ENABLE] = STS_TORQUE_ENABLE;
    TEST_ASSERT_EQUAL_INT(STS_ERR_TORQUE_ON, STS_SetID(&len_servo, VW_NEW_ID));
    assert_packets_to("T", "1", "not saved with torque on");
}

/* The servo has changed its ID, and the first two questions there get lost. */
void test_STS_SetID_Found_At_The_Third_Try(void) {
    use_sim_bus(STS_MODE_POSITION);
    sim_fail_at(6U, RT_LOST);
    sim.bad_more = 2U;
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetID(&len_servo, VW_NEW_ID));
    assert_packets_to("TnnLiIIIIIToLiIcL", "01100101011111111", "third try");
    assert_id(VW_NEW_ID, VW_NEW_ID, "third try");
}

/* A fault is flagged from the change on: the servo is found all the same. Its ID is saved by a call after the fault. */
void test_STS_SetID_Fault_Flagged_During_The_Change(void) {
    use_sim_bus(STS_MODE_POSITION);
    sim.status = STS_BIT_ERR_OVERHEAT;
    sim.bad_at = 1U;
    sim.bad    = (mock_step_t)VW_RB8(0U, VW_TORQUE_OFF);
    TEST_ASSERT_EQUAL_INT(STS_ERR_HARDWARE, STS_SetID(&len_servo, VW_NEW_ID));
    assert_id(VW_NEW_ID, TEST_VALID_ID, "changed, not saved");

    sim.status = STS_STATUS_OK;
    TEST_ASSERT_EQUAL_INT(STS_OK, STS_SetID(&len_servo, VW_NEW_ID));
    assert_id(VW_NEW_ID, VW_NEW_ID, "saved");
}

/* Somebody at the new ID, also if one answer is lost, or an answer that cannot be read: nothing is changed. */
void test_STS_SetID_Refused_If_The_New_ID_Answers(void) {
    for (uint32_t i = 0U; i < 2U * RT_CLASS_COUNT; i++) {
        const rt_class_t c     = (rt_class_t)(i / 2U);
        const uint8_t    taken = (uint8_t)(i % 2U);
        const uint8_t    lost  = (rt_classes[c].code == STS_ERR_TIMEOUT) ? 1U : 0U;
        use_sim_bus(STS_MODE_POSITION);
        sim.other_id = (taken != 0U) ? VW_NEW_ID : TEST_VALID_ID;
        sim_fail_at(2U, c);
        const uint8_t is_free = (taken == 0U && lost != 0U) ? 1U : 0U;
        TEST_ASSERT_EQUAL_INT_MESSAGE((is_free != 0U) ? STS_OK : STS_ERR_ID_IN_USE, STS_SetID(&len_servo, VW_NEW_ID), rt_classes[c].name);
        if (is_free == 0U) {
            assert_packets_to((lost != 0U) ? "Tnn" : "Tn", (lost != 0U) ? "011" : "01", rt_classes[c].name);
            assert_id(TEST_VALID_ID, TEST_VALID_ID, rt_classes[c].name);
        }
    }
    use_sim_bus(STS_MODE_POSITION);
    sim.other_id = VW_NEW_ID;
    sim.status   = STS_BIT_ERR_OVERHEAT;
    sim.bad_at   = 1U;   /* This servo has no fault, the one at the new ID has */
    sim.bad      = (mock_step_t)VW_RB8(0U, VW_TORQUE_OFF);
    TEST_ASSERT_EQUAL_INT(STS_ERR_ID_IN_USE, STS_SetID(&len_servo, VW_NEW_ID));
    assert_packets_to("Tn", "01", "a fault flag is an answer too");
}

/* Any packet fails in any way, and the servo's supply may fail at that packet: the handle always has the ID at which the servo
 * is, STS_OK means that the new one is saved, a closed lock is closed again, and the same call then succeeds. (The simulated
 * servo is back at once; a real one may have to be searched for, see STS_SetID.) */
void test_STS_SetID_With_A_Failure_At_Any_Packet(void) {
    for (uint32_t i = 0U; i < 16U * (ID_PACKETS + 4U) * RT_CLASS_COUNT; i++) {
        const rt_class_t c     = (rt_class_t)((i / 16U) % RT_CLASS_COUNT);
        const uint8_t  restart = (uint8_t)((i / 8U) % 2U);
        const uint8_t  lock    = (uint8_t)((i / 4U) % 2U);
        char msg[80];
        use_sim_bus(STS_MODE_POSITION);
        len_bus.bus.max_read_retries = (uint8_t)(i % 2U);
        sim.reg[EXPECTED_REG_LOCK]   = lock;
        sim_fail_at(1U + i / (16U * RT_CLASS_COUNT), c);
        sim.bad_arrives  = (uint8_t)((i / 2U) % 2U);
        sim.bad_restarts = restart;
        (void)snprintf(msg, sizeof(msg), "packet %u, %s, restart %u, arrives %u, retries %u, lock %u", (unsigned)sim.bad_at,
                       rt_classes[c].name, (unsigned)restart, (unsigned)sim.bad_arrives, (unsigned)(i % 2U), (unsigned)lock);

        sts_result_t res = STS_SetID(&len_servo, VW_NEW_ID);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(sim.reg[EXPECTED_REG_ID], len_servo.id, msg);
        if (sim.bad_at == ID_CHANGE && restart == 0U && lock == EXPECTED_LOCK_CLOSED && i % 2U == 0U) {
            TEST_ASSERT_EQUAL_INT_MESSAGE((sim.bad_arrives != 0U) ? STS_OK : STS_ERR_VERIFY, res, msg);
        }
        if (res == STS_OK || lock == EXPECTED_LOCK_CLOSED) {
            TEST_ASSERT_EQUAL_UINT8_MESSAGE(EXPECTED_LOCK_CLOSED, sim.reg[EXPECTED_REG_LOCK], msg);
        }
        if (res == STS_OK) {
            assert_id(VW_NEW_ID, VW_NEW_ID, msg);
        }
        sim.bad_at = 0U;
        TEST_ASSERT_EQUAL_INT_MESSAGE(STS_OK, STS_SetID(&len_servo, VW_NEW_ID), msg);
        assert_id(VW_NEW_ID, VW_NEW_ID, msg);
        assert_saved(1U, msg);
    }
}
