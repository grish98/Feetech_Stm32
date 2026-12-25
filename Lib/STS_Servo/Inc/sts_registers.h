/**
 ******************************************************************************
 * @file           : sts_registers.h
 * @brief          : Feetech STS Series Register Map and Instruction Set
 * @author         : Grisham Balloo

 ******************************************************************************
 * @details
 * This header defines the internal memory map and command set for the 
 * Feetech STS-series smart servos. 
 * * The register map is divided into two primary sections:
 * 1. EPROM (0x05 - 0x27): Settings. A write is used at once and lasts until the
 * next power-up; STS_SaveSetting and STS_SetID save a value permanently.
 * 2. RAM (0x28 - 0x42): Volatile control and feedback registers updated 
 * in real-time. Changes are lost upon power-off.
 * * Data Types:
 * - 1-Byte registers: Standard uint8_t access.
 * - 2-Byte registers: Little-endian (Low byte first).
 * * @attention
 * Copyright (c) 2026 Grisham Balloo. All rights reserved.
 ******************************************************************************
 */

#pragma once

/** * @name Protocol Special IDs
 * @{ 
 */
#define STS_ID_BROADCAST_SYNC   0xFEU /**< 254: Broadcast to all servos (Execute immediately) */
#define STS_ID_BROADCAST_ASYNC  0xFFU /**< 255: Broadcast to all servos (Wait for ACTION instruction) */
/** @} */

/** * @name Protocol Instructions
 * @{ 
 */
#define STS_INST_PING       0x01 /**< Check servo online status */
#define STS_INST_READ       0x02 /**< Read data from register */
#define STS_INST_WRITE      0x03 /**< Write data to register */
#define STS_INST_REGWRITE   0x04 /**< Buffer write data for Action command */
#define STS_INST_ACTION     0x05 /**< Trigger buffered RegWrite commands */
#define STS_INST_RESET      0x06 /**< Factory reset EPROM parameters */
#define STS_INST_SYNCREAD   0x82 /**< Read from multiple servos simultaneously */
#define STS_INST_SYNCWRITE  0x83 /**< Write to multiple servos simultaneously */
/** @} */

/** * @name EPROM Registers 
 * @note STS_Write8 and STS_Write16 use a value until the next power-up. STS_SaveSetting saves one permanently.
 * @{ 
 */
#define STS_REG_ID              0x05 /**< Servo ID (0-253). Written only by STS_SetID; other writes are refused */
#define STS_REG_BAUDRATE        0x06 /**< Communication speed selector */
#define STS_REG_RETURN_DELAY    0x07 /**< Reserved in Feetech's current table; before, answer delay in 2 us units */
#define STS_REG_RESPONSE_LEVEL  0x08 /**< Which commands are answered. The tested servo has 1 and acknowledges writes too; leave it, the driver needs the answers */
#define STS_REG_MIN_ANGLE_LIMIT 0x09 /**< CW angle limit (2 bytes) */
#define STS_REG_MAX_ANGLE_LIMIT 0x0B /**< CCW angle limit (2 bytes) */
#define STS_REG_MAX_TEMP_LIMIT  0x0D /**< Max temperature threshold (°C) */
#define STS_REG_MAX_VOLT_LIMIT  0x0E /**< Max voltage threshold (0.1V units) */
#define STS_REG_MIN_VOLT_LIMIT  0x0F /**< Min voltage threshold (0.1V units) */
#define STS_REG_MAX_TORQUE_LIMIT 0x10 /**< Max output torque (2 bytes). By Feetech's table it counts from the next power-up on; STS_SetTorqueLimit sets the limit in use */
#define STS_REG_P_GAIN          0x15 /**< Proportional gain for PID */
#define STS_REG_D_GAIN          0x16 /**< Differential gain for PID */
#define STS_REG_I_GAIN          0x17 /**< Integral gain for PID */
#define STS_REG_PROTECT_CURRENT 0x1C /**< Protection current (2 bytes) */
#define STS_REG_OFF_OFFSET      0x1F /**< Center position correction (2 bytes) */
#define STS_REG_OPERATION_MODE  0x21 /**< 0: Position, 1: Speed, 2: PWM, 3: Step */
#define STS_REG_SETTINGS_LAST   0x27 /**< Last register of the settings. From 0x28 on nothing is saved, except with 128 in torque enable */
/** @} */

/** * @name RAM Registers 
 * @{ 
 */
#define STS_REG_TORQUE_ENABLE   0x28 /**< 1: Torque On, 0: Free move. By Feetech's table 128 makes the present position 2048 and saves that (not tried; torque off first, see docs/design-decisions.md) */
#define STS_REG_ACCELERATION    0x29 /**< Acceleration/deceleration ramp */
#define STS_REG_GOAL_POSITION   0x2A /**< Target position (2 bytes, 0-4095) */
#define STS_REG_GOAL_TIME       0x2C /**< Target movement duration (2 bytes) */
#define STS_REG_GOAL_PWM        0x2C /**< PWM mode only: goal PWM (2 bytes); same address as STS_REG_GOAL_TIME */
#define STS_REG_GOAL_SPEED      0x2E /**< Target movement speed (2 bytes) */
#define STS_REG_MOTION_FIRST    0x29 /**< First motion register; the driver keeps a gap after a write to one */
#define STS_REG_MOTION_LAST     0x2F /**< Last motion register: the high byte of the goal speed */
#define STS_REG_SETTINGS_LOCK   0x37 /**< STS_LOCK_OPEN or STS_LOCK_CLOSED. Written only by the driver; other writes are refused */
/** @} */

/** * @name Feedback Registers 
 * @{ 
 */
#define STS_REG_PRESENT_POSITION 0x38 /**< Current encoder position (2 bytes) */
#define STS_REG_PRESENT_SPEED    0x3A /**< Current speed (2 bytes, see STS_GetPresentSpeed, bit 15 is the direction) */
#define STS_REG_PRESENT_LOAD     0x3C /**< Current motor load (2 bytes) */
#define STS_REG_PRESENT_VOLTAGE  0x3E /**< Current input voltage (0.1V units) */
#define STS_REG_PRESENT_TEMP     0x3F /**< Internal temperature (°C) */
#define STS_REG_ASYNC_WRITE_FLAG 0x40 /**< Status of buffered RegWrite */
#define STS_REG_STATUS_ERROR     0x41 /**< The faults that the servo flags, as STS_BIT_ERR_ bits */
#define STS_REG_MOVING_FLAG      0x42 /**< 1: Moving, 0: At rest, not always at the goal */
#define STS_REG_TORQUE_LIMIT    0x30 /**< Dynamic output torque limit (2 bytes, 0-1000) */
/** @} */

/** * @name Hardware Error Bitmasks (Address 0x41)
 * @brief The status byte of every reply has them too; STS_ERR_HARDWARE means that it is not 0.
 * @{ 
 */
 #define STS_STATUS_OK        0x00U /**< No hardware errors */
#define STS_BIT_ERR_VOLTAGE      (1 << 0) /**< Voltage outside safety limits */
#define STS_BIT_ERR_ANGLE_SENSOR (1 << 1) /**< Angle sensor fault: do not rely on position and speed */
#define STS_BIT_ERR_OVERHEAT     (1 << 2) /**< Over-temperature detected */
#define STS_BIT_ERR_OVERCURRENT  (1 << 3) /**< Motor current too high */
#define STS_BIT_ERR_OVERLOAD     (1 << 5) /**< Load too high for too long, a stall for example */
/** @} */

/** * @name Common State Values 
 * @{ 
 */
#define STS_TORQUE_DISABLE  0x00U /**< Disable motor torque (free spin) */
#define STS_TORQUE_ENABLE   0x01U /**< Enable motor torque (written directly, speed and PWM mode run with the goal still set) */
#define STS_LOCK_OPEN       0x00U /**< The servo saves every setting that is written */
#define STS_LOCK_CLOSED     0x01U /**< A setting that is written lasts until the next power-up */
/** @} */


/** * @name Speed Register Bitmasks (Addresses 0x2E and 0x3A)
 * @brief Masks for parsing target and present speed registers.
 * @{ 
 */
#define STS_SPEED_DIRECTION_BIT   0x8000U  /**< Bit 15: 0 = CCW (Positive), 1 = CW (Negative) */
#define STS_SPEED_MAGNITUDE_MASK  0x7FFFU  /**< Bits 0-14: Raw speed magnitude value */
/** @} */


/** @brief PWM register direction (address 0x2C). Bit 10: 1 = CCW (Positive), 0 = CW (Negative); the reverse of
 *         STS_SPEED_DIRECTION_BIT. */
#define STS_PWM_DIRECTION_BIT     0x0400U

/** * @name Load Register Bitmasks (Address 0x3C)
 * @brief Masks for parsing present load telemetry.
 * @{
 */
#define STS_LOAD_DIRECTION_BIT    0x0400U  /**< Bit 10: 0 = CW (Negative), 1 = CCW (Positive) */
#define STS_LOAD_MAGNITUDE_MASK   0x03FF   /**< Bits 0-9: Raw load magnitude value */
/** @} */

/**
 * @brief Defines the active internal control algorithm (Operating Mode).
 * Changing the operating mode fundamentally alters how the servo responds 
 * to target commands. It rewires the internal control loop .
 */
typedef enum {
    STS_MODE_POSITION = 0U, /**< Absolute position control via PID. Every move brings its own speed limit and ramp. */
    STS_MODE_SPEED    = 1U, /**< Continuous rotation velocity control. Position and step moves return STS_ERR_MODE. */
    STS_MODE_PWM      = 2U, /**< Open-loop voltage control. PID is disabled; servo acts as a standard DC motor. */
    STS_MODE_STEP     = 3U  /**< Relative position control. Moves a specified number of steps from where the servo rests. */
} sts_operating_mode_t;
