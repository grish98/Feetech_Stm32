/**
 ******************************************************************************
 * @file           : sts_servo_cmd.h
 * @brief          : STS Servo Command API
 * @author         : Grisham Balloo
 ******************************************************************************
 * @details
 * Declares the high-level command API for Feetech STS servo control.
 * Built on top of the service layer primitives, this header exposes
 * motion control, torque management, and status query functions.
 *
 * All commands require an initialised sts_servo_t handle. See sts_servo.h
 * for bus and servo initialisation.
 *
 * The engine never retries a write: the unverified Set functions and STS_SetID
 * send it once. If the command was sent and the call fails, the outcome is
 * unknown; argument errors send nothing. Read back where it matters. The verified
 * functions at the end of this header do the confirming: they read the register
 * back (STS_SetIDVerified pings the new ID instead), and the verified group
 * re-sends an absolute register once when the read-back differs or fails.
 * Get functions are retried up to bus->max_read_retries times, and so is the
 * mode read with which torque on and the position and step moves begin.
 *
 * A write waits up to 2 ms if it follows a goal, step, speed, acceleration or PWM
 * write to the same servo: goal, speed and acceleration writes were seen to be
 * dropped when another write followed at once. If the millisecond clock passed to
 * STS_Bus_Init has stopped, the waiting write is not sent and returns STS_ERR_CLOCK
 * after STS_CLOCK_MAX_POLLS clock reads. Only a torque enable of 0 is still sent
 * after that wait; a speed, PWM or torque limit of 0 is not.
 *
 * @attention
 * Copyright (c) 2026 Grisham Balloo. All rights reserved.
 ******************************************************************************
 */

#pragma once

#include "sts_protocol.h"
#include "sts_servo.h"

/** * @name Hardware Constraints
 * @brief Physical limits specific to the Feetech STS servo model (STS3215).
 * @{ 
 */

#define STS_MAX_POSITION      4095U  /**< Maximum valid encoder position (12-bit resolution) */
#define STS_MAX_SPEED         3073U  /**< Maximum velocity limit in steps per second */
#define STS_MAX_ACCELERATION  150U   /**< Maximum acceleration/deceleration ramp */
#define STS_MAX_PWM           1000U  /**< Maximum open-loop PWM value */
#define STS_MAX_STEP          32767U /**< Maximum relative steps */
#define STS_MAX_TORQUE        1000U  /**< Maximum dynamic torque limit */

/* For arguments only: the driver writes 0 for them, so compare a register that was read back with 0 (the goal
 * speed without bit 15, its direction). They differ, so that each is rejected in the other's place. */
#define STS_SPEED_NO_LIMIT    0x10000U /**< No speed limit in position and step mode; stops the wheel in speed mode */
#define STS_ACCEL_NO_RAMP     0x20000U /**< No ramp in position and step mode; in speed mode the servo still ramps */

#define EEPROM_UNLOCK         0U     /**< EEPROM write protection disabled */
#define EEPROM_LOCK           1U     /**< EEPROM write protection enabled */

/** @} */

/**
 * @brief Defines the rotational direction of the servo.
 * @note In standard Feetech configuration, CCW is the positive/forward direction.
 */
typedef enum {
    STS_DIR_CCW = 0U, /**< Counter-Clockwise */
    STS_DIR_CW  = 1U  /**< Clockwise */
} sts_direction_t;


/**
 * @brief Enables or disables motor torque output.
 * @param servo Pointer to an initialised servo handle.
 * @param enable 0 to disable (free spin) or 1 to enable torque. Any other value is rejected, compared as 32 bits.
 * @note In speed and PWM mode the goal stays in the servo through a torque off, so with enable 1 the driver reads
 *       the mode and writes 0 to that goal first: torque on does not start the motor. Send the speed or PWM after
 *       torque on, not before; a motor already turning in these modes stops, in speed mode not at once (see
 *       STS_SetTargetSpeed). In position and step mode no goal is written. See docs/design-decisions.md.
 * @note Enable 1 needs the servo's reply: a broadcast handle returns STS_ERR_INVALID_PARAM with nothing sent. If
 *       the mode cannot be read or is unknown (STS_ERR_MODE), if the 0 fails, or with STS_ERR_CLOCK, torque on
 *       is not sent. The servo is then as it was, or torque is on with the motor at rest, because the 0 turns
 *       torque on. STS_ERR_HARDWARE is no such failure: torque on was sent, and the servo flags a fault.
 * @note The target command of the active mode turns torque on by itself, in speed and PWM mode even with 0, so
 *       a 0 sent after torque off turns it on again.
 * @note Each write is sent once, never retried. If the command was sent and the call fails, the outcome is
 *       unknown; argument errors send nothing. Read-back advice: see the file header.
 * @return sts_result_t STS_OK on success, or specific error code.
 */
sts_result_t STS_SetTorqueEnable(sts_servo_t *servo, uint32_t enable);

/**
 * @brief Sets the operating mode of the servo.
 * @param servo Pointer to an initialised servo handle.
 * @param mode An sts_operating_mode_t value (Position, Speed, PWM, Step), compared as 32 bits; any other
 *             value is rejected.
 * @note One attempt, never retried. If the command was sent and the call fails, the outcome is unknown;
 *       argument errors send nothing. Read-back advice: see the file header.
 * @note The driver keeps no record of the mode. STS_SetTargetPosition and STS_SetTargetStep read it from the
 *       servo before they move it. STS_SetTargetSpeed and STS_SetTargetPWM do not: call the one that fits the mode.
 * @note A change to another mode makes the servo clear goal speed and acceleration. STS_SetTargetPosition and
 *       STS_SetTargetStep bring their own; a goal written alone then has no speed limit and no ramp. In speed
 *       mode a goal speed starts the wheel, even if torque was off.
 * @note Selecting the same mode again keeps both.
 * @note A change of mode can release the axis: from step to position mode the servo turned torque off by itself
 *       (3 of 3; other changes with torque on were not checked). Support a load and turn torque off before it.
 * @note For STS_MODE_PWM the goal PWM (0x2C) is written to 0 first, so a value left there cannot start the
 *       motor at the next torque on. Selecting PWM mode again stops a running motor, and turns torque on if it
 *       was off. If the write of the 0 fails, its error is returned and the mode is not written.
 *       STS_ERR_HARDWARE is not such a failure: the mode is still written, and its result is returned. A
 *       broadcast handle gets no replies, so a servo that missed the clear goes unnoticed. If the millisecond
 *       clock has stopped, STS_ERR_CLOCK means the mode is not written, but the 0 may have been.
 * @return sts_result_t STS_OK on success, or specific error code.
 */
sts_result_t STS_SetOperatingMode(sts_servo_t *servo, uint32_t mode);

/**
 * @brief Moves the servo to an absolute position, with a speed limit and a ramp of its own.
 * @param servo Pointer to an initialised servo handle.
 * @param position 0 to STS_MAX_POSITION, compared as 32 bits.
 * @param speed_limit 1 to STS_MAX_SPEED in steps per second, or STS_SPEED_NO_LIMIT, compared as 32 bits.
 * @param acceleration The ramp: 1 to STS_MAX_ACCELERATION, or STS_ACCEL_NO_RAMP, compared as 32 bits.
 * @note A speed limit or ramp of 0 is rejected: one left out by mistake must not become a move at full speed.
 * @note Servo must be in Position Mode (Mode 0). The driver reads the mode first. In another mode it returns
 *       STS_ERR_MODE, and if the read fails, the error of the read; the servo then gets no write. A broadcast
 *       handle returns STS_ERR_INVALID_PARAM with nothing sent.
 * @note Goal, limit and ramp go out in one write, so the servo gets all of them or none. They replace the
 *       values from before and stay until the next move or change of mode. The goal time becomes 0. Turns
 *       torque on if it is off.
 * @note May be called while the servo still moves: another goal or another limit counts at once (tried one at a
 *       time). Before it turns back, the servo slows down with the ramp. A lower limit brakes much harder than the
 *       ramp. Keep the ramp the same: another one was not tried in mid-move.
 * @note For a fast stream of goals, STS_Write16(servo, STS_REG_GOAL_POSITION, position) sends the goal alone. It
 *       checks neither the mode nor the position: compare the position with 0 and STS_MAX_POSITION yourself. It
 *       moves with the limit and ramp the servo holds, and after a loss of power there are none. When to send
 *       the full call in between: see docs/design-decisions.md.
 * @note The mode read is retried like any read; the move is sent once, never retried. If it was sent and the call
 *       fails, the outcome is unknown; argument errors send nothing. Read-back advice: see the file header.
 * @return sts_result_t STS_OK on success, or specific error code.
 */
sts_result_t STS_SetTargetPosition(sts_servo_t *servo, uint32_t position, uint32_t speed_limit, uint32_t acceleration);

/**
 * @brief Reads the current actual position from the servo.
 * @note In Step Mode (Mode 3) it is not a place but the steps still to go, about 0 at rest, with bit 15 as direction.
 *       After a change to position mode wait a few milliseconds: the register took up to 0.9 ms to show the place.
 * @param servo Pointer to an initialised servo handle.
 * @param[out] position_out Pointer to store the 16-bit position.
 * @return sts_result_t STS_OK on success, or specific error code.
 */
sts_result_t STS_GetPresentPosition(sts_servo_t *servo, uint16_t *position_out);

/**
 * @brief Reads the current rotational speed of the servo.
 * @param servo Pointer to an initialised servo handle.
 * @param[out] speed_out Pointer to store the 16-bit speed value.
 * @return sts_result_t STS_OK on success, or specific error code.
 */
sts_result_t STS_GetPresentSpeed(sts_servo_t *servo, int16_t *speed_out);

/**
 * @brief Sets the target speed and direction of the servo.
 * @note In Mode 1 (Speed) it turns the wheel, and turns torque on if it is off, even with 0. In Mode 0
 *       (Position) and 3 (Step) it is a speed limit, but only until the next STS_SetTargetPosition or
 *       STS_SetTargetStep, which bring their own. To move slower, give the lower limit with the move.
 * @param servo Pointer to an initialized servo handle.
 * @param speed The target speed magnitude (0 to STS_MAX_SPEED, or STS_SPEED_NO_LIMIT), compared as 32 bits.
 *              0 and STS_SPEED_NO_LIMIT do the same, which is not "slowest": in position mode they remove the
 *              speed limit, with either direction, and in step mode too; in speed mode they stop the wheel, but
 *              not at once. Stop with STS_DIR_CCW: a stop with STS_DIR_CW was not tried. See
 *              docs/design-decisions.md.
 * @param dir The desired rotation direction (STS_DIR_CCW or STS_DIR_CW), compared as 32 bits; any other
 *            value is rejected.
 * @note One attempt, never retried. If the command was sent and the call fails, the outcome is unknown;
 *       argument errors send nothing. Read-back advice: see the file header.
 * @return sts_result_t STS_OK on success, or speciifc error code.
 */
sts_result_t STS_SetTargetSpeed(sts_servo_t *servo, uint32_t speed, uint32_t dir);

/**
 * @brief Sets the acceleration profile for servo movements.
 * @param servo Pointer to an initialized servo handle.
 * @param acceleration The acceleration rate (0 to STS_MAX_ACCELERATION, or STS_ACCEL_NO_RAMP), compared as
 *                     32 bits. 0 and STS_ACCEL_NO_RAMP do the same, which is not "gentlest": in position mode
 *                     they remove the ramp; in speed mode the servo still ramps. See docs/design-decisions.md.
 * @note In Mode 0 (Position) and 3 (Step) it lasts only until the next STS_SetTargetPosition or
 *       STS_SetTargetStep, which bring their own.
 * @note One attempt, never retried. If the command was sent and the call fails, the outcome is unknown;
 *       argument errors send nothing. Read-back advice: see the file header.
 * @return sts_result_t STS_OK on success, or specific error code.
 */
sts_result_t STS_SetTargetAcceleration(sts_servo_t *servo, uint32_t acceleration);

/**
 * @brief Moves the servo by a number of steps, with a speed limit and a ramp of its own.
 * @note Servo must be in Step Mode (Mode 3). Speed limit, ramp, mode check, the single write and torque: as for
 *       STS_SetTargetPosition.
 * @note A step sent while the servo still moves is added to what is left of the one before (tried in the same
 *       direction and with the same limit only).
 * @param servo Pointer to an initialized servo handle.
 * @param steps Number of relative steps to execute (0 to STS_MAX_STEP), compared as 32 bits.
 * @param dir The direction of rotation (STS_DIR_CW or STS_DIR_CCW), compared as 32 bits; any other value
 *            is rejected.
 * @param speed_limit 1 to STS_MAX_SPEED in steps per second, or STS_SPEED_NO_LIMIT, compared as 32 bits.
 * @param acceleration The ramp: 1 to STS_MAX_ACCELERATION, or STS_ACCEL_NO_RAMP, compared as 32 bits.
 * @note The mode read is retried like any read; the step is sent once, never retried. After STS_ERR_MODE,
 *       STS_ERR_CLOCK and argument errors the servo got no step. After STS_ERR_HARDWARE it got it and flags a
 *       fault. After any other error it may have got it: do not simply repeat the call, or it may move twice.
 *       How to find out: see docs/design-decisions.md.
 * @return sts_result_t STS_OK on success, or specific error code.
 */
sts_result_t STS_SetTargetStep(sts_servo_t *servo, uint32_t steps, uint32_t dir, uint32_t speed_limit, uint32_t acceleration);

/**
 * @brief Sets the open-loop PWM duty cycle (effort) applied to motor coils.
 * @note Servo must be in PWM Mode (Mode 2). Turns torque on if it is off, even with 0.
 * @param servo Pointer to an initialized servo handle.
 * @param pwm Raw PWM effort value (0 to STS_MAX_PWM), compared as 32 bits.
 * @param dir The direction to apply force (STS_DIR_CW or STS_DIR_CCW), compared as 32 bits; any other
 *            value is rejected.
 * @note One attempt, never retried. If the command was sent and the call fails, the outcome is unknown;
 *       argument errors send nothing. Read-back advice: see the file header.
 * @return sts_result_t STS_OK on success, or specific error code.
 */
sts_result_t STS_SetTargetPWM(sts_servo_t *servo, uint32_t pwm, uint32_t dir);

/**
 * @brief Sets the dynamic (RAM) maximum torque limit.
 * @note Safe for continuous dynamic updates. Reverts to EEPROM default on power cycle.
 * @param servo Pointer to an initialized servo handle.
 * @param limit Max torque value (0 to STS_MAX_TORQUE), compared as 32 bits. 0 disables torque.
 * @note One attempt, never retried. If the command was sent and the call fails, the outcome is unknown;
 *       argument errors send nothing. Read-back advice: see the file header.
 * @return sts_result_t STS_OK on success, or specifc error code.
 */
sts_result_t STS_SetTorqueLimit(sts_servo_t *servo, uint32_t limit);

/**
 * @brief Reads the current physical load/effort of the motor.
 * @param servo Pointer to an initialized servo handle.
 * @param[out] load_out Pointer to store the signed load value.
 * @return sts_result_t STS_OK on success, or specific error code.
 */
sts_result_t STS_GetPresentLoad(sts_servo_t *servo, int16_t *load_out);

/**
 * @brief Reads the current input voltage at the servo's power terminals.
 * @param servo Pointer to an initialized servo handle.
 * @param[out] voltage_out Pointer to store the voltage (in 0.1V units, e.g., 120 = 12.0V).
 * @return sts_result_t STS_OK on success, or speciifc error code.
 */
sts_result_t STS_GetPresentVoltage(sts_servo_t *servo, uint8_t *voltage_out);

/**
 * @brief Reads the internal temperature of the servo's MCU/Motor driver.
 * @param servo Pointer to an initialized servo handle.
 * @param[out] temp_out Pointer to store the temperature in degrees Celsius.
 * @return sts_result_t STS_OK on success, or specific error code.
 */
sts_result_t STS_GetPresentTemperature(sts_servo_t *servo, uint8_t *temp_out);

/**
 * @brief Reads the moving status flag to determine if the motor is currently in motion.
 * @param servo Pointer to an initialized servo handle.
 * @param[out] status_out Pointer to store the moving flag (1: Moving, 0: Target reached).
 * @return sts_result_t STS_OK on success, or speciifc error code.
 */
sts_result_t STS_GetMovingStatus(sts_servo_t *servo, uint8_t *status_out);

/**
 * @brief Toggles the EEPROM write protection.
 * @note Unlock (0) before changing a setting that has to survive a power-up (registers below 0x28), with the
 *       motor at rest. After the write wait 50 ms, read the value back, then lock again (1).
 * @note Writes register 0x33. On the tested servo 0x37 is the lock, and what a write to 0x33 does was not tried:
 *       see docs/design-decisions.md.
 * @param servo Pointer to an initialized servo handle.
 * @param lock EEPROM_UNLOCK (zero) to unprotect; any other 32-bit value protects, as EEPROM_LOCK does.
 * @note One attempt, never retried. If the command was sent and the call fails, the outcome is unknown;
 *       argument errors send nothing. Read-back advice: see the file header.
 * @return sts_result_t STS_OK on success, or specific error code.
 */
sts_result_t STS_SetEEPROMLock(sts_servo_t *servo, uint32_t lock);

/**
 * @brief Assigns a new permanent ID to the servo.
 * @note EEPROM must be unlocked prior to calling. Changes take effect immediately.
 * @warning The ID is stored in the servo's EEPROM, which wears out: never call this in a loop.
 * @param servo Pointer to an initialized servo handle.
 * @param new_id The new ID (0 to 253), compared as 32 bits.
 * @note One attempt, never retried. If the command was sent and the call fails, the outcome is unknown;
 *       argument errors send nothing. Read-back advice: see the file header.
 * @note servo->id becomes new_id only on STS_OK. The servo acknowledges from its old ID, then answers only
 *       at the new one. After any other result servo->id is unchanged, even if the change happened: then
 *       no call with this handle reaches the servo, not even torque off. To find out, wait 50 ms, then use
 *       STS_SetIDVerified or ping both IDs: sooner, a ping of the old ID can get the late answer to the write.
 * @return sts_result_t STS_OK on success; STS_ERR_INVALID_PARAM, with nothing sent, for new_id 254 or above
 *         or a broadcast handle (a broadcast ID write would renumber every servo on the bus).
 */
sts_result_t STS_SetID(sts_servo_t *servo, uint32_t new_id);

/**
 * @name Verified writes
 * Write, then read the register back. Torque enable, mode and torque limit are absolute, so a mismatch or a
 * failed read-back is followed by one re-send and one more read-back. Results: STS_OK confirmed;
 * STS_ERR_HARDWARE confirmed, but the servo flags a fault in its status byte (no re-send);
 * STS_ERR_VERIFY not confirmed; STS_ERR_MODE torque on not sent, unknown mode; otherwise the failing
 * read-back's code, an argument error (nothing sent, no re-send) or STS_ERR_CLOCK (register not written, no
 * re-send). A lost acknowledgement still counts in
 * hard_failures when the read-back confirms the write.
 * The read-back follows the write at once. With the EEPROM unlocked a servo can stay silent while it saves the
 * value, about 39 ms for one setting measured. The result can then be an error although the value was taken:
 * wait 50 ms, then read it back. For an ID, ping the new one and, if it answers, set servo->id to it. Lock the
 * EEPROM after that. See docs/design-decisions.md.
 * @{
 */

/** @brief STS_SetTorqueEnable, confirmed by reading 0x28 back; re-sent once if needed. With enable 1 in speed or
 *         PWM mode the 0 in the goal is confirmed first; if it is not, torque on is not sent. The second try
 *         starts with the mode again. After STS_ERR_CLOCK the 0 may have been written. */
sts_result_t STS_SetTorqueEnableVerified(sts_servo_t *servo, uint32_t enable);

/** @brief STS_SetOperatingMode, confirmed by reading 0x21 back; re-sent once if needed. For STS_MODE_PWM the
 *         0 in 0x2C is confirmed the same way first; if it is not, that error is returned and the mode is not
 *         written. After STS_ERR_CLOCK the 0 may have been written, as for STS_SetOperatingMode. */
sts_result_t STS_SetOperatingModeVerified(sts_servo_t *servo, uint32_t mode);

/** @brief STS_SetTorqueLimit, confirmed by reading 0x30 back; re-sent once if needed. */
sts_result_t STS_SetTorqueLimitVerified(sts_servo_t *servo, uint32_t limit);

/**
 * @brief STS_SetID, confirmed by a ping at new_id; never re-sent.
 * @note  EEPROM unlock and lock stay with the caller, as for STS_SetID. A ping returning STS_OK or
 *        STS_ERR_HARDWARE confirms the change and servo->id becomes new_id. new_id must be free on the bus:
 *        another servo already at new_id would answer the ping and confirm a change that did not happen.
 * @return STS_OK confirmed; STS_ERR_VERIFY not confirmed (servo->id unchanged); STS_ERR_INVALID_PARAM for
 *         new_id 254 or above or a broadcast handle, STS_ERR_NULL_PTR for NULL, STS_ERR_CLOCK for a stopped
 *         clock, with nothing sent.
 */
sts_result_t STS_SetIDVerified(sts_servo_t *servo, uint32_t new_id);

/** @} */