/**
 ******************************************************************************
 * @file           : test_sts_servo.h
 * @brief          : Unit test declarations for the STS Service Layer
 * @author         : Grisham Balloo
 ******************************************************************************
 * @details
 * Declares all unit test cases for the STS Service Layer, covering bus and
 * servo initialisation, read/write primitives, the command engine, and ping.
 *
 * @attention
 * Copyright (c) 2026 Grisham Balloo. All rights reserved.
 ******************************************************************************
 */
#pragma once
#include "sts_servo.h"

/* --- Bus Initialisation, Trasmit and Receive Tests --- */
void test_STS_Bus_Init_Success(void);
void test_init_fails_with_null_bus(void);
void test_STS_Bus_Init_Null_TX(void);
void test_STS_Bus_Init_Null_RX(void);
void test_STS_Bus_Null_TX(void);
void test_STS_Bus_NULL_RX(void);
void test_STS_Bus_TX_Null_Bus(void);
void test_STS_Bus_RX_Null_Bus(void);
void test_STS_Bus_Init_Null_Port(void);
void test_STS_Bus_Transmit_Null_Port(void);
void test_STS_Bus_Init_Overwrites_Invalid(void);
void test_STS_Bus_Reinitialisation(void);
void test_STS_Bus_Transmit_Routes_To_HAL(void);
void test_STS_Bus_Receive_Pulls_From_HAL(void);
void test_STS_Bus_Tx_Valid_Payload(void);
void test_STS_Bus_Rx_Valid_Payload(void);
void test_Bus_Tx_Fail(void);
void test_STS_Bus_Rx_Hal_Timeout(void);
void test_STS_Bus_Rx_Partial(void);
void test_STS_Bus_Transmit_Zero_Length_NoOp(void);
void test_STS_Bus_Receive_Zero_Length_NoOp(void);
void test_STS_Bus_Transmit_Null_Function_Pointer_Guarded(void);

/* --- Servo Initialisation Tests --- */
void test_STS_Servo_Init_Success(void);
void test_STS_Servo_Init_Null_Servo(void);
void test_STS_Servo_Init_Null_Bus(void);
void test_STS_Servo_Init_Rejects_Bus_Without_Transmit_Or_Receive(void);
void test_STS_Servo_Init_BroadcastSync_ID_Rejected(void);
void test_STS_Servo_Init_BroadcastAsync_ID_Rejected(void);
void test_STS_Servo_Init_MinID_Accepted(void);
void test_STS_Servo_Init_MaxID_Accepted(void);
void test_STS_Servo_Init_Clears_Handle_State(void);
void test_STS_Servo_Init_Atomic_Failure(void);
void test_STS_Servo_Init_Rejects_Id_Wider_Than_8_Bits(void);
void test_STS_Servo_Init_Reset_Online_Status(void);
void test_STS_Servo_Init_Multi_Bus_Link(void);

/* --- Servo Read/Write Tests --- */
void test_STS_Write8_Success(void);
void test_STS_Read8_Success(void);
void test_STS_Write16_Success(void);
void test_STS_Read16_Success(void);

/*--- STS Command Engine Tests ---*/
void test_STS_Write8_Rejects_Null_Servo(void);
void test_STS_Write16_Rejects_Null_Servo(void);
void test_STS_Read8_Rejects_Null_Servo(void);
void test_STS_Read16_Rejects_Null_Servo(void);
void test_STS_Read8_Rejects_Null_Out_Pointer(void);
void test_STS_Read16_Rejects_Null_Out_Pointer(void);
void test_STS_Write8_Yields_Timeout(void);
void test_STS_Write16_Yields_Timeout(void);
void test_STS_Read8_Yields_Timeout(void);
void test_STS_Read16_Yields_Timeout(void);
void test_STS_Write16_Yields_ID_Mismatch(void);
void test_STS_Read16_Yields_Checksum_Error(void);
void test_STS_Write8_Yields_Bus_Busy(void);
void test_STS_Read16_Yields_TX_Fail(void);
void test_STS_Read8_Yields_Bus_Busy(void);
void test_STS_Write16_Yields_TX_Fail(void);
void test_STS_ExecuteCommand_Header_Corruption(void);
void test_STS_ExecuteCommand_Length_Mismatch(void);
void test_STS_ExecuteCommand_Truncated_Packet(void);
void test_STS_Primitives_Read_Broadcast_Forbidden(void);
void test_STS_ExecuteCommand_Null_Cmd_Guard(void);
void test_STS_Read_Reply_Written_During_Transmit_Survives(void);
void test_STS_ExecuteCommand_Broadcast_Clears_Rx_Buffer(void);
void test_STS_ExecuteCommand_Null_Servo_Guard(void);
void test_STS_ExecuteCommand_Null_RxOut_Discards_Payload(void);
void test_STS_ExecuteCommand_RX_Buffer_Overflow(void);
void test_STS_ExecuteCommand_TX_Buffer_Overflow(void);
void test_STS_ExecuteCommand_Zero_Expected_RX(void);
void test_STS_ExecuteCommand_Broadcast_Forces_Early_Exit(void);
void test_STS_ExecuteCommand_Rejects_Uninitialised_Bus_Pointers(void);
void test_STS_ExecuteCommand_Standard_Write_Safety(void);

/* --- Servo Ping Tests --- */
void test_STS_Ping_Success(void);
void test_STS_Ping_Timeout_Sets_Offline(void);
void test_STS_Ping_ID_Mismatch_Sets_Offline(void);
void test_STS_Ping_Checksum_Error_Sets_Offline(void);
void test_STS_Ping_Bus_Busy_Sets_Offline(void);
void test_STS_Ping_Null_Servo_Guard(void);    
void test_STS_Ping_Broadcast_Forbidden(void);
void test_STS_Ping_Null_Bus_Pointer(void);
void test_STS_Ping_Hardware_Error_Still_Online(void);
void test_STS_Ping_Max_Valid_ID(void);
void test_STS_Ping_Recovery_Offline_To_Online(void);

/* --- Servo Torque Tests --- */
void test_STS_SetTorqueEnable_Success(void);
void test_STS_SetTorqueEnable_Disable(void);
void test_STS_SetTorqueEnable_NonStandard_Value_Rejected(void);
void test_STS_SetTorqueEnable_Accepts_Only_0_And_1(void);
void test_STS_SetTorqueEnable_Null_Pointer(void);
void test_STS_SetTorqueEnable_Error_Propagation(void);

/* --- Servo Position Tests --- */
void test_STS_SetTargetPosition_Success(void);
void test_STS_GetPresentPosition_Success(void);
void test_STS_Position_API_Null_Guards(void);
void test_STS_GetPresentPosition_Endianness(void);
void test_STS_SetTargetPosition_Hardware_Fault(void);
void test_STS_SetTargetPosition_Out_Of_Range(void);
void test_STS_SetTargetPosition_Just_Out_Of_Range(void);
void test_STS_SetTargetPosition_Rejects_Value_Wider_Than_16_Bits(void);
void test_STS_Goal_Alone_Broadcast_No_Wait(void);
void test_STS_GetPresentPosition_Fragmented_Packet(void);
void test_STS_GetPresentPosition_Bad_Checksum(void);
void test_STS_GetPresentPosition_Zero_Length_Fault(void);
void test_STS_GetPresentPosition_Buffer_Overflow_Guard(void);
void test_STS_GetPresentPosition_Wrong_ID_Response(void);
void test_STS_SetTargetPosition_Min_Boundary(void);
void test_STS_SetTargetPosition_Max_Boundary(void);
void test_STS_SetTargetPosition_Bus_Busy(void);
void test_STS_GetPresentPosition_Broadcast_Forbidden(void);
void test_STS_GetPresentPosition_Payload_Length_Mismatch(void);
void test_STS_GetPresentPosition_Stage2_Timeout(void);

/* --- STS Speed & Acceleration Tests --- */
void test_STS_Speed_Accel_Null_Guards(void);
void test_STS_SetTargetSpeed_Success(void);
void test_STS_SetTargetSpeed_Out_Of_Range(void);
void test_STS_SetTargetSpeed_Rejects_Value_Wider_Than_16_Bits(void);
void test_STS_GetPresentSpeed_Success(void);
void test_STS_SetTargetAcceleration_Success(void);
void test_STS_SetTargetAcceleration_Out_Of_Range(void);
void test_STS_SetTargetAcceleration_Rejects_Value_Wider_Than_8_Bits(void);
void test_STS_SetTargetAcceleration_Max_Boundary(void);
void test_STS_SetTargetSpeed_Max_Boundary(void);
void test_STS_SetTargetSpeed_Min_Boundary(void);
void test_STS_SetTargetAcceleration_Min_Boundary(void);
void test_STS_No_Limit_Constants_Send_Zero(void);
void test_STS_SetTargetSpeed_Reverse_Direction_Allowed(void);
void test_STS_SetTargetSpeed_Max_Reverse_Allowed(void);

/* --- STS Operating Mode Tests --- */
void test_STS_SetOperatingMode_Null_Guard(void);
void test_STS_SetOperatingMode_Success(void);
void test_STS_SetOperatingMode_Invalid_Mode(void);
void test_STS_SetOperatingMode_Writes_Each_Mode(void);
void test_STS_SetOperatingMode_Rejects_Value_Wider_Than_8_Bits(void);

/* --- STS PWM & Step Control Tests --- */
void test_STS_PWM_Step_Null_Guards(void);
void test_STS_SetTargetPWM_Out_Of_Range(void);
void test_STS_SetTargetStep_Out_Of_Range(void);
void test_STS_SetTargetPWM_Rejects_Value_Wider_Than_16_Bits(void);
void test_STS_SetTargetStep_Rejects_Value_Wider_Than_16_Bits(void);
void test_STS_Direction_Outside_Enum_Rejected(void);
void test_STS_SetTargetPWM_Success(void);
void test_STS_SetTargetStep_Success(void);
void test_STS_SetTargetStep_Reverse_Direction(void);
void test_STS_SetTargetPWM_Max_Boundary(void);
void test_STS_SetTargetStep_Max_Boundary(void);
void test_STS_SetTargetPWM_Max_Reverse(void);
void test_STS_SetTargetStep_Max_Reverse(void);
void test_STS_SetTargetPWM_Zero_Boundary(void);
void test_STS_SetTargetStep_Zero_Boundary(void);

/* --- STS Torque Limit Tests --- */
void test_STS_SetTorqueLimit_Null_Guard(void);
void test_STS_SetTorqueLimit_Out_Of_Range(void);
void test_STS_SetTorqueLimit_Rejects_Value_Wider_Than_16_Bits(void);
void test_STS_SetTorqueLimit_Success(void);
void test_STS_SetTorqueLimit_Max_Boundary(void);
void test_STS_SetTorqueLimit_Zero_Boundary(void);

/* --- STS Telemetry Tests --- */
void test_STS_Telemetry_Null_Guards(void);
void test_STS_GetPresentLoad_Success(void);
void test_STS_GetPresentVoltage_Success(void);
void test_STS_GetPresentTemperature_Success(void);
void test_STS_GetMovingStatus_Success(void);
void test_STS_Telemetry_Value_Comes_With_Fault_Flag(void);
void test_STS_Telemetry_Preserves_State_On_Any_Failure(void);

/* --- ID And Lock Argument Tests --- */
void test_STS_SetID_Null_Guard(void);
void test_STS_SetID_Out_Of_Range(void);
void test_STS_SetID_Rejects_Broadcast_ID(void);
void test_STS_SetID_Rejects_Broadcast_Handle(void);
void test_STS_Write_Refuses_The_ID_And_The_Lock(void);
void test_STS_SetID_Rejects_Value_Wider_Than_8_Bits(void);

/* --- Scripted Transport Self-Tests --- */
void test_Mock_Script_Reply_Arrives_At_Its_Transmit(void);
void test_Mock_Script_Reply_Order_Reversed(void);
void test_Mock_Script_Consumes_Exactly_What_It_Returns(void);
void test_Mock_Script_Uneven_Reads_Return_Every_Byte(void);
void test_Mock_Script_No_Reply_Past_End(void);
void test_Mock_Script_Lost_Reply_Ignores_Length(void);
void test_Mock_Script_Transmit_Injection_Hits_Chosen_Transmit(void);
void test_Mock_Script_Transmit_Injection_Returns_Chosen_Code(void);
void test_Mock_Script_Receive_Injection_Hits_Chosen_Call(void);
void test_Mock_Script_Receive_Injection_On_Empty_Queue(void);
void test_Mock_Script_Receive_Injection_Keeps_Queued_Bytes(void);
void test_Mock_Script_Failed_Transmit_Is_Logged(void);
void test_Mock_Script_Failed_Transmit_Discards_When_Set(void);
void test_Mock_Script_Failed_Transmit_Keeps_Bytes_Without_Discard(void);
void test_Mock_Script_Flush_Empties_Queue_And_Counts(void);
void test_Mock_Script_Repeated_Flushes_Keep_Counters_And_Schedule(void);
void test_Mock_Script_Timeout_Leaves_Queue(void);
void test_Mock_Script_Unread_Bytes_Persist_Without_Discard(void);
void test_Mock_Script_Discard_On_Transmit_Clears_Unread_Bytes(void);
void test_Mock_Script_Reset_Installs_Default_Fail(void);
void test_Mock_Script_Cap_Hook_Fires_After_Cap(void);
void test_Mock_Script_Cap_Below_Limit_Is_Honoured(void);
void test_Mock_Script_Default_Cap_Is_Limit(void);
void test_Mock_Script_Cap_Above_Limit_Is_Clamped(void);
void test_Mock_Script_Logs_Longest_Packet(void);
void test_Mock_Script_Overlong_Packet_Fails(void);
void test_Mock_Script_Queue_Fills_To_Capacity_Then_Fails(void);
void test_Mock_Script_Logs_Every_Packet_In_Order(void);
void test_Mock_Script_Index_Past_256_Keeps_Log_And_Steps(void);
void test_Mock_Script_Discard_Applies_Past_Script_End(void);
void test_Mock_Script_Flush_Keeps_Discard_Setting(void);
void test_Mock_Script_Receive_Injection_Past_255_Calls(void);
void test_Mock_Script_Receive_Injection_Does_Not_Refire_After_Wrap(void);
void test_Mock_Script_Flush_Count_Past_255(void);
void test_Mock_Script_Timeouts_And_Discards_Are_Not_Flushes(void);
void test_Mock_Script_Flush_Keeps_Cap_And_Hook(void);
void test_Mock_Script_Cap_Just_Above_Limit_Is_Clamped(void);
void test_Mock_Script_Transmit_Null_Arguments(void);
void test_Mock_Script_Receive_Null_Arguments(void);
void test_Mock_Script_Flush_Null_Arguments(void);

/* --- STS Bus Scan Tests --- */
void test_STS_Bus_Scan_Finds_Responding_Servo(void);
void test_STS_Bus_Scan_Hardware_Error_Counts_As_Found(void);
void test_STS_Bus_Scan_All_Silent_Returns_Timeout(void);
void test_STS_Bus_Scan_Skips_Transmit_Failure(void);
void test_STS_Bus_Scan_Skips_Busy_Transport(void);
void test_STS_Bus_Scan_Skips_Transport_Null_Pointer(void);
void test_STS_Bus_Scan_Skips_Buffer_Size_Error(void);
void test_STS_Bus_Scan_Receive_Failure_Moves_On(void);
void test_STS_Bus_Scan_Read_Retry_Recovers_Noisy_Reply(void);
void test_STS_Bus_Scan_Header_Error_Moves_On(void);
void test_STS_Bus_Scan_Id_Mismatch_Moves_On(void);
void test_STS_Bus_Scan_Checksum_Error_Moves_On(void);
void test_STS_Bus_Scan_Malformed_Reply_Moves_On(void);
void test_STS_Bus_Scan_Oversize_Reply_Moves_On(void);
void test_STS_Bus_Scan_Stops_At_First_Responder(void);
void test_STS_Bus_Scan_Read_Retry_Recovers_Checksum_Error(void);
void test_STS_Bus_Scan_Moves_On_After_Retry_Also_Corrupted(void);
void test_STS_Bus_Scan_Lost_Retry_Reports_Timeout(void);
void test_STS_Bus_Scan_Read_Retry_All_Silent(void);
void test_STS_Bus_Scan_Miss_Reports_Local_Fault(void);
void test_STS_Bus_Scan_Miss_Reports_Corrupted_Ping(void);
void test_STS_Bus_Scan_Miss_Reports_Last_Error(void);
void test_STS_Bus_Scan_Without_Callback(void);
void test_STS_Bus_Scan_Null_Bus(void);
void test_STS_Bus_Scan_Null_Found_Id(void);
void test_STS_Bus_Scan_Bus_Without_Transmit(void);
void test_STS_Bus_Scan_Bus_Without_Receive(void);
void test_STS_Bus_Scan_Reversed_Range(void);
void test_STS_Bus_Scan_Broadcast_Id_Rejected(void);
void test_STS_Bus_Scan_Last_Id_255_Rejected(void);
void test_STS_Bus_Scan_Rejects_Id_Wider_Than_8_Bits(void);
void test_STS_Bus_Scan_Single_Id_Range(void);
void test_STS_Bus_Scan_Includes_Id_Zero(void);
void test_STS_Bus_Scan_Reaches_Id_253(void);
void test_STS_Bus_Scan_Uses_Configured_Retries(void);
void test_STS_Max_Read_Retries_255_Rejects_Writes(void);
void test_STS_Max_Read_Retries_255_Rejects_Reads(void);
void test_STS_Max_Read_Retries_254_Read_Makes_255_Attempts(void);
void test_STS_Max_Read_Retries_254_Write_Makes_One_Attempt(void);
void test_STS_Bus_Scan_Max_Read_Retries_255_Finds_Nothing(void);

/* Reply length check */
void test_STS_Reply_Length_Within_Buffer_Only_Exact_Accepted(void);
void test_STS_Reply_Length_Past_Buffer_Is_Malformed(void);
void test_STS_Oversize_Length_Retried_Then_Valid(void);
void test_STS_Oversize_Length_Every_Attempt_Hard_Failure(void);
void test_STS_Lost_Then_Oversize_Then_Valid(void);
void test_STS_Length_Mismatch_Retried_Then_Valid(void);
void test_STS_ExecuteCommand_Expected_Length_Past_Buffer_Is_Malformed(void);
void test_STS_ExecuteCommand_Reply_Filling_Buffer_Accepted(void);
void test_STS_ExecuteCommand_Expected_Length_Below_Any_Reply(void);
void test_STS_Broadcast_Write_Transmit_Failure_Is_Final(void);
void test_STS_Broadcast_Write_First_Attempt_No_Save(void);

/* Read and write retries */
void test_STS_Read_Valid_Reply_One_Attempt(void);
void test_STS_Write_Valid_Ack_One_Attempt(void);
void test_STS_Read_Retried_After_Lost_Reply(void);
void test_STS_Write_Not_Retried_After_Lost_Ack(void);
void test_STS_Read_Every_Attempt_Lost(void);
void test_STS_Write_Every_Ack_Lost(void);
void test_STS_Read_Hardware_Status_Not_Retried(void);
void test_STS_Write_Hardware_Status_Not_Retried(void);
void test_STS_Read_Retried_After_Every_Failure_Class(void);
void test_STS_Write_Not_Retried_After_Any_Failure_Class(void);
void test_STS_Read_Not_Retried_With_Zero_Read_Retries(void);
void test_STS_Write_Not_Retried_With_Zero_Read_Retries(void);
void test_STS_Read_Retried_After_Invalid_Length_Reply(void);
void test_STS_Read_Stops_On_Transport_Null_Pointer(void);
void test_STS_Read_Stops_On_Transport_Invalid_Param(void);
void test_STS_Write_Returns_Transport_Null_Pointer(void);
void test_STS_Read_Stops_On_Caller_Buffer_Too_Small(void);
void test_STS_Read_Reports_Last_Attempt_Code(void);
void test_STS_Write_Reports_First_And_Only_Code(void);
void test_STS_Read_Hardware_Status_After_Lost_Reply(void);
void test_STS_Write_Lost_Ack_Hides_Later_Hardware_Status(void);
void test_STS_Write_Not_Retried_After_Any_Ack_Length_Bit_Flip(void);
void test_STS_Every_Read_Function_Retried(void);
void test_STS_Every_Read_Function_Asks_For_Its_Register(void);
void test_STS_Every_Write_Function_Single_Attempt(void);
void test_STS_Read_Short_Reply_Not_Completed_By_Stale_Buffer(void);
void test_STS_Read_Retry_Short_Reply_Not_Completed_By_Failed_Attempt(void);
void test_STS_Write_Not_Sent_When_Packet_Cannot_Be_Built(void);

/* Verified writes */
void test_STS_Write8Verified_Confirmed(void);
void test_STS_Write8Verified_Mismatch_Not_Resent(void);
void test_STS_Write8Verified_Lost_Ack_Confirmed_By_Read_Back(void);
void test_STS_Write8Verified_Lost_Ack_Not_Applied(void);
void test_STS_Write8Verified_Read_Back_Failure_Reported(void);
void test_STS_Write16Verified_Confirmed(void);
void test_STS_Write16Verified_Mismatch_Not_Resent(void);
void test_STS_WriteVerified_Rejects_Null_And_Broadcast(void);
void test_STS_SetTorqueEnableVerified_Confirmed(void);
void test_STS_SetTorqueEnableVerified_Resent_Once_After_Mismatch(void);
void test_STS_SetTorqueEnableVerified_Second_Mismatch_Final(void);
void test_STS_SetTorqueEnableVerified_Lost_Ack_Not_Resent_When_Applied(void);
void test_STS_SetTorqueEnableVerified_Resent_After_Failed_Read_Back(void);
void test_STS_SetTorqueEnableVerified_Second_Read_Back_Failure_Final(void);
void test_STS_SetTorqueEnableVerified_Rejects_Value_Other_Than_0_Or_1(void);
void test_STS_SetTorqueEnableVerified_Rejects_Value_Wider_Than_8_Bits(void);
void test_STS_SetOperatingModeVerified_Resends_Once(void);
void test_STS_SetOperatingModeVerified_Rejects_Invalid_Mode(void);
void test_STS_SetTorqueLimitVerified_Resent_Once_After_Mismatch(void);
void test_STS_SetTorqueLimitVerified_Rejects_Out_Of_Range(void);
void test_STS_SetTorqueLimitVerified_Rejects_Value_Wider_Than_16_Bits(void);
void test_STS_SetTorqueLimitVerified_Accepts_Maximum(void);
void test_STS_SetTorqueEnableVerified_Rejects_Null(void);
void test_STS_Write16Verified_Lost_Ack_Confirmed_By_Read_Back(void);
void test_STS_Write16Verified_Lost_Ack_Not_Applied(void);
void test_STS_Write16Verified_Read_Back_Failure_Reported(void);
void test_STS_SetTorqueLimitVerified_Second_Mismatch_Final(void);
void test_STS_SetTorqueLimitVerified_Lost_Ack_Not_Resent_When_Applied(void);
void test_STS_SetTorqueLimitVerified_Resent_After_Failed_Read_Back(void);
void test_STS_SetTorqueLimitVerified_Second_Read_Back_Failure_Final(void);
void test_STS_SetOperatingModeVerified_Accepts_Step_Mode(void);
void test_STS_SetOperatingModeVerified_Rejects_First_Invalid_Mode(void);
void test_STS_SetOperatingMode_PWM_Clears_Goal_PWM_First(void);
void test_STS_SetOperatingMode_PWM_Not_Entered_When_Clear_Fails(void);
void test_STS_SetOperatingMode_PWM_Entered_When_Servo_Flags_Fault(void);
void test_STS_SetOperatingMode_PWM_Returns_Mode_Result_After_Faulted_Clear(void);
void test_STS_SetOperatingMode_PWM_Reports_Failed_Mode_Write(void);
void test_STS_SetOperatingModeVerified_PWM_Confirms_Clear_Then_Mode(void);
void test_STS_SetOperatingModeVerified_PWM_Clear_Resent_Once(void);
void test_STS_SetOperatingModeVerified_PWM_Not_Entered_When_Clear_Unconfirmed(void);
void test_STS_SetOperatingModeVerified_PWM_Fault_Flag_Still_Confirms_Mode(void);
void test_STS_SetOperatingModeVerified_PWM_Returns_Mode_Result_After_Faulted_Clear(void);
void test_STS_Write8Verified_Works_From_Id_253(void);
void test_STS_Write16Verified_Works_From_Id_253(void);
void test_STS_Write8Verified_Faulted_Servo_Match_Reports_Hardware(void);
void test_STS_Write8Verified_Faulted_Servo_Mismatch_Is_Verify(void);
void test_STS_Write16Verified_Faulted_Servo_Match_Reports_Hardware(void);
void test_STS_Write16Verified_Faulted_Servo_Mismatch_Is_Verify(void);
void test_STS_SetTorqueEnableVerified_Off_On_Faulted_Servo_Not_Resent(void);
void test_STS_SetTorqueEnableVerified_Faulted_Servo_Mismatch_Resent(void);
void test_STS_SetTorqueLimitVerified_Faulted_Servo_Match_Not_Resent(void);
void test_STS_Write8Verified_Reply_Without_Value_Is_Not_Confirmed(void);
void test_STS_Read_Reply_Without_Value_Is_Retried(void);
void test_STS_SetTorqueEnableVerified_Caller_Error_Not_Resent(void);
void test_STS_SetTorqueLimitVerified_Caller_Error_Not_Resent(void);
void test_STS_Bus_Init_Null_Clock(void);
void test_STS_Bus_Without_Clock_Is_Rejected(void);
void test_STS_Gap_Back_To_Back_Writes_Are_Spaced(void);
void test_STS_Gap_One_Tick_Is_Not_Enough(void);
void test_STS_Gap_Not_Shortened_By_A_Tick_While_It_Starts(void);
void test_STS_Gap_Kept_On_A_Fast_Processor(void);
void test_STS_Gap_Counts_From_The_End_Of_The_Earlier_Write(void);
void test_STS_Gap_Starts_Only_After_A_Motion_Register(void);
void test_STS_Gap_Starts_Whatever_The_Write_Returned(void);
void test_STS_Gap_Holds_Back_Only_The_Same_Servo(void);
void test_STS_Gap_Runs_From_The_Servos_Own_Write(void);
void test_STS_Gap_Three_Servos_Any_Ticks_Apart(void);
void test_STS_Gap_Ignores_An_Old_Motion_Write(void);
void test_STS_Gap_Shared_By_Handles_With_One_Id(void);
void test_STS_Gap_Broadcast_Counts_For_Every_Servo(void);
void test_STS_Gap_Broadcast_Holds_Back_Every_Id(void);
void test_STS_Gap_Broadcast_Waits_For_The_Last_Motion_Write(void);
void test_STS_Gap_Does_Not_Apply_To_Reads(void);
void test_STS_Gap_Survives_Clock_Wrap(void);
void test_STS_Gap_Is_Over_After_A_Long_Idle_Time(void);
void test_STS_Gap_Stopped_Clock_Refuses_The_Write(void);
void test_STS_Gap_Stopped_Clock_Still_Sends_Torque_Off(void);
void test_STS_Gap_Stopped_Clock_Torque_Off_Reports_A_Lost_Reply(void);
void test_STS_Gap_Torque_Off_Inside_A_16_Bit_Write(void);
void test_STS_Gap_Torque_Off_Waits_While_The_Clock_Runs(void);
void test_STS_Gap_Between_PWM_Clear_And_Mode(void);
void test_STS_Gap_Verified_Writes_Report_The_Stopped_Clock(void);
void test_STS_Gap_Missing_Clock_Refuses_The_Write(void);
void test_STS_Torque_On_Leaves_The_Motor_At_Rest(void);
void test_STS_Torque_On_Not_Sent_Without_The_Mode(void);
void test_STS_Torque_On_Failed_Write_Not_Repeated(void);
void test_STS_Torque_On_When_Servo_Flags_Fault(void);
void test_STS_Torque_On_Faulted_Reply_Without_Mode_Is_Malformed(void);
void test_STS_Torque_On_Refuses_Broadcast(void);
void test_STS_Torque_On_Verified_Repeats_From_The_Mode(void);
void test_STS_Torque_On_Never_Starts_The_Motor_When_A_Packet_Is_Lost(void);
void test_STS_Torque_On_Keeps_The_Gap_Around_The_0(void);
void test_STS_Torque_On_Stopped_Clock(void);
void test_STS_Move_Carries_Its_Limit_And_Ramp(void);
void test_STS_Move_Refuses_A_Limit_Or_Ramp_Of_0_Or_Out_Of_Range(void);
void test_STS_Move_Not_Sent_In_Another_Mode(void);
void test_STS_Move_Not_Sent_Without_The_Mode(void);
void test_STS_Move_Whole_Or_Not_At_All_And_Sent_Once(void);
void test_STS_Move_When_Servo_Flags_Fault(void);
void test_STS_Move_Refuses_Broadcast(void);
void test_STS_Move_Keeps_The_Gap(void);
void test_STS_Move_Stopped_Clock(void);
void test_STS_Speed_And_Acceleration_Take_0_And_The_Names(void);
void test_STS_Setting_Is_Used_But_Not_Saved(void);
void test_STS_Setting_Null_Handle(void);
void test_STS_Lock_Is_Read_Before_Settings_Only(void);
void test_STS_Setting_Not_Sent_Unless_The_Lock_Is_Closed(void);
void test_STS_Setting_Written_When_Servo_Flags_Fault(void);
void test_STS_Setting_Write_Not_Repeated(void);
void test_STS_Broadcast_Setting_Closes_The_Lock_First(void);
void test_STS_SaveSetting_Opens_The_Lock_For_One_Write(void);
void test_STS_SaveSetting_Knows_The_Size_Of_Each_Setting(void);
void test_STS_Save_Refuses_Wrong_Arguments(void);
void test_STS_Save_Refused_By_The_State_Of_The_Servo(void);
void test_STS_SaveSetting_With_A_Failure_At_Any_Packet(void);
void test_STS_SaveSetting_Answer_Without_The_Value(void);
void test_STS_SaveSetting_Fault_Flagged_During_The_Save(void);
void test_STS_Save_Ends_When_The_Servo_Is_Gone(void);
void test_STS_SaveSetting_Closes_The_Lock_At_The_Third_Try(void);
void test_STS_Save_Failed_Wait_Is_As_Long_On_The_Board(void);
void test_STS_Save_Stopped_Clock(void);
void test_STS_SetID_Changes_Checks_Then_Saves(void);
void test_STS_SetID_From_And_To_The_Lowest_And_Highest_ID(void);
void test_STS_SetID_Same_ID_Is_Only_Saved(void);
void test_STS_SetID_Found_At_The_Third_Try(void);
void test_STS_SetID_Fault_Flagged_During_The_Change(void);
void test_STS_SetID_Refused_If_The_New_ID_Answers(void);
void test_STS_SetID_With_A_Failure_At_Any_Packet(void);
