# Design Decisions

Rationale for the choices that shaped the driver. Three of these also appear in the README; the rest live here.

## Electrical interface

**Why permanent AF open-drain with an external pull-up?**
Keeping PA2 in AF_OD removes per-packet GPIO mode changes; UART TE/RE controls direction. The selected single-servo bench configuration uses 1.5 kOhm from PA2/DATA to 3.3 V at 1 Mbaud, 8N1. Two campaigns recorded 304,227 transactions with zero retries or hard communication failures. Removing the external resistor caused communication failure despite the servo's weak idle pull-up, so the resistor is required for this tested setup.

Direction-separated captures measured approximately 195 ns command rise time and 5 ns reply rise time. These results support retaining the tested configuration; they do not establish the original GPIO-transition failure mechanism, an optimal resistor value, or a guaranteed receiver timing margin. Settled-low and threshold-margin evidence remain outstanding. See [hardware validation](hardware-validation.md#current-af-open-drain-port) for the measurements, evidence links, and limits of the result.

## Memory and state

**Why caller-provided buffers?**
Dynamic allocation can introduce variable latency, fragmentation, and runtime allocation failures. Caller-provided API buffers make memory ownership and capacity explicit while keeping the core usable on targets without a heap. The bus handle carries its own `tx_buf` and `rx_buf`, both fixed at `STS_MAX_TX_BUFFER` and `STS_MAX_RX_BUFFER` (128 bytes each), so a `sts_bus_t` is entirely self-contained and can be a static or stack object.

**Why stateless parsing?**
The parser holds no internal state between calls. Each call to `sts_parse_response` is independent, so responses for multiple servo instances can be parsed without shared parser state. Access to a shared physical bus still requires coordination by the service or application layer; statelessness in the parser does not by itself make concurrent bus use safe.

The receive ring buffer's overwrite checks, counter limits and memory
requirements are explained in [Ring buffer design](ring-buffer.md).

## Transactions

**Why a centralised command engine?**
All service layer transactions route through one command engine: `sts_execute_command` makes a single attempt and serves every write, and `sts_execute_read` runs the same attempt in a retry loop for reads and ping. Both share one attempt function, so TX framing, RX receive, and response parsing live in one place, and the retry policy and the bus counters live in one module. That module is the one point of change for future work such as mutex protection (taken in both entry points) or asynchronous IO. Every register primitive and every high-level command is a thin wrapper that fills in an `sts_cmd_t` and calls one of the two.

**Why does the engine never retry writes?**
The engine cannot tell a lost command from a lost acknowledgement. Resending a write the servo already executed repeats it: a relative step moves twice, and an ID change is resent to the old ID and then reported as failed. Reads and ping have no side effects on the servo, so only they retry. If the command was sent and the call fails, the outcome is unknown; argument errors send nothing. Read the register back where it matters.

**How do I know a write took effect?**
Use a verified write. `STS_Write8Verified` and `STS_Write16Verified` write once, then read the register back, even when the write itself failed, since a lost acknowledgement can hide a write the servo applied. They return `STS_OK` when the read-back matches, `STS_ERR_HARDWARE` when it matches but the servo flags a fault in its status byte, `STS_ERR_VERIFY` when it differs, and the read's own code when the read-back fails; they never re-send. The named variants for torque enable, operating mode and torque limit re-send once when the first read-back differs or fails, because a repeat of an absolute register gives the same final state. A faulted servo flags every reply, so a matching read-back with the fault flag set still counts as confirmed and is not re-sent: turning torque off on an overheated servo need not be sent twice. `STS_SetIDVerified` never re-sends: it confirms the change with a ping at the new ID and then points the handle at it, so the new ID must be free on the bus. A write whose acknowledgement was lost still counts in `hard_failures`, even when the read-back confirms it. The read-back or ping follows the write at once, and how long a servo takes to answer after an EEPROM-area write (mode, ID) has not been measured: with no read retries configured, a slow answer would show as an unconfirmed change. Goal position has no verified variant yet: in step mode it is a relative count, and what the servo reports when it is read back after a step has not been measured.

**Why a two-stage receive?**
STS responses are variable length. The engine first reads the four fixed bytes (two header bytes, ID, and length), extracts the length field, checks it against the caller's `expected_rx_len` and the RX buffer limit, and only then reads the remaining payload. Reading a length-prefixed payload in two stages means a corrupt length field is rejected before it can be used to size a read, rather than after.

**Why is a hardware error never retried?**
`STS_ERR_HARDWARE` means the servo replied and reported a fault in its status byte. That is a definitive answer, not a transport failure, so the engine breaks out of the retry loop immediately. Retrying would waste bus time re-asking a question that has already been answered. The same reasoning drives the ping behaviour below.

**Why are hardware errors on ping treated as online?**
`STS_ERR_HARDWARE` means the servo responded, so communication succeeded. The fault lies in the servo's internal state, such as overtemperature or overload, rather than the bus. Marking the servo offline in this case would be incorrect. Hardware error semantics belong in a higher application layer that has the context to make recovery decisions.

**Why count retries separately from failures?**
The bus tracks `total_transactions`, `total_retries`, `retry_saves`, and `hard_failures` independently. Tolerance without measurement is blindness: a bus that silently retries its way to success looks identical to a healthy one unless the retries are counted. The separation is deliberately analogous to the transmit and receive error counters on a CAN peripheral. `retry_saves` in particular answers a question a pass or fail result cannot, namely how often the retry policy was actually load-bearing. Only reads and ping retry, so `total_retries` and `retry_saves` describe reads; `hard_failures` counts every failed transaction that reached the bus, writes included.

## Protocol layer

**Why does `sts_create_packet` reject instruction `0x00`?**
`0x00` is not a valid STS instruction byte. The status byte in servo responses uses `0x00` to indicate no hardware error, so it has a different semantic role than a command instruction. Allowing it in `sts_create_packet` would let a caller build a packet that is structurally a response rather than a command. Response construction for testing is handled by the `simulate_servo_response` helper in `test_sts_utils.c`.

**Why a sliding-window seeker rather than a strict header check?**
A half-duplex bus can present the receiver with collision fragments or noise before the real response. The parser scans for the `0xFF 0xFF` sync pair, validates the candidate packet at that offset, and advances by one byte on failure rather than discarding the buffer. A false header inside noise therefore costs one byte of progress instead of the whole response. It does not filter a local echo: an echoed ping or read is itself a valid packet, so keeping echo out is the transport's job (see the porting guide).

## Operating modes

The servo supports four operating modes, selected with `STS_SetOperatingMode`. The active mode determines how target commands are interpreted.

| Mode | Behaviour |
| --- | --- |
| `STS_MODE_POSITION` | Absolute position control via the servo's internal PID, within `[0, STS_MAX_POSITION]`. Target speed acts as a travel limit; 0 means no limit. The servo holds position under load. |
| `STS_MODE_SPEED` | Continuous rotation velocity control within `[0, STS_MAX_SPEED]`. Absolute position commands are ignored. Useful for wheel-drive or conveyor applications. |
| `STS_MODE_PWM` | Open-loop voltage control within `[0, STS_MAX_PWM]`. The PID is disabled and the servo behaves as a standard DC motor. |
| `STS_MODE_STEP` | Relative position control within `[0, STS_MAX_STEP]`. Moves a specified number of steps from the current location without tracking an absolute target. Target speed 0 still moves the servo; it is not a stop. |

Goal speed 0 and acceleration 0 mean "no limit", not "slowest"; `STS_SPEED_NO_LIMIT` and `STS_ACCEL_NO_RAMP` name them so a call reads as what it does. Measured on the bench with 2000-step position-mode moves from 1000 to 3000: speed 0 covered 1977 steps in 427 ms, about 4630 steps/s and above `STS_MAX_SPEED`; speed 0 with the direction bit set (0x8000, what `STS_SPEED_NO_LIMIT` with `STS_DIR_CW` sends) took the same 427 ms; speed 1000 took 1993 ms. With speed 0, acceleration 0 took 427 ms, `STS_MAX_ACCELERATION` took 679 ms and 10 took 2791 ms. In step mode, 1000 steps at speed 0 moved the servo; the move was not timed, because in step mode the present-position register gives the distance still to go, not the shaft position. In speed mode goal speed 0 stops the wheel, but not at once: from 400 to 450 steps/s the servo turned another 185 to 220 steps over about 1 s. It speeds up as slowly: 1.4 s after a command of 500 steps/s it had not reached that speed, and acceleration 0 and `STS_MAX_ACCELERATION` gave the same ramp.

Direction for speed, PWM, and step modes is supplied explicitly through the `dir` argument of the individual command functions, and is encoded into the relevant register's direction bit. `STS_DIR_CCW` counts the position up and `STS_DIR_CW` counts it down in all three. The PWM command goes to register 0x2C, which `sts_registers.h` also names `STS_REG_GOAL_TIME`. Its direction bit, bit 10, works the other way round from bit 15 of the speed and step registers: measured on the bench, bit 10 clear counted the position down and bit 10 set counted it up. `STS_SetTargetPWM` therefore sets the bit for `STS_DIR_CCW`. A PWM of 0 is sent as plain 0 with either direction, the value that was measured to stop the motor.

**Why does entering PWM mode take two writes?**
Register 0x2C keeps its value through mode changes. Measured on the bench, a PWM of 300 written there in position mode stayed there, and in PWM mode the next torque-on write started the motor with it. It did so in all three runs, with torque off or on during the mode change, and ran until the test stopped it after 400 steps, about 0.2 s. The mode write alone moved nothing. `STS_SetOperatingMode` therefore writes 0 to 0x2C before it writes `STS_MODE_PWM`, and if that write fails it returns the error and leaves the mode alone. Selecting PWM mode again while the motor runs in it stops the motor. With the clear in place, 300 left in 0x2C before the call reads 0 after it and torque on moved the servo at most 1 step, with the plain and the verified form. The other modes take one write: in short bench checks a goal speed left in 0x2E did not start speed mode (two runs), and a goal position left in 0x2A did not start step mode (one run, watched for 200 ms).

The clear has limits. A raw `STS_Write8` to the mode register skips it. A broadcast gets no replies, so a servo that missed the clear goes unnoticed. The clear and the mode write are separate transactions, so with several tasks on the bus a PWM command for the same servo must be kept from landing between them. A servo that loses power starts again with its own value in 0x2C: the tested servo reads 0 after a power-up, but Feetech's memory table lists 1000, full PWM. If PWM is the mode saved in the servo, select it again before turning torque on. The clear also erases a goal time written to 0x2C, and a PWM value stays there when PWM mode is left; 600-step position moves took the same time with 0, 300 or 3000 in it.

The verified form confirms the 0 by reading it back before it writes the mode. In both forms a fault flag in the reply to the clear does not stop the mode change: the servo got the command and is reporting its state, as it can in reply to any other write. Measured on the bench with a voltage fault raised by lowering the servo's voltage limit below its supply, with voltage protection off and then on: all 600 writes to 0x2C, the mode register and torque enable took effect, each confirmed by reading it back. The motor also ran while the fault was flagged, for the 0.2 s it was watched, so a fault flag is no reason to expect a stopped motor. Other faults were not tried. The call returns the mode write's own result: `STS_ERR_HARDWARE` if the fault is still flagged then.

**Why is there no single set-target function?**
Each mode has its own command: `STS_SetTargetPosition`, `STS_SetTargetSpeed`, `STS_SetTargetPWM` and `STS_SetTargetStep`. A single function that picked the command from the servo's mode would need to know that mode, and the driver cannot see it without reading register 0x21 from the servo. A copy kept in the servo handle can differ from the servo: a second handle for the same servo, or a raw write to the mode register, changes the servo and not the copy. The difference matters because the position and step commands write the same goal register, so a wrong copy would turn an absolute position into a relative move, or the reverse. The driver therefore keeps no record of the mode. The application sets the mode, calls the command that matches it, and can read register 0x21 with `STS_Read8` to check. An earlier `STS_SetTarget` wrapper chose the command from a mode field in the handle that `STS_SetOperatingMode` never updated; it was removed.

**Why are out-of-range targets rejected instead of clamped?**
A target above its command's maximum returns `STS_ERR_INVALID_PARAM` and nothing is sent. Clamping would return `STS_OK` for a command that was not carried out as requested: in step mode a relative move would be silently shortened, and in speed mode a miscalculated target would become full speed. A caller on production equipment needs to learn that its target was wrong. The limits are `STS_MAX_POSITION`, `STS_MAX_SPEED`, `STS_MAX_PWM` and `STS_MAX_STEP`.

**Why do commands take 32-bit values for 8-bit and 16-bit registers?**
The registers are 8 or 16 bits wide, but a range check has to see the value the caller computed. With a parameter as wide as the register, C converts a wider argument before the function runs: a target position of 65636 would arrive as 100, pass the check and be sent, and a new ID of 257 would arrive as 1. With a 32-bit parameter the function compares the whole value with the command's maximum, so both are rejected and nothing is sent. A negative value passed from a signed 32-bit variable converts to a value above every maximum and is rejected the same way. This covers the four target commands, acceleration, torque limit and the new ID, including the verified forms of the last two, and the IDs given to `STS_Servo_Init` and `STS_Bus_Scan`. Torque enable accepts only 0 and 1 and rejects every other value, so no other value is taken as on. The EEPROM lock has no maximum: zero unlocks and any other 32-bit value locks, so no value other than zero is taken as unlock. Both follow one rule: a value other than 0 or 1 never selects the less safe state, torque on or EEPROM unlocked.

Two cases are outside this rule. A value that does not fit in 32 bits is still converted by C before the call, so the function cannot see it. The raw `STS_Write8` and `STS_Write16`, with their verified forms, take a value as wide as the register they write.

The `mode` and `dir` parameters are 32-bit as well, and callers still pass the enum constants. As enum types their width was the compiler's choice: the Arm build stores these enums in one byte, so an integer 256 arrived as `STS_DIR_CCW`, or as position mode, before any check could see it. A direction has no safe value, so the speed, PWM and step commands reject any `dir` other than `STS_DIR_CCW` or `STS_DIR_CW` and send nothing; before, 2 was sent as CCW and 3 as CW. The service suite also runs built with one-byte enums, as on the target, so a test fails if these parameters go back to the enum types. A signed `int` variable passed as `dir` or `mode` draws a `-Wsign-conversion` warning when `-Wconversion` is on, as for the other 32-bit arguments, and a negative value is rejected.

An ID write sent as a broadcast renumbers every servo on the bus. `STS_SetID` rejects the broadcast ID 254 as a new ID and rejects a handle at 254 or 255; the verified form already did both. The raw `STS_Write8` and `STS_Write16` reject a write from a broadcast handle that reaches the ID register, 0x05, including a 16-bit write at 0x04. Other broadcast writes, such as one EEPROM setting for every servo, still go out.

## Configuration

**Why does `STS_SetID` move the handle only on `STS_OK`?**
Measured on the bench, the servo acknowledges an ID write from its old ID, then answers only at the new one. On `STS_OK` the acknowledgement shows the write arrived, so `STS_SetID` points the handle at the new ID. A reply with a fault flag also shows the write arrived, but whether a faulted servo applies an ID write has not been measured, so it counts as any other result. After any other result the change is unknown and the handle keeps the old ID: if the change did happen, later commands time out and nothing moves. Moving the handle whenever the write was sent would fail the other way: after a write the servo did not apply, a servo already at the new ID would take the next commands. `STS_SetIDVerified` settles the unknown case with a ping at the new ID.

**Why does `STS_SetID` not bundle EEPROM lock and unlock?**
Bundling the lock and unlock sequence inside `STS_SetID` would hide repeated flash writes if the function were called incorrectly in a loop. Keeping the responsibility with the caller makes the flash write cost explicit and prevents accidental EEPROM wear. The intended sequence is unlock, write, lock immediately.

## Known limitations

These are documented rather than resolved, and are listed here so that a reader evaluating the driver does not have to discover them from the source.

- **The command engine is not thread-safe.** Neither `sts_execute_command` (writes) nor `sts_execute_read` (reads and ping) takes a lock: there is no mutex around the shared `tx_buf` and `rx_buf`, and no bus-level locking. This is correct for the current single-threaded bare-metal use. RTOS use would require a per-bus lock in both entry points, held for the whole call so that a read's retries and the bus counters cannot interleave with another task's transaction.
- **The STM32 port holds file-static state.** `s_huart`, the completion flags, and the byte count are file-scope statics, so the port supports one UART instance. Supporting a second bus would require moving that state into a per-bus context.
- **The transaction API is fully blocking.** Every call spins until completion, timeout, or error. There is no asynchronous or queued variant.
- **Sync Write and Bulk Read are unimplemented.** The instruction codes are defined in the register map but the service layer has no corresponding commands, so multi-servo coordinated motion is not yet available.
- **The on-target test suite is tied to the STM32 HAL by its timing calls.** `Hardware_Tests/` calls `HAL_Delay` and `HAL_GetTick` directly for roughly fifty polling and delay operations. Apart from one diagnostic that prints a HAL error code, nothing else in the suite is MCU-specific, so routing timing through the `STS_Delay_ms` and `STS_GetTick_ms` hooks already declared in `sts_ports_stm32.h` would make the suite reusable across ports. Those two functions are currently declared and defined but unused.
