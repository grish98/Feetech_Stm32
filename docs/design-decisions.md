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
All service layer transactions route through one command engine: `sts_execute_command` makes a single attempt and serves every write, and `sts_execute_read` runs the same attempt in a retry loop for reads and ping. Both share one attempt function, so TX framing, RX receive, and response parsing live in one place, and the retry policy and the bus counters live in one module. That module is the one point of change for future work such as asynchronous IO. Every register primitive is a thin wrapper that fills in an `sts_cmd_t` and calls one of the two; before a write to a setting it checks the servo's lock (see Configuration below). The high-level commands do the same or use the primitives, some of them several times in a row, so a mutex belongs around each whole driver call (see the [porting guide](porting.md#thread-safety-and-bus-synchronisation)).

**Why does the engine never retry writes?**
The engine cannot tell a lost command from a lost acknowledgement. Resending a write the servo already executed repeats it: a relative step moves twice, and an ID change is resent to the old ID and then reported as failed. Reads and ping have no side effects on the servo, so only they retry. If the command was sent and the call fails, the outcome is unknown; argument errors send nothing. Read the register back where it matters.

**How do I know a write took effect?**
Use a verified write. `STS_Write8Verified` and `STS_Write16Verified` write once, then read the register back, even when the write itself failed, since a lost acknowledgement can hide a write the servo applied. After `STS_ERR_CLOCK` there is no read-back, because the write was not sent. They return `STS_OK` when the read-back matches, `STS_ERR_HARDWARE` when it matches but the servo flags a fault in its status byte, `STS_ERR_VERIFY` when it differs, and the read's own code when the read-back fails; they never re-send. The named variants for torque enable, operating mode and torque limit re-send once when the first read-back differs or fails, because a repeat of an absolute register gives the same final state. A faulted servo flags every reply, so a matching read-back with the fault flag set still counts as confirmed and is not re-sent: turning torque off on an overheated servo need not be sent twice. `STS_SetID` and `STS_SaveSetting` check their own result (see Configuration below). A write whose acknowledgement was lost still counts in `hard_failures`, even when the read-back confirms it. A matching read-back shows what the register holds, not that the servo acted on it; for a motion write the gap described below is what protects it. Goal position has no verified variant yet: in step mode it is a relative count, and the register keeps it after the step, so a read-back cannot tell a new step from an equal one before it.

**Why does a write sometimes wait before it is sent?**
The servo can drop a goal, speed or acceleration write when another write follows within about 1 ms. It acknowledges the write all the same, but does not act on it: a dropped goal does not move the servo, and after a dropped speed or acceleration it moves with the old one. Reading the register back does not show the loss: after a dropped speed write it held the new value (the other two were not read back). Counted on the bench with this driver and one servo, firmware 3.9, without load. Sent at once, the two calls were 0.07 to 0.10 ms apart; the last column is with the driver's own gap:

| Write | Next write | Dropped, sent at once | Dropped, with the gap |
| --- | --- | --- | --- |
| Speed 0 to 1000 or back | Goal | 23 of 32 | 0 of 92 |
| Speed 2000 to 1000 | Goal | 7 of 20 | 0 of 12 |
| Speed 0 to 1000 | Acceleration | 15 of 20 | 0 of 12 |
| Speed 0 to 1000 | Torque off | 7 of 12 | 0 of 12 |
| Acceleration 0 to 50 or back | Goal | 22 of 32 | 0 of 72 |
| Goal | Speed | 31 of 40 | 0 of 32 |
| Goal | Acceleration | 31 of 40 | 0 of 32 |
| Goal | Torque on | 30 of 40 | 0 of 232 |
| Goal, as a broadcast | Torque on | 28 of 32 | 0 of 200 |
| Goal behind the moving servo | Torque on | 8 of 12 | 0 of 60 |
| Step, in step mode | Torque on | 20 of 28 | 0 of 76 |
| Speed 0 to 1000, in step mode | Step | 10 of 12 | 0 of 12 |
| Speed 0 to 500, in speed mode | Acceleration | 9 of 10 | 1 of 30 |
| Speed 200 to 900 or back, in speed mode | Acceleration | 8 of 12 | 0 of 80 |
| Speed 500 to 0, in speed mode | Acceleration | 7 of 10 | 0 of 10 |
| PWM 300 to the other direction, in PWM mode | Torque on | 0 of 12 | 0 of 60 |

After a dropped change from 500 to 0 the servo did not stop. The counts are not a drop rate: speed 2000 to 1000, then a goal, was dropped 6 of 8 times in one run and 0 of 6 in another. They fit a servo that takes over a new goal, speed or acceleration once per cycle of about 1 ms, and only if no other write has reached it since, but that cycle was not observed directly.

The 1 of 30 is a start that had not turned 50 steps after 2 s, when that test stopped waiting. A slow start is more likely than a dropped write, although the test could not tell the two apart. The gap was at least 1.11 ms in that test, and in a later one at 1.05 ms none of 100 speed writes was dropped: 20 starts and 80 changes while turning. The slowest of these starts took 1.55 s.

How short the gap may be was measured with pauses after a speed or a goal: 1 of 8 was dropped with about 0.57 ms between the calls, 10 of 90 with 0.67 to 0.70 ms, and 0 of 238 with 0.87 ms or more. Reading the speed back before the goal, which takes about 0.4 ms, was not enough: 14 of 20 were dropped. The driver leaves at least 1.0 ms. Its shortest gap, 1.03 to 1.05 ms in a Debug build, was tried 820 times, in all four modes, and none was dropped. On the wire the ends of the two packets are then at least 1.2 ms apart, or 1.1 ms after a broadcast, which gets no reply (calculated).

Feetech's own STM32 library showed the same losses on the same bench, and its one-write move was dropped as well when a torque-on write followed (6 of 8), so the cause is in the servo and not in this driver. Torque off, a PWM of 0 and a mode write were not dropped either when another write followed at once (0 of 8 each). Reading the position after a goal did not drop it, and neither did a write to another ID (0 of 12).

The driver therefore keeps the gap itself. After a motion write, which is any write that touches registers 0x29 to 0x2F (acceleration, goal position, goal time or PWM, goal speed), the next write to the same servo waits until the millisecond clock passed to `STS_Bus_Init` has advanced by 2, which takes 1 to 2 ms. The gap starts whatever the first write returned, because a write without a reply may still have arrived. Reads and pings do not wait. The gap also follows a PWM, although none was dropped even without it, because in position mode the same register is the goal time, which was not tested. The bus records the servo by ID, so two handles for one servo share the gap. A broadcast motion write starts it for every servo, and a broadcast write waits for all of them.

The gap costs time. On the bench, acceleration, speed, goal and torque on for one servo took 1.3 ms sent at once and 5.6 to 6.3 ms with the gap (five tries each). Each servo waits from its own last motion write, so one motion write to each servo never waits for another servo's gap. A second one to the same servo does wait, and because the call blocks, so does everything after it. With several servos the order of writes therefore matters. Simulated with 10 servos and 0.25 ms per write, a speed and a goal for each servo take 20 ms written servo by servo, but 5 ms, the time of the writes alone, with all speeds first and then all goals. With fewer than about 8 servos the second order waits too, but once per register instead of once per servo. This is about goals written alone. `STS_SetTargetPosition` brings the speed limit in the same write, so it needs no speed before it and no such order: about 6 ms for the 10 servos (calculated).

This takes 68 bytes of RAM per bus: the time of the last motion write and two bits for each ID. When a motion write returns, the only gaps still open are those that started in the same tick or in the tick before. One bit marks the servos written in that tick, the other the servos written in the tick before, so each servo's gap still runs from its own write.

Torque off waits like any other write, up to 2 ms, so that it does not drop a speed or acceleration written just before it. If the clock has stopped, a write that has to wait is not sent and returns `STS_ERR_CLOCK`. Sending it anyway would risk a dropped move that looks like a success. Only a write of 0 to torque enable is then sent all the same, after the wait has run to its limit, because a stop that arrives matters more than the write before it. A speed, PWM or torque limit of 0 is refused like any other write, so with a stopped clock use torque off to stop a servo. With the STM32 port even that call may not return: the port times a lost reply with the same clock, so one servo that does not answer keeps the next ones from being stopped (see the [porting guide](porting.md#the-clock)). In speed and PWM mode the goal stays in the servo after a torque off; `STS_SetTorqueEnable` sets it to 0 before it turns torque on again (see Operating modes below).

The gap covers the driver's own writes on one bus handle. It does not see a second controller on the same wire, and a packet that the application sends with `STS_Bus_Transmit` neither waits for a gap nor starts one.

Not measured: a goal time as the first write, a servo under load, and any other servo model or firmware version.

**Why a two-stage receive?**
STS responses are variable length. The engine first reads the four fixed bytes (two header bytes, ID, and length), extracts the length field, checks it against the caller's `expected_rx_len` and the RX buffer limit, and only then reads the remaining payload. Reading a length-prefixed payload in two stages means a corrupt length field is rejected before it can be used to size a read, rather than after.

**Why is a hardware error never retried?**
`STS_ERR_HARDWARE` means the servo replied and reported a fault in its status byte. That is a definitive answer, not a transport failure, so the engine breaks out of the retry loop immediately. Retrying would waste bus time re-asking a question that has already been answered. The same reasoning drives the ping behaviour below.

**Why does a read return its value together with `STS_ERR_HARDWARE`?**
A servo that flags a fault still answers: every reply has the fault bits in its status byte, and the data behind it. The values matter most then, to follow the temperature of a servo that overheats or to see a motor come to rest. `STS_Read8`, `STS_Read16` and the Get functions therefore write the value with `STS_OK` and with `STS_ERR_HARDWARE`, and leave the variable alone after any other result. The result does not become `STS_OK`, so a program that accepts nothing else still notices the fault. The register `STS_REG_STATUS_ERROR` tells which fault it is, with one bit for each (`STS_BIT_ERR_VOLTAGE` and the others). If it is the angle sensor, do not rely on position and speed.

Measured on the bench with a voltage fault raised by lowering the servo's maximum voltage limit below its supply: 700 of 700 reads at rest and 7,837 of 7,837 during two moves returned `STS_ERR_HARDWARE` and a value. At rest the readings were the same as before the fault, apart from the fault bit itself. Other faults were not tried.

**Why does `STS_GetPresentSpeed` return the register as it is?**
Because register 0x3A holds steps per second in the tested servo. Versions up to v0.21 halved it. Compared on the bench with the speed from position and time, the reading was about 0.5 to 1.2 % lower in all 12 comparisons: in both directions, at limits of 250, 500, 1000 and 2000 steps/s in position mode and at a goal speed of 500 in speed mode. By Feetech's table the unit depends on bit 2 of register 0x12, which is set in that servo. Where it is clear, one count is 50 steps per second, for the goal speed and the speed limit too. The driver does not read that bit, so with such a servo multiply the reading by 50 and divide a goal speed or limit by 50.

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
| `STS_MODE_POSITION` | Absolute position control via the servo's internal PID, within `[0, STS_MAX_POSITION]`. Every move carries its own speed limit and ramp. The servo holds position under load. |
| `STS_MODE_SPEED` | Continuous rotation velocity control within `[0, STS_MAX_SPEED]`. Position and step moves return `STS_ERR_MODE`. Useful for wheel-drive or conveyor applications. |
| `STS_MODE_PWM` | Open-loop voltage control within `[0, STS_MAX_PWM]`. The PID is disabled and the servo behaves as a standard DC motor. |
| `STS_MODE_STEP` | Relative position control within `[0, STS_MAX_STEP]`. Moves a specified number of steps from where the servo rests, without tracking an absolute target, with a speed limit and ramp of its own, as in position mode. |

In the servo's registers goal speed 0 and acceleration 0 mean "no limit", not "slowest", in position and step mode. `STS_SPEED_NO_LIMIT` and `STS_ACCEL_NO_RAMP` ask for that in a call, so it reads as what it does. Measured on the bench with 2000-step position-mode moves from 1000 to 3000: speed 0 covered 1977 steps in 427 ms, about 4630 steps/s and above `STS_MAX_SPEED`; speed 1000 took 1993 ms. Speed 0 with the direction bit set (0x8000, what `STS_SPEED_NO_LIMIT` with `STS_DIR_CW` sends) means no limit too: with a limit of 1000 in force before it, the move took 433 ms (one run). With speed 0, acceleration 0 took 427 ms, `STS_MAX_ACCELERATION` took 679 ms and 10 took 2610 ms. A speed limit does not switch the ramp off: at speed 1000 the move took 1993 ms with acceleration 0 and about 2.8 s with acceleration 10. In step mode, 400 steps took 177 ms at speed 0 and 406 ms at speed 1000, as in position mode.

In speed mode goal speed 0 stops the wheel, but not at once: from 400 to 450 steps/s the servo turned another 185 to 220 steps over about 1 s. It speeds up as slowly: 1.4 s after a command of 500 steps/s it had not reached that speed, and acceleration 0 and `STS_MAX_ACCELERATION` gave the same ramp.

Direction for speed, PWM, and step modes is supplied explicitly through the `dir` argument of the individual command functions, and is encoded into the relevant register's direction bit. `STS_DIR_CCW` counts the position up and `STS_DIR_CW` counts it down in all three. The PWM command goes to register 0x2C, which `sts_registers.h` also names `STS_REG_GOAL_TIME`. Its direction bit, bit 10, works the other way round from bit 15 of the speed and step registers: measured on the bench, bit 10 clear counted the position down and bit 10 set counted it up. `STS_SetTargetPWM` therefore sets the bit for `STS_DIR_CCW`. A PWM of 0 is sent as plain 0 with either direction, the value that was measured to stop the motor.

**How do I stop a motor in speed or PWM mode so that it stays stopped?**
Turn torque off. The shaft is then free, so a load can still turn it. The servo keeps the goal speed or PWM as long as it has power, also through a restart of the microcontroller, and a torque on by itself starts the motor with it. `STS_SetTorqueEnable` and its verified form therefore read the mode first, and in speed and PWM mode they write 0 to that goal before they turn torque on. The motor then stays at rest until the next speed or PWM command. What follows from that:

- Send the speed or PWM after torque on, not before. Torque on sets it to 0, so a motor that is already turning stops.
- A motor that turns in these modes keeps turning while the microcontroller restarts. Begin the program with torque off for each servo you run in speed or PWM mode, before anything that takes time, such as a scan of the bus. If the IDs are not known yet, only a broadcast reaches them, and it frees every servo on the bus. Torque off lets a load drop, and so can a PWM of 0 or a change of mode. For a servo in speed mode that may hold one, call `STS_SetTorqueEnable` with 1 instead, which stops the motor and leaves torque on (not tried with a load).
- Torque on needs the servo's reply. As a broadcast it returns `STS_ERR_INVALID_PARAM` and sends nothing. If the mode cannot be read or is not one of the four, or if the 0 fails, torque on is not sent. The servo is then as it was, or torque is on with the motor at rest, because the 0 turns torque on by itself. A fault flag in a reply is no failure here, and the mode is taken from such a reply too.
- In position and step mode torque on writes no 0, because there goal speed 0 would remove the speed limit. It did not continue a move that had been cut off 0.1 to 1 s before (0 of 12 and 0 of 4), and after a power-up it held the servo where it was, with goal position 0 in its register (1 try, in position mode).
- It takes longer than the single write, which took 0.28 ms. In position and step mode the mode is read first: 0.55 to 0.56 ms, verified 0.82 to 0.84 ms. In speed and PWM mode the 0 and the gap after it come on top: 1.8 to 2.8 ms, verified 2.1 to 3.0 ms (measured in a Debug build, 10 calls each). Right after another motion write the gap of that write is added. A servo that does not answer blocks the call as long as any other read does, one receive timeout for each attempt. The verified form then reads the mode a second time and takes twice as long.
- It covers the driver's own torque on. A direct write of 1 to the torque register, with `STS_Write8` or from another controller on the bus, skips it. Before a direct write of your own, also as a broadcast, set the goal of each servo in speed or PWM mode to 0, and write the 1 only if every 0 returned `STS_OK` or `STS_ERR_HARDWARE`. If another controller can turn torque on, write 0 before torque off, as in the table. If the 0 fails, turn torque off all the same and stop the next servo. Then come back and repeat both until they are confirmed, or cut the supply: until then the motor may be running, or may start at the next torque on.

Measured on the bench without load, with torque on written directly: the motor was started with a goal speed of 500 or a PWM of 300 and stopped after 300 or 200 steps. Torque came on again 0.1 to 1 s after the torque off, and the motor was watched for up to 3 s. In 8 of the 40 tries an acceleration of 5 was set.

| Stop | Started again at torque on | Further steps in speed mode | Further steps in PWM mode |
| --- | ---: | ---: | ---: |
| Torque off alone | 12 of 12 | 8 to 11 | 158 to 189 |
| 0, then torque off | 0 of 14 | 9 to 12 | 153 to 182 |
| Torque off, 0, torque off | 0 of 10 | 10 to 26 | 156 to 183 |
| 0, then torque off once at rest | 0 of 4 | 166 to 178 | 34 to 35 |

In speed mode torque off is also a much shorter stop than a goal speed of 0. In PWM mode a PWM of 0 brakes the motor while torque is on, so for a short stop there write 0 first, wait until the motor is at rest and then turn torque off. Turn it off without waiting if the 0 failed, and limit the wait in any case: a position that cannot be read must not keep torque on.

A 0 sent after torque off turns torque on again (8 of 8 tries), and in speed mode the wheel then ran on for up to 187 steps, so a second torque off has to follow it. `STS_SetTorqueEnable` sends the same 0, so after a torque off let the wheel come to rest before you turn torque on again. Selecting speed mode again does not replace the 0 before a direct write of 1, because it keeps the goal speed (started 4 of 4).

With the driver's own torque on the motor did not start in any of 72 tries, 36 in each mode, half of them with the verified form, watched for 1.7 to 3 s in speed mode and 0.6 s in PWM mode. Torque on written directly in the same run started it 8 of 8 times. In 48 of the 72 tries the motor was at rest before the call. In the others it was still turning, torque off had just been sent, or the speed or PWM had been sent 1 to 2 ms before (8 each): it came to rest after up to 178 steps in speed mode and up to 40 in PWM mode. Once at rest it moved 1 step at most.

In every mode it is torque off that has to arrive, and the plain call sends it once. `STS_SetTorqueEnableVerified` reads it back and sends it once more if needed. If that returns neither `STS_OK` nor `STS_ERR_HARDWARE`, the motor may still be running: stop any other servos first, then repeat the call, or cut the supply.

A servo that has lost power starts again with torque off, without your speed limit, ramp and torque limit, and in the mode saved in it, which need not be the one your program selected (`STS_SaveSetting` changes it). Before the next torque on, speed or PWM, select the mode again and confirm it, then set the torque limit and, for speed mode, the acceleration. `STS_SetTargetPosition` and `STS_SetTargetStep` notice another mode and bring their own speed limit and ramp, but not the torque limit: set that before the next move. A goal written alone does none of this: a servo that is still in position mode takes a step of 400 as the position 400.

A broadcast gets no replies, so a servo that missed the torque off goes unnoticed. To stop several servos at once, broadcast torque off, then confirm it for each servo with `STS_SetTorqueEnableVerified`. A broadcast handle is a copy of an initialised handle with `id` set to `STS_ID_BROADCAST_SYNC`; `STS_Servo_Init` rejects that ID. Do not broadcast a goal speed of 0: it removes the speed limit of the servos in position and step mode.

**Which commands turn torque on?**
The target command of the active mode does: goal position in position mode, a step in step mode, goal speed in speed mode and PWM in PWM mode. Each turned torque on every time (16 of 16), also with the value its register already held, and in speed and PWM mode with 0. Acceleration and the targets of the other modes did not (0 of 48; there PWM was sent only as 0). Selecting PWM mode again while the servo is in it turns torque on too, because the call sends a PWM of 0 (2 of 2). Torque off is therefore no lock. A goal speed of 500 or a PWM of 300 sent while torque was off started the motor (4 of 4), and a goal position moves the servo, which the hardware suite checks in every run. The driver keeps no record of torque and sends these commands all the same, so keeping a servo still is up to the application.

**Why does every move carry its speed limit and ramp?**
Because a limit or ramp sent on its own can be missing when the goal arrives, and no error shows it. A change to another mode makes the servo set goal speed and acceleration to 0, which in position and step mode means no limit and no ramp: all 12 changes between two modes did so, tried with torque off in the plain and the verified form (24 of 24). A servo that has lost power starts without them, and a write of its own can get lost. With a limit of 500 and an acceleration of 25 set before a change to another mode and back, the first 340 steps of a 400-step move took 160 ms instead of 800 ms.

`STS_SetTargetPosition` and `STS_SetTargetStep` therefore take both as arguments and send acceleration, goal and speed limit in one write, with 0 for the goal time between them, as Feetech's own library does: the servo gets the whole move or nothing of it. On the bench 52 of 52 moves sent this way from rest ran as written, 36 with both and 16 with only one of them or none. 20 of the 36 were sent directly after a change of mode. What follows from that:

- A limit or ramp of 0 is rejected, so one that was left out by mistake does not become a move at full speed. `STS_SPEED_NO_LIMIT` and `STS_ACCEL_NO_RAMP` ask for it by name. The names are for arguments only. Their values, 0x10000 and 0x20000, do not fit the registers: the driver writes 0 for them, and a register that is read back holds 0 (compare the goal speed without bit 15, its direction). Each is rejected in the other's place, so a limit and a ramp that were swapped cannot become a move without a limit.
- The driver reads the mode before it writes. In speed mode the same write turned the wheel (2 of 2), in PWM mode it turned torque on (2 of 2), and in step mode a position would be a relative move. If the servo is in another mode, the call returns `STS_ERR_MODE`; if the mode cannot be read, it returns the error of the read. Neither writes anything. The read takes about 0.27 ms, and a servo that does not answer blocks the call for one receive timeout per attempt.
- A value written with `STS_SetTargetSpeed` or `STS_SetTargetAcceleration` lasts only until the next move, which brings its own. To move slower for a while, give the lower limit with every move.
- After `STS_ERR_MODE`, `STS_ERR_CLOCK` or an argument error the servo got no move. After any other error it may have got it. A move to a position can simply be sent again. A step cannot, because the servo could move twice, and the registers do not tell: the goal register keeps the last step, also when that is done, and in step mode `STS_GetPresentPosition` returns the steps still to go, about 0 after the step and also without it. `STS_ERR_HARDWARE` means that the servo acknowledged the step and flags a fault. Before the next step, home the axis. After a step of about one turn or more that is the only way, because the place does not show whole turns. After a shorter one you can also find out where the axis is, if you read its place in position mode before you selected step mode and have counted the steps since:
  1. Wait for the time that the step takes and until the servo is at rest.
  2. Support a load and turn torque off. With torque left on, the change of mode releases the axis too: the servo turned torque off by itself (3 of 3).
  3. Select position mode with `STS_SetOperatingModeVerified` and go on only after `STS_OK`, or `STS_ERR_HARDWARE` while a fault is flagged: in step mode the next read would return about 0 instead of the place.
  4. Wait a few milliseconds, because it took up to 0.9 ms until the register showed the place. Then read it and compare it with the place before the step. If the flagged fault is the angle sensor (`STS_BIT_ERR_ANGLE_SENSOR` in `STS_REG_STATUS_ERROR`), the place is not reliable: do not send steps from it.
  5. Select step mode again in the same way, then turn torque on with `STS_SetTorqueEnableVerified`. In step mode torque on moved the shaft by at most 4 steps (15 tries, without load). Leave the support in place until the call returns `STS_OK`: before that nothing holds the axis.
  6. Send the steps from the place you read to the next place, not simply the next planned step: the last one may be missing, and the axis may have moved while it was free.

  After the change to position mode the goal register still holds the old step, which counts as a place there. The shaft did not go to it when the test turned torque on again 0.1 s after the change (3 of 3, with torque off before the change).
- As a broadcast a move returns `STS_ERR_INVALID_PARAM` and sends nothing, because no servo would answer about its mode.

The next move may be sent while the servo still moves. The bench compared the full call with a write of only what changes (the short write), 52 tries with each, 48 of them with something sent in mid-move: the same goal again up to every 2 ms, a goal that moves ahead at 600 steps/s, another goal, another limit, and in step mode a second step 0.4 s after the first. The acceleration was always 25, the limit between 300 and 1000. The way to the goal was the same with both: between paired tries the time for the same distance differed by up to 3 ms, the speed by up to 4 steps/s and the distance to the moving goal by up to 3 steps. The shaft came to rest 2 to 7 steps before the goal with the short write and 3 to 8 with the full call. That is no limit: the shaft stops where friction holds it, in the hardware suite up to 20 steps from the goal (see [Position tolerance](hardware-validation.md#position-tolerance)). Stops 7 or 8 steps before the goal came with both forms and also without anything sent in mid-move: 2 of 6 moves with a single short write, and with the same goal every 2 ms 1 of 24 moves with each form, all others 3 or 4. These moves had 1600 steps and a limit of 1000; 2 of the 6 and 20 of each 24 are from a second run. With a new goal every 50 ms even a single lost write would have been visible (calculated). None of about 100 full calls was lost. What follows from it:

- In position mode, sending limit and ramp again with every goal disturbed neither the way to the goal nor the stop.
- A new goal takes the place of the old one at once. One further on did not slow the shaft (8 of 8). Sent back at 1000 steps/s, the shaft first slowed down with the ramp and ran on for about 215 steps (8 of 8).
- A new step does not take the place of the old one. It is added to what is left of it (8 of 8, both steps in the same direction and with the same limit).
- Another limit counts at once. A higher one is reached with the ramp. A lower one brakes much harder than the ramp: from 1000 to 300 steps/s in about 0.05 s instead of 0.28 s (calculated from the 2.93 s that the next 900 steps took). Expect a jerk at the load.
- A goal that changes every 2 ms slows the start, with the full call and with the short write: from 0.7 s after the start on, the shaft was up to 133 steps behind it, against 95 with a new goal every 5 or 20 ms.

For goals that follow each other every few milliseconds the goal alone is enough in between: `STS_Write16(&servo, STS_REG_GOAL_POSITION, position)` is one packet instead of two, 0.30 ms on the bench instead of 0.63 ms. It lacks the checks of the full call:

- It sends any 16-bit value. Compare the position with 0 and `STS_MAX_POSITION` before it is converted: 65636 would go out as 100.
- It moves in the mode and with the limit and ramp that the servo holds at that moment. A servo that was without power has no limit, no ramp and no torque limit of yours, may be in step mode, where every goal is a step, and no error shows it. Send the full call first, after every error, after every pause, whenever the supply may have been off, as after an emergency stop, and from time to time in between. It does not bring the torque limit: set that before the full call.
- With several servos, retry one that does not answer less often: each full call to it waits as described above, and the others wait too.
- As a broadcast it reaches every servo on the bus. Each servo in position mode turns torque on and goes to that same place, at full speed if it has no limit. One in step mode takes the place as a step. Use it only if all of them are meant to go there, are confirmed in position mode and have their limit and ramp. Otherwise send each servo its own move.

If you write a limit or a ramp yourself, for goals sent alone, confirm the mode first, for example with `STS_SetOperatingModeVerified`: a servo that is still in speed mode takes the limit as a goal speed and turns the wheel, even if torque was off. No pause is needed after that: a limit or an acceleration sent 0 to 20 ms after the servo had acknowledged position or step mode was kept 384 of 384 times. Selecting the mode the servo is already in keeps both (8 of 8).

The three answers above come from one servo without load and without a fault flag. Not measured while the servo still moves: another ramp, another goal together with another limit in one call, and a step in the other direction or with another limit. Also not measured: torque on after a change from step to position mode that was made with torque on, other goal speeds and PWM values, a stop by broadcast, torque off for longer than about 1 s, in position and step mode torque on sooner than 0.1 s after a move was cut off, a change to another mode while the motor turns, whether every change with torque on turns torque off and clears both registers (from step to position mode torque was off in 3 of 3 tries, into speed mode the goal speed was cleared in 4 of 4), and any other servo model or firmware version.

**Why does entering PWM mode take two writes?**
Unlike goal speed, register 0x2C keeps its value through mode changes. Measured on the bench, a PWM of 300 written there in position mode stayed there, and in PWM mode the next torque-on write started the motor with it. It did so in all three runs, with torque off or on during the mode change, and ran until the test stopped it after 400 steps, about 0.2 s. The mode write alone moved nothing. `STS_SetOperatingMode` therefore writes 0 to 0x2C before it writes `STS_MODE_PWM`, and if that write fails it returns the error and leaves the mode alone. Selecting PWM mode again while the motor runs in it stops the motor; the 0 is a PWM command there, so it also turns torque on if it was off (2 of 2). Selected from another mode, PWM mode left torque off (6 of 6). With the clear in place, 300 left in 0x2C before the call reads 0 after it and torque on moved the servo at most 1 step, with the plain and the verified form. The other modes take one write. When speed mode is entered from another mode, the servo clears the goal speed itself: 500 in force before the change did not start the motor (0 of 12). An old goal position in 0x2A did not move the servo in position mode (0 of 6) or step mode (0 of 15).

The clear has limits. A raw `STS_Write8` to the mode register and `STS_SaveSetting` skip it. A broadcast gets no replies, so a servo that missed the clear goes unnoticed. The clear, the check of the lock and the mode write are separate transactions, so with several tasks on the bus a PWM command for the same servo must be kept from landing between them. A servo that loses power starts again with its own value in 0x2C: the tested servo reads 0 after a power-up, but Feetech's memory table lists 1000, full PWM. If PWM is the mode saved in the servo, `STS_SetTorqueEnable` clears that value too. The clear also erases a goal time written to 0x2C, and a PWM value stays there when PWM mode is left; 400-step position moves at speed 1000 took the same 406 ms with 0, 300 and 3000 in it.

The verified form confirms the 0 by reading it back before it writes the mode. In both forms a fault flag in the reply to the clear does not stop the mode change: the servo got the command and is reporting its state, as it can in reply to any other write. Measured on the bench with a voltage fault raised by lowering the servo's voltage limit below its supply, with voltage protection off and then on: all 600 writes to 0x2C, the mode register and torque enable read back as written. That shows the values were stored, not that the servo acted on each one, but the motor did run on a PWM value while the fault was flagged, for the 0.2 s it was watched, so a fault flag is no reason to expect a stopped motor. Other faults were not tried. The call returns the mode write's own result: `STS_ERR_HARDWARE` if the fault is still flagged then.

**Why is there no single set-target function?**
Each mode has its own command: `STS_SetTargetPosition`, `STS_SetTargetSpeed`, `STS_SetTargetPWM` and `STS_SetTargetStep`. A single function that picked the command from the servo's mode would do something else than its caller meant whenever the servo is not in the expected mode: the position and step commands write the same goal register, so an absolute position would become a relative move, or the reverse. With one command per mode the call says what is meant. The position and step commands read register 0x21 from the servo and refuse the move if the mode is another one. The driver keeps no record of the mode: a copy in the servo handle can differ from the servo, because a second handle for the same servo, a raw write to the mode register or a restart of the servo changes the servo and not the copy. An earlier `STS_SetTarget` wrapper chose the command from a mode field in the handle that `STS_SetOperatingMode` never updated; it was removed.

**Why are out-of-range targets rejected instead of clamped?**
A target above its command's maximum returns `STS_ERR_INVALID_PARAM` and nothing is sent. Clamping would return `STS_OK` for a command that was not carried out as requested: in step mode a relative move would be silently shortened, and in speed mode a miscalculated target would become full speed. A caller on production equipment needs to learn that its target was wrong. The limits are `STS_MAX_POSITION`, `STS_MAX_SPEED`, `STS_MAX_PWM` and `STS_MAX_STEP`.

**Why do commands take 32-bit values for 8-bit and 16-bit registers?**
The registers are 8 or 16 bits wide, but a range check has to see the value the caller computed. With a parameter as wide as the register, C converts a wider argument before the function runs: a target position of 65636 would arrive as 100, pass the check and be sent, and a new ID of 257 would arrive as 1. With a 32-bit parameter the function compares the whole value with the command's maximum, so both are rejected and nothing is sent. A negative value passed from a signed 32-bit variable converts to a value above every maximum and is rejected the same way. This covers the four target commands, acceleration, torque limit with its verified form, the new ID, the value of a setting to be saved, and the IDs given to `STS_Servo_Init` and `STS_Bus_Scan`. Torque enable accepts only 0 and 1 and rejects every other value, so no other value is taken as on.

Two cases are outside this rule. A value that does not fit in 32 bits is still converted by C before the call, so the function cannot see it. The raw `STS_Write8` and `STS_Write16`, with their verified forms, take a value as wide as the register they write.

The `mode` and `dir` parameters are 32-bit as well, and callers still pass the enum constants. As enum types their width was the compiler's choice: the Arm build stores these enums in one byte, so an integer 256 arrived as `STS_DIR_CCW`, or as position mode, before any check could see it. A direction has no safe value, so the speed, PWM and step commands reject any `dir` other than `STS_DIR_CCW` or `STS_DIR_CW` and send nothing; before, 2 was sent as CCW and 3 as CW. The service suite also runs built with one-byte enums, as on the target, so a test fails if these parameters go back to the enum types. A signed `int` variable passed as `dir` or `mode` draws a `-Wsign-conversion` warning when `-Wconversion` is on, as for the other 32-bit arguments, and a negative value is rejected.

An ID write sent as a broadcast renumbers every servo on the bus. `STS_SetID` rejects the broadcast ID 254 as a new ID and rejects a handle at 254 or 255. `STS_Write8`, `STS_Write16` and their verified forms reject any write that reaches the ID register, 0x05, including a 16-bit write at 0x04. Other broadcast writes, such as one setting for every servo, still go out.

## Configuration

**Why are using a setting and saving it two different calls?**
The servo uses a setting, a register below 0x28, as soon as it is written. Whether it also saves the value depends on its lock, register 0x37. With the lock closed (1), as after a power-up, the value lasts until the next power-up. With the lock open (0) the servo saves it too. A save takes time in which the servo does not answer, and it wears the memory. The driver therefore does not leave it to the state of the lock whether a write is a save:

- `STS_Write8`, `STS_Write16`, their verified forms and `STS_SetOperatingMode` never save a setting. Before they write one they read the lock and close it if it is open. If that fails, the setting is not sent and the error is returned. A broadcast gets no answer, so there the driver closes the lock every time.
- `STS_SaveSetting` saves one setting, and `STS_SetID` the ID. Only these two open the lock. They do so for a single write, read the value back and close the lock again, also after an error.
- No other write reaches the lock or the ID: it returns `STS_ERR_INVALID_PARAM` and sends nothing.

Feetech's register tables name two exceptions. The maximum torque (0x10) counts only from the next power-up on: on the bench the limit in use (0x30) did not follow it (0 of 2), and what happens at a power-up was not tried. `STS_SetTorqueLimit` sets the limit in use. The other exception was not tried at all: 128 written to torque enable (0x28) makes the present position 2048 and saves that; the tables do not say whether the lock matters. The driver sends it like any other write, without the checks of a save. If you use it, treat it as a save yourself: torque off, all motors at rest, one `STS_Write8` (not the verified form, which reads back at once), nothing sent for 500 ms, then torque off again, because it is not known what the register holds afterwards. `STS_Write8` may return `STS_ERR_TIMEOUT` although the servo did it. No call tells whether the new middle was saved: before you rely on it, switch the servo off and on with the shaft at rest and check that it still reads the same position.

To let a servo start in speed mode after every power-up (it changes to it at once too, and torque goes off, so support a load first):

```c
sts_result_t res = STS_SetTorqueEnableVerified(&servo, STS_TORQUE_DISABLE);  /* saving needs torque off */
if (res == STS_OK) {
    res = STS_SaveSetting(&servo, STS_REG_OPERATION_MODE, STS_MODE_SPEED);
}
```

Measured on the bench with torque off, from the write to its acknowledgement, in the first of two runs:

| Setting written | Acknowledged after | Writes |
| --- | --- | --- |
| Lock closed | 0.09 to 0.11 ms | 26 |
| Lock open, value saved already | 0.26 to 0.29 ms | 38 |
| Lock open, value to be saved | 2.1 to 2.2 ms or 37.7 to 40.5 ms | 44 and 54 |

Fast and slow saves came strictly in turn, 130 of each in both runs together. These times show what the servo saves. It was not switched off, so it is not checked that a saved value is there after a power-up and that one only in use is gone. Tried with the ID, the lower angle limit (two bytes), the LED setting, the P gain, the mode and the last setting (0x27):

- Only the setting that is written gets saved. Another one that was in use without being saved was never saved along (0 of 16). So every setting needs its own call.
- A value that is saved already is not saved again (0 of 38). One that is only in use is saved when it is written again with the lock open (42 of 42).
- A closed lock counts for the very next write. Settings sent to all servos 0.07 ms after it was closed, the gap that a Release build leaves on the STM32F103 at 72 MHz, were not saved although the lock had been open before (6 of 6), and neither were settings sent after 0.10 to 0.12 ms (8 of 8). A faster processor leaves less, which was not tried. Only a broadcast depends on this, because for a single servo the driver reads the lock back first.
- The driver's own functions did the same, in a Release build: 44 of 44 settings written with `STS_Write8`, `STS_Write16` and `STS_SetOperatingMode` or their verified forms were in use and not saved, 22 of them with the lock open before the call. After 28 of 28 calls of `STS_SaveSetting` the value was saved and the lock closed.

**Why does saving need torque off, and up to half a second?**
A servo that is saving answers only afterwards, so a stop can come too late. The driver waits for that answer, so meanwhile it cannot stop another servo on the bus either. `STS_SaveSetting` and `STS_SetID` therefore return `STS_ERR_TORQUE_ON` if torque is on. The other motors are up to you: bring them to rest first.

- Only the write that the servo saves may take 500 ms to be answered, every other one 10 ms as usual. The servo tested needed about 42 ms at most. The data sheet of the GD32F130, the microcontroller it probably has (it was not opened), allows 400 ms for an erase and guarantees 100,000 of them. So save a setting when you configure the servo, and never in a loop.
- If that write is not acknowledged, the driver sends nothing until the 500 ms are over, because a late answer would pass for the answer to a later command. Without this wait, a torque off returned `STS_OK` in a simulation although the servo had not got it.
- On the bench `STS_SaveSetting` took 3.8 to 3.9 ms or 39 to 42 ms (24 calls), and 2.0 ms for a value that was saved already (4 calls). If the servo stops answering it takes up to about 0.7 s (calculated, with two read retries).
- Nothing is saved while the servo flags a fault, and the call returns `STS_ERR_HARDWARE`. Only if the fault comes up during the call, the value may be saved all the same. A wrong voltage limit that causes the fault can still be put right: write the right one with `STS_Write8`, which may return `STS_ERR_HARDWARE` although the servo uses it, wait a few milliseconds until the fault is gone, then save it.
- On the bench the two functions refused 6 of 6 calls with torque on and 4 of 4 with a fault flagged, and neither the setting nor the ID had changed.

`STS_SaveSetting` takes the first register of a setting and knows which ones have two bytes. The second byte as an address is refused, and so is a value that does not fit, so half a setting cannot be saved. The sizes are from Feetech's register table for the ST3215. Only for the minimum start-up force (0x18) do the tables differ: two bytes, or one byte with the integral limit in 0x19. The driver saves 0x18 and 0x19 as one byte each, which is right in both cases. The baud rate (0x06) is refused as well: with another one the servo no longer hears this bus, not even the write that closes its lock.

**Why does `STS_SetID` change, check and save in one call?**
Because each of these steps can lose the servo if it is left out. The servo acknowledges a new ID from its old one and then answers only at the new one, so a lost acknowledgement leaves open where it is. A command to the wrong ID reaches nobody, or another servo: a motor that turns could not be stopped. The call therefore goes through these steps:

1. The servo has to answer at its old ID, with torque off. Connect only one servo with that ID, because all of them would take the new one.
2. Nothing may answer at the new ID, which is pinged twice. An answer that cannot be read counts too, and the call returns `STS_ERR_ID_IN_USE`.
3. The new ID is written with the lock closed: it is in use at once, but not saved.
4. The driver reads the ID register at the new and at the old ID, up to three times each, and points the handle at the one that answers.
5. The ID is saved. It does not change in this step, so a lost answer cannot lose the servo. After an error the driver looks for it once more, because a servo that has lost its supply starts again at the old ID.

After an error `servo->id` is the ID at which the servo answered last, and the same call can be repeated: a servo that uses the new ID already is then only saved. If neither ID answered, or if your microcontroller restarted during the call, the servo may be at the other ID. Make sure that it has its supply, and wait 0.5 s: a servo that is starting or saving does not answer yet. Then ping both IDs, point the handle at the one that answers, and repeat the call: the new ID may be in use without being saved. If both answer, these are two servos: point the handle at the old ID, and the call returns `STS_ERR_ID_IN_USE`. With the new ID in the handle it would return `STS_OK` for the other servo. A scan with `STS_Bus_Scan` stops at the first servo that it finds, which may be another one.

The driver's functions were also run against a simulated servo with one or two faults in a call, at every packet: a lost command, a lost answer, or a stray byte that ends the reception. In 4,812 different cases every fault hit something (with and without read retries, fast and slow saves, the lock closed and open). In all of them the handle had the servo's ID afterwards, and a second call succeeded.

On the bench `STS_SetID` took 31 to 66 ms for a change (3 calls), and 95 to 133 ms with two read retries (3 calls), because each ping at the free ID waits for its timeout. The new ID was saved each time. An ID that was only in use was saved by a call with that same ID (2 of 2).

## Known limitations

These are documented rather than resolved, and are listed here so that a reader evaluating the driver does not have to discover them from the source.

- **The command engine is not thread-safe.** Neither `sts_execute_command` (writes) nor `sts_execute_read` (reads and ping) takes a lock: there is no mutex around the shared `tx_buf` and `rx_buf`, and no bus-level locking. This is correct for the current single-threaded bare-metal use. RTOS use would require a per-bus lock around each whole driver call, because some calls send several transactions and nothing from another task may land between them (see the [porting guide](porting.md#thread-safety-and-bus-synchronisation)).
- **The STM32 port holds file-static state.** `s_huart`, the completion flags, and the byte count are file-scope statics, so the port supports one UART instance. Supporting a second bus would require moving that state into a per-bus context.
- **The transaction API is fully blocking.** Every call spins until completion, timeout, or error. There is no asynchronous or queued variant.
- **Sync Read and Sync Write are unimplemented.** The instruction codes are defined in the register map but the service layer has no corresponding commands, so multi-servo coordinated motion is not yet available.
- **The on-target test suite is tied to the STM32 HAL by its timing calls.** `Hardware_Tests/` calls `HAL_Delay` and `HAL_GetTick` directly for roughly fifty polling and delay operations. Apart from one diagnostic that prints a HAL error code, nothing else in the suite is MCU-specific, so routing timing through the `STS_Delay_ms` and `STS_GetTick_ms` hooks already declared in `sts_ports_stm32.h` would make the suite reusable across ports. `STS_GetTick_ms` serves as the driver's clock in the example application; `STS_Delay_ms` is currently unused.
