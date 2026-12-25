# Porting Guide

The core (`sts_protocol`, `sts_servo`, `sts_servo_cmd`) has no platform dependencies. Porting to a new MCU means supplying transport callbacks and a millisecond clock, and nothing else. `Lib/STS_Servo/Ports/sts_ports_stm32.c` is a worked reference implementation for STM32F103, except that its receive callback does not yet meet the contract (see the known exception under [Receive length and timeout behaviour](#receive-length-and-timeout-behaviour)).

## The contract

Four function-pointer types, declared in `sts_servo.h`:

```c
typedef sts_result_t (*sts_hal_transmit_t)(sts_bus_t *bus, const uint8_t *data, uint16_t len);
typedef sts_result_t (*sts_hal_receive_t) (sts_bus_t *bus, uint8_t *data, uint16_t len, uint32_t timeout_ms);
typedef sts_result_t (*sts_hal_flush_rx_t)(sts_bus_t *bus);
typedef uint32_t     (*sts_hal_get_tick_t)(void);
```

`transmit`, `receive` and the clock are required. `flush_rx` is optional; if left `NULL`, `STS_Bus_FlushRx` returns `STS_OK` and does nothing.

The three transport callbacks receive the bus handle, so platform state is reached through `bus->port_handle` rather than through globals. The core never dereferences `port_handle`; it is opaque and may be `NULL` if your transport does not need one.

What each callback must do:

- `transmit` sends the packet and starts a transaction. Bytes received before it, and the bytes it sends, are not part of the reply.
- `receive` copies the next `len` bytes of that transaction's reply into `data`, or fails. The engine calls it twice per reply (see [Receive length and timeout behaviour](#receive-length-and-timeout-behaviour)), and each call continues where the last one stopped.
- `flush_rx` discards everything received so far.
- The clock returns a free-running millisecond count (see [The clock](#the-clock)).

`receive` must never return the bytes `transmit` just sent. An echoed ping is itself a valid packet, so the engine would read it as a reply from a servo reporting a hardware fault, and an echoed 16-bit read as such a reply with a value in it. A half-duplex port whose transmitter disables the receiver cannot echo; a full-duplex adapter can. To check a port, ping an ID with no servo connected: a conforming port returns `STS_ERR_TIMEOUT`, an echoing one returns `STS_ERR_HARDWARE`.

### Wiring it up

`STS_Bus_Init` takes the three required functions and returns `STS_ERR_NULL_PTR` if one is missing. `flush_rx` and `max_read_retries` are assigned directly afterwards, because `STS_Bus_Init` zeroes the whole handle first:

```c
static sts_bus_t bus;

STS_Bus_Init(&bus, &huart2, MyPort_Transmit, MyPort_Receive, MyPort_GetTick_ms);
bus.flush_rx    = MyPort_FlushRx;  /* optional */
bus.max_read_retries = 2U;         /* reads and ping only; 0 = one attempt */
```

Assigning `flush_rx` before `STS_Bus_Init` has no effect: the init call clears it. `max_read_retries` accepts 0 to `STS_MAX_READ_RETRIES` (254); with 255 every transaction, read or write, returns `STS_ERR_INVALID_PARAM` and sends nothing. The engine makes one attempt for every write, because it cannot tell a lost command from a lost acknowledgement; the verified torque-enable, operating-mode and torque-limit functions (`STS_SetTorqueEnableVerified` and the others in `sts_servo_cmd.h`) read the register back and re-send it once if the read-back differs or fails. If the command was sent and the call fails, the outcome is unknown; argument errors send nothing, and `STS_ERR_CLOCK` means the write was not sent (when selecting PWM mode or turning torque on, the 0 before it may have been). Read the register back where it matters.

## The clock

The servo can drop a goal, speed or acceleration write that another write follows within about 1 ms (see [design decisions](design-decisions.md#transactions)). After a write that touches registers 0x29 to 0x2F, the driver therefore holds the next write to that servo back until the clock has advanced by `STS_WRITE_GAP_MS` (2). What the clock must do:

- Count milliseconds in steps of 1. A clock that jumps by 2 ms or more at a time, such as one derived from a 100 Hz RTOS tick, can end the gap too early.
- Never go back, except to wrap from `0xFFFFFFFF` to 0. A counter that wraps earlier, or a time of day that is corrected while the machine runs, can end a wait at once.
- Run whenever a write is sent.

On STM32, `HAL_GetTick` fits directly, as long as interrupts are enabled and the driver is not called from an interrupt handler. SysTick has the lowest priority (15), so the count stands still in every handler, and the STM32 port needs the same count to time out a lost reply. With the interrupt priorities this project sets, this is what happens (from a host simulation of the port, not tried on the board):

| Driver called | What happens |
| --- | --- |
| With interrupts disabled, or from a handler of priority 0 or 1 | A call that reaches `transmit` never returns: it waits for the DMA and USART2 interrupts, which have priorities 0 and 1. A write that has to wait for the gap is refused before that, unless it turns torque off. `STS_SetTorqueEnable` with 1, the position and step moves, `STS_SetID`, `STS_SaveSetting` and the writes to a setting read first, so they do not return here either. |
| From a handler of priority 2 to 15 | The call returns if the servo answers, so a quick test passes. A write that has to wait for the gap is refused, or sent late if it turns torque off, as described next. In speed and PWM mode `STS_SetTorqueEnable` with 1 contains such a write and returns `STS_ERR_CLOCK`. Torque is then on and the motor stops or stays at rest, unless that servo got another motion write in the same handler or less than 2 ms before it: then the 0 is refused as well, and a motor that turns keeps turning. If a reply is lost, the call never returns. |

If the clock does not advance while a write has to wait, the driver gives up after `STS_CLOCK_MAX_POLLS` (100000) clock reads and returns `STS_ERR_CLOCK` without sending the write. A write of 0 to torque enable is sent anyway, after the same wait. Every write that has to wait takes this time again, including a repeated torque off. Measured at 72 MHz with a stopped clock, it is 0.05 s with the driver compiled at `-Os`, as in a Release build, and 0.1 s in a Debug build. A working clock must advance 2 ms within that many reads, which it does unless one read takes less than about 20 ns; a build for a faster processor can define a larger value.

The wait polls the clock and does not yield. The driver waits in the same way after a save that was not acknowledged, until 500 ms after the write: up to half a second if a disturbance ended the reception early, hardly at all after a timeout. With a stopped clock it goes on after `STS_CLOCK_MAX_POLLS` reads there, and returns the error of the save. The driver needs no delay function. Your own `receive` also needs some way to enforce `timeout_ms`, and how you obtain it is up to you. If it uses the same clock, as the STM32 port does, a lost reply is never timed out while that clock stands still.

`sts_ports_stm32.h` declares two timing functions:

```c
void     STS_Delay_ms(uint32_t ms);
uint32_t STS_GetTick_ms(void);
```

The example application passes `STS_GetTick_ms` to `STS_Bus_Init` as the clock. Nothing calls `STS_Delay_ms`, and it is not part of the porting contract.

Both could serve the on-target tests. The on-target suite in `Hardware_Tests/` performs roughly fifty delay and tick operations against the STM32 HAL directly, and that is effectively the only thing tying the suite to this MCU: apart from a single diagnostic line that prints a HAL error code, it otherwise talks only to the driver API. Routing those calls through the two hooks would let a new port reuse the integration tests and the instrumented stress runner as-is instead of rewriting them. That work is not done yet and is tracked on the roadmap.

## Buffer ownership and lifetime

The bus handle owns both buffers: `tx_buf` and `rx_buf`, each `128` bytes (`STS_MAX_TX_BUFFER` and `STS_MAX_RX_BUFFER`). The core never allocates.

- The `data` pointer passed to `transmit` points into `bus->tx_buf`.
- The `data` pointer passed to `receive` points into `bus->rx_buf`.
- TX must finish using `data` before `transmit` returns. The STM32 port waits for UART transmit completion.
- The engine clears `rx_buf` before every `transmit` and not again during the transaction, so a port may receive straight into `rx_buf` from the moment `transmit` starts. The STM32 port does this: it arms RX DMA into `rx_buf` inside `transmit`, so reception continues after that callback returns. `receive` waits for completion or aborts reception on failure.

**Current integration limitation:** commands that skip `receive` leave the STM32 port's RX operation armed until an interrupt or the next transmit aborts it, so the bus must remain alive during that interval.

`sts_bus_t` is self-contained, so it can be a static or stack object with no further setup. It takes 364 bytes on a 32-bit Arm MCU.

## Receive length and timeout behaviour

The engine performs a two-stage receive per transaction:

1. **Stage 1** requests exactly `STS_PKT_FIXED_TOTAL` (4) bytes into `rx_buf`: two header bytes, ID, and the length field.
2. The engine adds the four header bytes to the length field. That total must equal the caller's `expected_rx_len` and be at most `STS_MAX_RX_BUFFER` (128). Otherwise the attempt returns `STS_ERR_MALFORMED` and calls `flush_rx`; a read then retries if attempts remain.
3. **Stage 2** requests `packet_len_field` further bytes into `&rx_buf[4]`.

Each stage must receive exactly `len` bytes into `data`, or fail.

**Known exception:** the STM32 port does not meet this yet. It captures the whole reply into `bus->rx_buf` by DMA, ignores `data` and `len`, and returns `STS_OK` on both stages once at least four bytes have arrived. A reply cut short can therefore reach the parser with bytes that never arrived; because the engine clears `rx_buf` before each transmit, those bytes read as zero rather than as an earlier reply. The planned rewrite of the port's receive path removes this exception.

`timeout_ms` is supplied per command and defaults to `STS_DEFAULT_TIMEOUT_MS` (10 ms). When a servo saves a setting or its ID, it is `STS_SAVE_TIMEOUT_MS` (500 ms) for that one write, so do not cap it: the servo stays silent until the value is saved. Return `STS_ERR_TIMEOUT` when it expires. A read retries after a timeout; a write returns it.

## Half-duplex turnaround

The core has no concept of bus direction. Turnaround is entirely the port's responsibility, and it must be complete before `transmit` returns, because the engine calls `receive` immediately afterwards with no delay in between.

A port for a single-wire bus must therefore, inside `transmit`:

1. Drive the line for transmission.
2. Send the packet.
3. Wait for the final stop bit to leave the shift register, not merely for the DMA or FIFO to drain.
4. Release the line and enable reception.
5. Arm the receiver before returning, so that a fast servo response is not missed.

The STM32 port does this by keeping PA2 in alternate-function open-drain and switching UART direction through TE/RE, waiting on the UART `TC` flag before enabling RX, then arming RX DMA and enabling the IDLE interrupt. Variable-length responses are framed by the IDLE line: the DMA is armed for the full buffer, and the byte count is recovered from the DMA counter when the line goes idle.

There is no per-packet GPIO reconfiguration or timed flush between TX and RX. The single SR/DR clear before a new transmission, the `uart_drain_rx` error-recovery routine, and the optional `STM32_UART_FlushRx` callback remain. The command engine calls that callback before read retries and after an unexpected response length.

The half-duplex configuration does not enable an STM32 internal pull-up. Fit **1.5 kOhm from PA2/DATA to 3.3 V** for the tested **1 Mbaud, 8N1** configuration. The latest report supersedes the earlier report of resistor-free operation: removing the external pull-up caused complete communication failure on this bench, despite the servo's measured weak idle bias. The failure mechanism is unresolved. Two 200-run campaigns passed with the resistor fitted; see [hardware validation](hardware-validation.md#current-af-open-drain-port) for measurements and remaining electrical evidence gaps.

If your transport uses an external direction-switching adapter, arm reception *before* transmitting instead; the adapter may flip direction the instant the last byte goes out. The STM32 port takes this branch when configured for full duplex.

### Current receive-timing limitations

The half-duplex path enables the receiver before starting RX DMA. This leaves a short setup window before DMA can service incoming bytes. The latest tests establish operation at the tested response timing, not a bound on the minimum response delay the port can support.

`USART2_IRQHandler` also checks the IDLE status flag without checking whether the IDLE interrupt is enabled. If IDLE is pending when another UART source triggers the handler, the IDLE callback can run outside the intended receive window. These are review findings in the current implementation; the AF_OD/comment update does not change their behavior.

[Issue #10](https://github.com/grish98/Feetech_Stm32/issues/10) tracks further receive-state hardening in Phase 2. The current IDLE callback dereferences `hdmarx` without a receive-armed guard and calls `HAL_UART_AbortReceive` in interrupt context, while thread-side paths also abort and reset HAL state. The planned work verifies HAL abort behavior, moves abort/cleanup to thread context, protects shared state against ISR interleaving (including already-pended interrupts), adds DMA/receive-armed guards, and standardizes both wiring paths on DMA-before-IDLE arming. The full-duplex path currently enables IDLE before starting DMA. These changes and their campaign gate remain pending.

Phase 3 will replace the blocking error drain with bounded register-level recovery and review whether the post-TX `TC` check is redundant. The existing drain permits up to 32 blocking receive calls with a 2 ms timeout each, but exits on the first unsuccessful call; this does not imply a fixed 64 ms delay. Phase 1 bench success does not establish that these software concerns are resolved. Adapter runtime validation remains separately tracked in [#9](https://github.com/grish98/Feetech_Stm32/issues/9).

## Error-code mapping

Return these from the callbacks. The right-hand column is what the engine does with each.

| Code | Meaning | Engine behaviour |
| --- | --- | --- |
| `STS_OK` | Operation completed | Proceeds to the next stage |
| `STS_ERR_TX_FAIL` | Transmission failed at the hardware level | A read retries if attempts remain; a write returns it |
| `STS_ERR_RX_FAIL` | Reception failed, or the response was too short | A read retries if attempts remain; a write returns it |
| `STS_ERR_TIMEOUT` | No response within `timeout_ms` | A read retries if attempts remain; a write returns it |
| `STS_ERR_NULL_PTR` | `bus` or `data` was `NULL` | Returned at once: the fault is a caller bug |

Codes the port should **not** invent: `STS_ERR_HARDWARE`, `STS_ERR_CHECKSUM`, `STS_ERR_MALFORMED`, and `STS_ERR_ID_MISMATCH` are produced by the protocol layer from packet content. A transport that returns them would misreport a wiring fault as a servo fault. Only `STS_ERR_HARDWARE` from `transmit` or `receive` is caught: the engine turns it into `STS_ERR_RX_FAIL`, because it would count as an answer from the servo. `STS_ERR_CLOCK` is the engine's own: it tells the caller that a write was not sent. `STS_ERR_VERIFY`, `STS_ERR_MODE`, `STS_ERR_TORQUE_ON` and `STS_ERR_ID_IN_USE` belong to the commands above it.

Any result other than `STS_OK` or `STS_ERR_HARDWARE` on the final attempt increments `bus->hard_failures`. A write refused with `STS_ERR_CLOCK` was never attempted and raises no counter, so a stopped clock shows only in the return codes. Keeping the mapping accurate is what makes the reliability counters meaningful.

## Thread safety and bus synchronisation

The command engine is not thread-safe. Its two entry points, `sts_execute_command` (writes) and `sts_execute_read` (reads and ping), share `tx_buf` and `rx_buf` across all servos on a bus with no locking, so two concurrent transactions on one bus will corrupt each other. The parser being stateless does not change this; the buffers are the shared resource.

For an RTOS port, hold a per-bus mutex around each whole driver call, instead of in the two entry points. If they keep a lock of their own, the mutex must be recursive. Position and step moves, torque on, every write to a setting (registers below 0x28, the mode included), `STS_SaveSetting`, `STS_SetID` and the verified functions send several transactions, and nothing from another task may land between them:

- A torque off from another task that gets in between is undone by the last write, although both calls return `STS_OK`.
- If another task selects position or step mode and sets a speed limit in between, torque on can overwrite that limit with 0. A mode set in between can be overwritten by the mode that the interrupted call selects.
- A mode that another task selects between the mode read and the move is not noticed: in speed mode the move turns the wheel, and in position mode a step is a place.
- While `STS_SaveSetting` or `STS_SetID` has the servo's lock open, a setting that another task writes would be saved. Or it closes the lock, and the save returns `STS_OK` although nothing was saved.

The mutex does not make torque off a lock: a goal, speed or PWM that a task sends after another task's torque off turns torque on again and moves the motor. Preventing that is up to the application, for example with a stop flag that is set before the torque off and that each task checks after it has taken the mutex.

A write that has to wait for the gap holds the mutex for up to 2 ms longer, or, if the clock has stopped, until the wait gives up (see [The clock](#the-clock)). `STS_Bus_Scan` is one call too: it holds the mutex for one receive timeout per absent ID and attempt, 2.5 s or more for the whole range. If a motor may have to be stopped meanwhile, scan one ID per call. `STS_SaveSetting` and `STS_SetID` hold it for up to 0.7 s and about 1 s if the servo stops answering (with up to two read retries), so call them only while every motor on the bus is at rest, and let a watchdog allow for that time.

The STM32 port additionally keeps its UART state in file-scope statics, so it supports exactly one bus instance. A port supporting several buses must move that state into a per-bus context reached through `port_handle`.

## Bringing up a new MCU

1. **Configure the UART**: 1 Mbaud, 8 data bits, no parity, 1 stop bit. Confirm the baud rate error at your clock is within tolerance before suspecting the driver.
2. **Implement `transmit` and `receive`.** Start with the simplest blocking implementation; correctness first, DMA later.
3. **Implement `flush_rx`** if your peripheral latches error flags that survive an aborted read. It is called before each read retry and after an unexpected response length.
4. **Supply the clock.** Check that it advances by 1 every millisecond; see [The clock](#the-clock).
5. **Wire up the bus** as shown above, with `max_read_retries = 0` initially so failures surface immediately rather than being masked by retries.
6. **Ping a known ID.** `STS_servo_ping` is the smallest complete transaction: it exercises framing, transmit, both receive stages, and parsing. Treat only `STS_OK` or `STS_ERR_HARDWARE` as a confirmed response from that servo; `STS_ERR_HARDWARE` still counts, because the servo answered and merely reported an internal fault.
7. **Scan for the servo** with `STS_Bus_Scan` if the ID is unknown. It pings each ID in a range once and stops at the first `STS_OK` or `STS_ERR_HARDWARE`. A ping is a read, so it is retried up to `max_read_retries` times, and the callback receives each ID's final result. With 0, a noise burst on the only reply hides that servo; with 1, as the example app uses, every absent ID costs two receive timeouts. No other result counts as a hit. Log each ping through the callback during bring-up.
8. **Run the integration suite** (`STS_RunIntegrationTests`) once single transactions work, then a stress campaign. Note that the suite currently calls the STM32 HAL for its timing, so reusing it on another MCU means substituting those calls first. Watch `total_retries` and `hard_failures` rather than only the pass and fail counts: a port that works but retries constantly is a port with a marginal turnaround.
