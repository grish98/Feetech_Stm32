# Feetech STS Servo Driver (STM32)

A portable, dependency-free C11 core for **Feetech STS series smart servos** over half-duplex UART. The project includes an STM32F103 hardware port using DMA-driven half-duplex UART with IDLE-line reception. The project has 576 host unit tests in CI, which also builds the STM32 firmware. The current AF open-drain port has completed 304,227 live transactions with zero retries or hard communication failures on the tested single-servo bench, separately from 390,385 historical transactions.

[![CI - Feetech Driver](https://github.com/grish98/Feetech_Stm32/actions/workflows/ci.yml/badge.svg)](https://github.com/grish98/Feetech_Stm32/actions/workflows/ci.yml)
[![Latest version](https://img.shields.io/github/v/tag/grish98/Feetech_Stm32?sort=semver)](https://github.com/grish98/Feetech_Stm32/tags)

**Quick links:** [API documentation](https://grish98.github.io/Feetech_Stm32/) | [Hardware validation](docs/hardware-validation.md) | [Design decisions](docs/design-decisions.md) | [Porting guide](docs/porting.md) | [Engineering postmortem](https://github.com/grish98/Feetech_Stm32/issues/8)

---

## Status

- **Protocol and service core**: implemented and covered by **409 passing host unit tests** using Unity and CTest, gated in CI alongside a Cppcheck static-analysis pass. CI also builds the STM32 firmware in Debug and Release.
- **STM32F103 port**: validated across four historical on-target campaigns totalling **390,385 transactions with zero retries and zero hard failures**. Full per-campaign figures and methodology are in [docs/hardware-validation.md](docs/hardware-validation.md).
- **Port simplification**: PA2 now stays in AF open-drain mode, removing per-packet GPIO switching and the unused scope marker.
- **Latest bench report**: two complete AF_OD campaigns passed **400 runs and 12,800 individual tests**, recording **304,227 transactions with zero retries or hard communication failures**. The tested configuration uses **1.5 kOhm from PA2/DATA to 3.3 V at 1 Mbaud, 8N1**; removing the resistor caused communication failure. Direction-separated captures measured approximately **195 ns command rise time** and **5 ns reply rise time**. See [hardware validation](docs/hardware-validation.md#current-af-open-drain-port).
- **In progress**: Phase 1 electrical evidence closure (settled-low voltage and receiver-threshold margin), Phase 2 receive-state hardening, and Phase 3 cleanup under [#10](https://github.com/grish98/Feetech_Stm32/issues/10). Full-duplex adapter re-validation remains in [#9](https://github.com/grish98/Feetech_Stm32/issues/9). Current receive-timing limitations are documented in the [porting guide](docs/porting.md#current-receive-timing-limitations).

An intermittent test failure was traced to state persisting between test runs rather than the initially suspected bus EMI. The investigation and supporting campaign logs are documented as an engineering postmortem in **[issue #8](https://github.com/grish98/Feetech_Stm32/issues/8)**. The full hardware bring-up was merged in **[PR #11](https://github.com/grish98/Feetech_Stm32/pull/11)**.

---

## Features

- **Noise-resilient parsing**: a sliding-window parser resynchronises after malformed data, false headers, and partial packet fragments
- **Zero heap allocation**: all API buffers are caller-provided, making memory ownership explicit and keeping the core usable on targets without a heap
- **HAL-agnostic core**: injected function pointers for the UART and a millisecond clock decouple servo logic from the MCU
- **Write spacing**: the servo can silently drop a goal, speed or acceleration write that another write follows within about 1 ms; the driver [keeps the gap](docs/design-decisions.md#transactions) itself
- **No start at torque on**: in speed and PWM mode the servo keeps its old goal through a torque off, so `STS_SetTorqueEnable` [sets it to 0 first](docs/design-decisions.md#operating-modes). Send the speed or PWM after torque on; a broadcast torque on is refused
- **One write per move**: position and step moves carry [speed limit and ramp with the goal](docs/design-decisions.md#operating-modes), so a setting that got lost cannot turn into a move at full speed; a servo in another mode is left alone
- **No accidental save**: a setting is used without being saved, whatever the state of the servo's lock; [saving one is a call of its own](docs/design-decisions.md#configuration), and so is a new ID, which is checked before it is saved
- **Instrumented bus**: per-transaction counters for transactions, retries, retry-saves, and hard failures support regression testing, hardware validation, and fault analysis
- **Granular error reporting**: separate result codes distinguish validation, protocol, transport, timeout, and device faults; a servo that flags a fault [can still be read](docs/design-decisions.md#transactions)
- **Portable**: written in C11 with fixed-width types; no platform-specific dependencies in the core
- **Broad command coverage**: position, speed, acceleration, PWM, step, torque, telemetry, settings, and ID control, with verified variants for torque enable, operating mode, and torque limit
- **576 host unit tests** (Unity/CTest), 40 of them self-tests of the scripted test transport, 8 of the example application's start-up and 23 of the hardware suite's run accounting, plus an on-target hardware integration and stress suite

---

## Architecture

Three layers, each independently testable:

**Protocol layer** (`sts_protocol`): stateless packet framing, checksum, and response parsing. It holds no knowledge of hardware or servo state, and each parse call has no shared parser state. Synchronisation of shared bus access remains the responsibility of the service or application layer.

**Service layer** (`sts_servo`, `sts_servo_cmd`): HAL-agnostic servo management built on the protocol layer. Handles bus wiring, servo handles, and all transactions through one command engine: writes make a single attempt (`sts_execute_command`), and reads and ping retry up to `max_read_retries` times (`sts_execute_read`). Both update the transaction and failure counters; only the read path counts retries and retry saves. Platform UART and clock are injected as function pointers via `sts_bus_t`, so the core has no MCU dependency. The command set (`sts_servo_cmd`) provides motion control, telemetry reads, and configuration built on the register-access primitives.

**Port layer** (`Ports/sts_ports_stm32.c`): the STM32F103 transmit, receive, and flush callbacks and the millisecond clock: DMA transfers with IDLE-line variable-length reception, direct-wired half-duplex turnaround, and bounded error recovery. Its receive callback does not yet meet the transport contract; the porting guide names this as a [known exception](docs/porting.md#receive-length-and-timeout-behaviour). Implementing the transport callbacks and supplying a millisecond clock ports the core to another MCU, with this file as a worked reference; see the [porting guide](docs/porting.md).

---

## Hardware Validation

The STM32F103 port is exercised by an on-target integration suite (`Hardware_Tests/`) over SEGGER RTT, covering protocol validation, position, speed and acceleration control, the torque state machine, mode changes, and moving-status semantics. An instrumented stress runner drives repeated campaigns and reports pass, skip and fail counts, a per-test failure histogram, quiescence-gate activation, and bus-counter deltas.

| Campaign | Runs | Transactions | Retries | Hard failures |
| --- | ---: | ---: | ---: | ---: |
| Baseline | 100 | 67,801 | 0 | 0 |
| Intermediate | 30 | 19,269 | 0 | 0 |
| Final | 200 | 152,980 | 0 | 0 |
| Flush removal | 200 | 150,335 | 0 | 0 |
| **Total** | **530** | **390,385** | **0** | **0** |

These historical figures cover the earlier GPIO-switching port, with the timed turnaround flush removed for the fourth campaign. The current AF_OD results are kept separate because they describe a different electrical configuration:

| AF_OD campaign | Runs passed | Individual tests passed | Transactions | Retries | Hard failures |
| --- | ---: | ---: | ---: | ---: | ---: |
| Rise-time capture | 200/200 | 6,400/6,400 | 152,140 | 0 | 0 |
| Fall-time capture | 200/200 | 6,400/6,400 | 152,087 | 0 | 0 |
| **Total** | **400/400** | **12,800/12,800** | **304,227** | **0** | **0** |

The [Phase 1 report](https://github.com/grish98/Feetech_Stm32/issues/10#issuecomment-5740164455) records a passed functional non-regression gate. Electrical evidence closure and subsequent software phases remain pending.

These figures characterise one bench configuration: a single MCU, servo, cable, and environment. They are direct observations, not a general reliability claim for the design. Methodology, per-campaign conditions, and the oscilloscope work that retracted an earlier transient hypothesis are documented in **[docs/hardware-validation.md](docs/hardware-validation.md)**.

---

## Selected Design Decisions

**Why are hardware errors on ping treated as online?**
`STS_ERR_HARDWARE` means the servo responded, so communication succeeded. The fault lies in the servo's internal state, such as overtemperature or overload, rather than the bus. Marking the servo offline in this case would be incorrect. Hardware error semantics belong in a higher application layer that has the context to make recovery decisions.

**Why a centralised command engine?**
All service layer transactions route through one command engine: `sts_execute_command` for writes and `sts_execute_read` for reads and ping. Both share one attempt function, so TX framing, RX receive, and response parsing live in one place, and the retry policy and the bus counters live in one module. That module is the one point of change for future work such as asynchronous IO. A mutex for an RTOS belongs around each whole driver call (see the [porting guide](docs/porting.md#thread-safety-and-bus-synchronisation)).

**Why caller-provided buffers?**
Dynamic allocation can introduce variable latency, fragmentation, and runtime allocation failures. Caller-provided API buffers make memory ownership and capacity explicit while keeping the core usable on targets without a heap.

The full set, including the operating-mode and direction-encoding semantics, is in **[docs/design-decisions.md](docs/design-decisions.md)**.

For receive ring buffer setup, recovery and implementation rationale, see
**[Ring buffer design](docs/ring-buffer.md)**.

---

## Usage Example

The example below shows the injection contract with a minimal blocking transport. The production STM32 port in `Ports/sts_ports_stm32.c` supplies the same callbacks over DMA with IDLE-line half-duplex reception; its receive callback does not yet meet the contract (a [known exception](docs/porting.md#receive-length-and-timeout-behaviour)). Full API documentation is published at **[grish98.github.io/Feetech_Stm32](https://grish98.github.io/Feetech_Stm32/)**.

```c
#include "sts_servo.h"
#include "sts_servo_cmd.h"

/* 1. Implement your platform transport functions */
sts_result_t my_uart_tx(sts_bus_t *bus, const uint8_t *data, uint16_t len) {
    UART_HandleTypeDef *huart = (UART_HandleTypeDef *)bus->port_handle;
    __HAL_UART_CLEAR_OREFLAG(huart);   /* drop a byte left over from a late reply (STM32F1/F4 HAL) */
    (void)HAL_HalfDuplex_EnableTransmitter(huart);   /* single wire: receiver off while sending, so no echo */
    HAL_StatusTypeDef tx = HAL_UART_Transmit(huart, data, len, 10);   /* returns after the last stop bit */
    (void)HAL_HalfDuplex_EnableReceiver(huart);
    return (tx == HAL_OK) ? STS_OK : STS_ERR_TX_FAIL;
}

/* Distinguish a silent bus from a transport fault; reads retry both, but only
   the caller can tell them apart afterwards. */
sts_result_t my_uart_rx(sts_bus_t *bus, uint8_t *data, uint16_t len, uint32_t timeout_ms) {
    UART_HandleTypeDef *huart = (UART_HandleTypeDef *)bus->port_handle;
    switch (HAL_UART_Receive(huart, data, len, timeout_ms)) {
        case HAL_OK:      return STS_OK;
        case HAL_TIMEOUT: return STS_ERR_TIMEOUT;
        default:          return STS_ERR_RX_FAIL;
    }
}

/* 2. Initialise the bus and servo handles */
sts_bus_t   bus;
sts_servo_t servo;

STS_Bus_Init(&bus, &huart2, my_uart_tx, my_uart_rx, HAL_GetTick);  /* the clock spaces out motion writes */
bus.flush_rx         = NULL;  /* optional: supply one to drain stale RX before read retries */
bus.max_read_retries = 2U;    /* reads and ping only; the engine never retries a write (see the Verified writes functions) */

STS_Servo_Init(&servo, &bus, 0x01);

/* 3. Ping to confirm the servo is online */
if (STS_servo_ping(&servo) == STS_OK) {
    /* servo.is_online == STS_ONLINE */
}

/* 4. Drive the servo. Every call returns a result code; a short chain keeps the
      first failure rather than overwriting it. */
sts_result_t res = STS_SetOperatingMode(&servo, STS_MODE_POSITION);
if (res == STS_OK) { res = STS_SetTorqueEnable(&servo, 1); }
if (res == STS_OK) { res = STS_SetTargetPosition(&servo, 2048, 1000, 50); }   /* position, speed limit, acceleration */

if (res == STS_ERR_TIMEOUT) {
    /* Nothing answered: check wiring, servo ID, and baud rate. */
} else if (res == STS_ERR_HARDWARE) {
    /* The servo replied but reports a fault, such as overload or overtemperature.
       Communication is intact, so this is a servo-state problem, not a bus problem.
       Reads still return their value; STS_REG_STATUS_ERROR tells which fault it is. */
}

/* 5. Read telemetry */
uint16_t pos  = 0U;
uint8_t  temp = 0U;
STS_GetPresentPosition(&servo, &pos);
STS_GetPresentTemperature(&servo, &temp);

/* 6. Read the bus counters at any time */
uint32_t failures = bus.hard_failures;
```

---

## Building and Testing

### Versioning

GitHub tags are the source of project versions; the badge above follows the latest tag automatically. On a push to `main`, CI creates the next tag once host tests, static analysis and both firmware builds (Debug and Release) pass: `v0.1` for the first merge with this workflow, then `v0.2`, `v0.3`, and so on. Feature branches and pull-request checks do not create tags. Re-running CI for an already tagged commit keeps its existing version; superseded main commits are skipped. Documentation deployment waits for the same checks but does not gate tagging.

Tags remain attached to their original commits. There are no manually maintained per-file version numbers, and dependency/tool versions are independent of the project version.

The library uses CMake with a dual-target build system. Host tests run on the development machine with a native compiler, so no hardware is required. The ARM firmware target is selected automatically when an `arm-none-eabi` toolchain is configured.

### Prerequisites

- CMake 3.22+
- A C11 compiler (GCC or Clang)
- CTest (included with CMake)

### Build and run tests

```bash
cmake -B build_native
cmake --build build_native --config Debug
ctest --test-dir build_native -C Debug --output-on-failure
```

All 576 tests should pass across six suites: 41 in the protocol layer, 408 in the service suite (368 for the service and command layers and 40 self-tests of the scripted test transport), 54 in the receive ring buffer, 42 in the circular DMA sampler, 23 for the hardware suite's run accounting, and 8 for the example application's start-up, built on the host with the HAL, RTT and port faked. A seventh CTest entry runs two tests that must fail, to prove the scripted transport can fail a test; CTest reports it as passed only when both fail. An eighth entry runs the service suite again, built with one-byte enums as the Arm compiler builds the firmware. The `--config` and `-C` flags are required by multi-config generators such as Visual Studio and are ignored by single-config generators such as Ninja and Unix Makefiles.

### What CI checks

A failure in any of these blocks the version tag and the documentation deployment.

- **Warnings are errors.** Project sources build with `-Wall -Wextra -Wpedantic -Wshadow -Wconversion` on the host and in both firmware builds. Vendor and generated firmware code (HAL, CubeMX output, SEGGER RTT) keeps its own flags, and Unity is built with warnings off. `-DSTS_WARNINGS_AS_ERRORS=OFF` turns the errors back into warnings, for a compiler the project has not been built with.
- **Static analysis.** Cppcheck runs over the library, the port, the example application, the hardware tests and the host tests.
- **Test registration.** A script checks that every host test function is named in a runner, because a test left out of its runner never runs and never fails.
- **Sanitizers.** The host tests run a second time under the address and undefined-behaviour sanitizers (`-DSTS_SANITIZE=ON`).
- **Coverage floor.** Line coverage of the library sources by the host tests may not fall below 98% (`-DSTS_COVERAGE=ON`, measured with gcovr).

### Run the CI jobs locally

`tools/ci-local/` holds a [Docker](https://www.docker.com/) image that runs the workflow's build and test jobs before a push. It carries the packages those jobs install and the same pinned Arm toolchain.

```bash
docker build -t feetech-ci-local tools/ci-local
docker run --rm -v "$PWD:/repo:ro" feetech-ci-local
```

The run clones the repository at `HEAD`, applies the working tree's uncommitted changes, and executes the `run:` steps of `.github/workflows/ci.yml` from that tree. It exits non-zero if a job fails. Untracked files are left out, as they would be from a commit, and the run lists the untracked paths. Job names after the image name select jobs; with none, every job without an `if:` condition runs. Add `-v <folder>:/out` to keep each step's log.

Steps that only prepare GitHub's runner are not executed: actions, steps with an `if:` condition, steps that run `apt-get`, and steps that use `RUNNER_TEMP` or `GITHUB_PATH` (the toolchain installation). The run instead checks that the image holds every package those steps install and was built with the workflow's toolchain checksum, and fails the job otherwise. GitHub's runner is a different image with other software on it, so a local pass does not replace the CI run.

With no job names, the run ends with one job CI does not have, `local-python-checks`, which can also be selected by name: [Ruff](https://docs.astral.sh/ruff/) and [Pyright](https://microsoft.github.io/pyright/) in standard mode over the Python under `tools/`, with their settings in `pyproject.toml`. Pyright reports no error when it finds no files, so the job also fails unless Pyright analysed every Python file in the tree.

On Windows, mount `"${PWD}:/repo:ro"` in PowerShell. In Git Bash, mount `"$(pwd -W):/repo:ro"` and prefix the command with `MSYS_NO_PATHCONV=1`.

### Build the API documentation

Requires [Doxygen](https://www.doxygen.nl/). CI publishes the same output to GitHub Pages on each push to `main`, once the host tests, static analysis and firmware builds pass.

```bash
cmake --build build_native --target docs
```

Generated HTML is written to `build_native/html/index.html`.

---

## Protocol Summary

The Feetech STS protocol is a binary half-duplex UART protocol. Every packet follows this structure:

| Byte(s) | Field       | Description                                    |
|---------|-------------|------------------------------------------------|
| 0–1     | Header      | Always `0xFF 0xFF`                             |
| 2       | ID          | Servo ID (0–253, 254 = broadcast)              |
| 3       | Length      | Number of remaining bytes (excl. header + ID)  |
| 4       | Instruction | Command or status byte                         |
| 5..N    | Parameters  | Optional payload (0–253 bytes)                 |
| N+1     | Checksum    | `~(ID + Length + Instruction + Params) & 0xFF` |

Responses are variable length, which is why the STM32 port frames them with UART IDLE-line detection rather than a fixed byte count. The servo supports four operating modes (position, speed, PWM, and step) selected through `STS_SetOperatingMode`; their semantics are described in [docs/design-decisions.md](docs/design-decisions.md).

---

## Roadmap

- [x] Protocol layer: packet framing, checksum, noise-resilient parsing
- [x] Service layer: HAL-agnostic bus abstraction, command engine, register access primitives, ping, ID scan, and command coverage for position, speed, acceleration, PWM, step, torque, telemetry, settings, and ID
- [x] STM32F103 port: DMA half-duplex with IDLE-line reception, hardware-validated
- [x] Transient-hypothesis measurement: oscilloscope capture found no turnaround transient, so the defensive RX flush loop was retracted and removed ([#10](https://github.com/grish98/Feetech_Stm32/issues/10))
- [x] Port simplification: PA2 stays in AF open-drain, removing per-packet GPIO switching ([#10](https://github.com/grish98/Feetech_Stm32/issues/10))
- [x] Phase 1 functional non-regression: two 200-run AF_OD campaigns, using 1.5 kOhm to 3.3 V at 1 Mbaud
- [ ] Phase 1 evidence closure: link the tested revision and complete campaign evidence; document settled-low voltage and receiver-threshold margin ([#10](https://github.com/grish98/Feetech_Stm32/issues/10))
- [ ] Phase 2 receive-state hardening and its campaign gate ([#10](https://github.com/grish98/Feetech_Stm32/issues/10))
- [ ] Phase 3 bounded error recovery, TX-completion review, documentation/compliance cleanup, and final campaign gate ([#10](https://github.com/grish98/Feetech_Stm32/issues/10))
- [ ] Sync Read and Sync Write support
- [ ] Portable on-target test suite: route `Hardware_Tests/` timing through the `STS_Delay_ms` and `STS_GetTick_ms` port hooks so the integration and stress suites can validate a new MCU port unmodified
- [ ] Full-duplex bus-adapter path re-validation ([#9](https://github.com/grish98/Feetech_Stm32/issues/9))

---

## Compatibility

The core (protocol and service layers) has no platform-specific dependencies and builds on any target with a C11 toolchain. Fixed-width integer types are used throughout for cross-architecture correctness. Porting to another MCU means supplying a millisecond clock and three transport callbacks, `transmit`, `receive`, and the optional `flush_rx`; no other platform code is required to drive servos. The [porting guide](docs/porting.md) documents the full contract, and the STM32F103 port in `Lib/STS_Servo/Ports/` is a worked reference implementation, except that its receive callback does not yet meet the contract (a [known exception](docs/porting.md#receive-length-and-timeout-behaviour)).

---

## License

Copyright (c) 2026 Grisham Balloo. All rights reserved.
