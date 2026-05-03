# Anemometer – ESP32 Wind Speed Measurement System

**Author:** Jeromy Raczak
**Course:** ENPM 818J – EB01 – Real Time Operating Systems
**Project:** Final Semester Project

## Introduction

This project is the hardware and software design of an anemometer — a device used to measure wind speed. It is built around an ESP32 microcontroller and uses hall effect sensor data acquisition, a state machine-driven control system, and a bidirectional PC interface.

The ESP32 reads pulses from a hall effect sensor as the anemometer rotor spins, converting the pulse rate to wind speed through a piecewise linear transfer function. The system monitors wind conditions continuously, automatically transitioning to an alert state during high wind events and detecting short-duration gusts. All operational data and system events are streamed over UART to a PC monitor application that provides live telemetry graphs, state visualization, and the ability to update system parameters at runtime. Calibration coefficients are stored in non-volatile memory so the device retains its configuration across power cycles.

![Figure 1: Anemometer Implementation](images/fig1_anemometer_implementation.jpeg)
*Figure 1: Anemometer Implementation*

## Requirements

| Rq. # | Name | Description |
|-------|------|-------------|
| 1 | Power-On Self Test | Execute a startup task that loads calibration data from non-volatile storage before entering normal operation, indicated by a `POST_COMPLETE` event on the event log. |
| 2 | RPM Measurement | Compute rotor RPM from hall effect pulse counts at 1-second intervals while in `MEASURING` or `ALERT` state. |
| 3 | Wind Speed Calculation | Convert RPM to wind speed in m/s using piecewise linear interpolation between three user-defined calibration points. |
| 4 | Persistent Calibration | Store calibration points in non-volatile storage and restore them on power cycle, falling back to compiled-in defaults if no saved data exists. |
| 5 | Telemetry Output | Output a structured telemetry line containing RPM, wind speed, pulse count, and active calibration points at 1-second intervals while in `MEASURING` or `ALERT` state. |
| 6 | High Wind Alert | Transition to `ALERT` state when wind speed ≥ 20 m/s, and return to `MEASURING` state only after wind speed drops below 15 m/s. |
| 7 | Gust Detection | Detect a gust when wind speed rises at least 4 m/s above the recent floor then falls at least 3 m/s from its peak, emitting a `GUST_DETECTED` event. |

## Architecture / Design

### Hardware Architecture

The mechanical design uses a 3D-printed anemometer from [MakerWorld](https://makerworld.com/en/models/629166-anemometer?from=search#profileId-553851), licensed under [CC BY-NC 4.0](https://creativecommons.org/licenses/by-nc/4.0/).

A magnet is glued to the rotating axis of the anemometer and a digital-output hall effect sensor is placed underneath it. When the magnet rotates over the sensor, the output is pulled low. This signal is connected to a GPIO pin on the ESP32, configured with an internal pull-up resistor (no external pull-up required).

![Figure 2: Hardware Diagram](images/fig2_hardware_diagram.png)
*Figure 2: Hardware Diagram*

![Figure 3: Magnet and Hall Effect Location](images/fig3_magnet_hall_effect.jpeg)
*Figure 3: Magnet and Hall Effect Location*

### Software Architecture

#### State Machine

The system uses a state machine that drives all control logic. It runs as its own dedicated FreeRTOS task at the highest priority in the system and is the **only** part of the code allowed to change the system state. Other tasks post events to the state machine's queue rather than modifying state directly — following the "active object" pattern where the state machine owns its own data and all communication happens through messages.

The state machine is entirely event-driven: it blocks on its queue indefinitely until an event arrives, then checks the current state and decides whether to transition. On transition, it updates the state variable by setting or clearing FreeRTOS event group bits. Tasks like `rpm_calc_task` sit idle waiting on these bits, allowing the state machine to directly wake up or suspend tasks without those tasks needing any knowledge of the state themselves.

![Figure 4: State Machine Transition Sequence](images/fig4_state_machine_sequence.png)
*Figure 4: State Machine Transition Sequence*

**State Transition Table:**

| Current State | Event | Next State |
|--------------|-------|------------|
| `POWER_ON` | `EVT_POST_COMPLETE` | `MEASURING` |
| `MEASURING` | `EVT_WIND_ALERT` | `ALERT` |
| `ALERT` | `EVT_WIND_CLEAR` | `MEASURING` |
| `ANY` | `EVT_FORCE_STATE` | Target |
| `ANY` | Any other event | Unchanged |

**Task Summary:**

| Task Name | Priority | Description | Active States |
|-----------|----------|-------------|---------------|
| `post` | 6 | Loads calibration points from NVS, writes them to operational state, fires `EVT_POST_COMPLETE`, then self-deletes. | `POWER_ON` only (one-shot) |
| `state_machine` | 10 | Owns all state transitions — processes events from the SM queue and updates event group bits. | ALL |
| `sensor` | 9 | Blocks on the hall effect binary semaphore and increments `pulse_count` on every magnet pass. | ALL |
| `uart_rx` | 8 | Accumulates incoming UART bytes into lines, parses `Field:Value` commands, writes to operational state or posts `EVT_FORCE_STATE`. | ALL |
| `rpm_calc` | 5 | Wakes every 1 s, computes RPM from pulse delta, maps to wind speed via piecewise linear calibration, pushes telemetry and gust samples. | `MEASURING`, `ALERT` |
| `gust` | 4 | Drains wind speed samples from the gust queue and runs a rise-then-fall detector to identify gusts. | `MEASURING`, `ALERT` |
| `uart_output` | 3 | Drains the event log queue first, then the telemetry ring buffer, and writes both to UART. | ALL |
| `cpu_state` | 1 | Every 5 s pushes system stats (heap, uptime, task count) followed by per-task CPU %. | ALL |

#### Operational State Tracking

All operational state data (RPM, wind speed, pulse count, and calibration points) lives in a single globally shared struct (`operational_data_t`). Access is always guarded by a FreeRTOS mutex — any task must acquire the mutex before reading or writing and releases it immediately after, keeping critical sections as tight as possible.

![Figure 5: Operational State Handling](images/fig5_operational_state.png)
*Figure 5: Operational State Handling*

#### PC Communication

The system communicates with a PC over a single UART connection at 115,200 baud.

**Transmit side (ESP32 → PC):** Two separate buffers feed a single output task:

- A FreeRTOS **queue** for structured event log messages.
- A FreeRTOS **ring buffer** for telemetry (intentionally overwriting — older samples are dropped rather than blocking producers).

`uart_output_task` drains the event queue first before pulling from the telemetry ring buffer, ensuring that event messages (state changes, alerts, gusts) are never held up behind routine telemetry.

**Receive side (PC → ESP32):** `uart_rx_task` accumulates incoming bytes into a line buffer until a newline is received, then parses the line as a `Field:Value` pair:

- Operational fields (`rpm`, `speed`, `pulses`) → written to shared operational state under mutex.
- Calibration fields → written to operational state and persisted to NVS.
- `state` field → converted to `EVT_FORCE_STATE` and posted to the state machine queue.

## Detailed Task Design

### Wind Speed Measurement (`sensor_task` + `rpm_calc_task`)

![Figure 6: Windspeed Calculation Sequence](images/fig6_windspeed_calc_sequence.png)
*Figure 6: Windspeed Calculation Sequence*

**`sensor_task`** — *Event-Driven*

This is the only task that reads from a real-world sensor. It is fully event-driven, woken by a semaphore given from an ISR on each hall effect pulse. This ensures the task only runs as often as needed — no wasted CPU cycles from fast polling and no missed data from slow polling. The task has priority 9 and blocks on the semaphore when no pulses are available.

![Figure 7: Sensor Task Flow Chart](images/fig7_sensor_task_flowchart.png)
*Figure 7: Sensor Task Flow Chart*

**`rpm_calc_task`** — *Periodic (1 s)*

Computes wind speed from raw pulse counts:

1. Acquires the mutex, snapshots the current pulse count and calibration points, releases the mutex.
2. Calculates RPM from the pulse delta since the previous iteration, scaled to a per-minute rate.
3. Applies piecewise linear calibration — three calibration points divide the RPM range into two line segments. The measured RPM is interpolated along the appropriate segment to produce a wind speed value.
4. Writes results back to operational state under mutex, pushes telemetry to the ring buffer, and sends wind speed to the gust queue.
5. Checks event group bits and posts `EVT_WIND_ALERT` or `EVT_WIND_CLEAR` if thresholds are crossed.

### `post_task` — *One-Shot*

Loads calibration coefficients using ESP32's NVS library (persistent flash storage). Attempts to read saved calibration data from NVS; if unsuccessful, falls back to reasonable defaults. Pushes calibration points to operational state, emits `EVT_POST_COMPLETE`, and then deletes itself. This "one-shot" pattern is scheduled by the state machine on its first run at a priority high enough to execute before all other business logic tasks.

### `gust_task` — *Queue-Driven*

Detects short-duration wind gusts using a rise-then-fall algorithm, distinguishing gusts from sustained high wind.

The task blocks on `s_gust_queue` and wakes each time `rpm_calc_task` pushes a new wind speed sample (~1 Hz). It maintains a circular history buffer of the last 5 samples, using the minimum value as the current "floor" (rolling ambient baseline).

**Detection logic:**

1. Once 5 samples are collected, the detector activates.
2. If the current speed rises ≥ 4 m/s above the floor, the detector **arms** and begins tracking the peak.
3. Once speed falls ≥ 3 m/s below the recorded peak, the gust is confirmed — a `GUST_DETECTED` event is fired with the peak and floor values.
4. A 20-second cooldown prevents repeated events during choppy conditions.

The floor naturally rises during sustained high wind, making it harder to re-arm until conditions calm — this is intentional, as the detector targets sharp relative spikes rather than absolute speed values.
