# DroneLab

## 1. Project goal

DroneLab is meant to be an environment for developing and testing, in parallel:

- flight controller algorithms without a physical drone,
- firmware running on a real microcontroller,
- individual hardware components,
- the complete system in Hardware In The Loop mode,
- later, real flights through telemetry and data replay.

The core assumption is that two independent tracks can be developed:

```text
SOFTWARE TRACK                       HARDWARE TRACK

physics simulator                    MCU tests
      ↓                                  ↓
simulated sensors                    real sensors
      ↓                                  ↓
flight controller                    drivers / peripherals
      ↓                                  ↓
simulated motors                     PWM / ESC / motors
      │                                  │
      └────────────── HIL ───────────────┘
                       ↓
                   real drone
```

Both tracks should use the same data contracts.

---

# 2. Operating modes

## 2.1. Simulation / SIL

Everything runs on the computer.

```text
Physics Engine
     ↓
Sensor Simulator
     ↓
Flight Controller
     ↓
Motor Outputs
     ↓
Physics Engine
```

Purpose:

- PID development,
- attitude estimator development,
- motor mixer testing,
- failure simulation,
- automated regression tests.

No hardware is required.

---

## 2.2. Hardware Diagnostics

The application talks to a real STM32, but the full flight controller is not running.

It should allow testing separately:

- IMU,
- PWM,
- servos,
- ESC,
- GPIO,
- timers,
- control loop frequency,
- UART/I²C/SPI,
- later GPS, barometer, etc.

For example:

```text
[ PWM test ]

Motor 1: [------|-----] 35%
Motor 2: [----------|-] 80%

[STOP ALL]
```

or:

```text
IMU

gyro X   +0.34 °/s
gyro Y   -0.08 °/s
gyro Z   +1.12 °/s

acc X    0.01 g
acc Y   -0.03 g
acc Z    0.99 g
```

This way a hardware failure can be diagnosed without running the whole flight controller.

---

## 2.3. Hardware In The Loop

Physics runs on the computer, but the flight controller runs on a real STM32.

```text
Webapp
Physics Engine
     │
     │ simulated IMU
     ▼
    STM32
 Flight Controller
     │
     │ motor commands
     ▼
Webapp
Physics Engine
```

From the control loop's point of view, the STM32 should not know whether the IMU data comes from:

```text
MPU6050
```

or:

```text
DroneLab
```

Only the implementation of the hardware layer changes.

---

## 2.4. Real Telemetry

During real tests DroneLab stops simulating the world and becomes a ground station.

Displayed data:

- position,
- altitude,
- roll/pitch/yaw,
- gyro/accelerometer,
- target attitude,
- output of each motor,
- PID P/I/D,
- control loop frequency,
- battery state,
- errors/failsafe,
- GPS.

---

## 2.5. Replay

Every test or flight can be recorded.

Example record:

```text
timestamp
position
velocity
quaternion
gyro
accelerometer
target
motor outputs
PID values
battery
flags
```

A recording can later be:

- played back visually,
- fed through a new version of the flight controller,
- compared with a previous version of the algorithm.

---

# 3. Software architecture

The project should be split into independent modules.

```text
/apps
    /web

/packages
    /protocol
    /physics
    /sim-sensors
    /telemetry
    /scenarios
    /flight-wasm

/firmware
    /flight-core
    /hal
    /stm32
```

## flight-core

The most important part.

It must not depend directly on:

- STM32,
- Arduino,
- MPU6050,
- STM32 HAL,
- UART,
- the web app.

Example API:

```c
FlightOutput flight_update(
    SensorFrame sensors,
    ControlTarget target,
    float dt
);
```

The same code should compile:

```text
for STM32
for native tests on a PC
to WebAssembly for the web app
```

This avoids the situation:

> "the simulator tested a different PID than the one flying on the drone".

---

# 4. Physics Engine

## v0 — single axis

The first version does not simulate the whole drone.

State:

```text
angle
angular_velocity
```

Input:

```text
motor_left
motor_right
```

Model:

```text
torque
    ↓
angular acceleration
    ↓
angular velocity
    ↓
angle
```

Allows testing the roll PID.

---

## v1 — rigid body 6DoF

State:

```text
position      x y z
velocity      vx vy vz

orientation   quaternion
angular rate  wx wy wz
```

Do not use Euler angles as the internal representation of orientation.

Euler:

```text
roll
pitch
yaw
```

are mainly for the UI.

---

## v2 — propulsion model

Each motor has:

```text
command
RPM
thrust
torque
response time
```

We account for:

- maximum thrust,
- motor response time,
- saturation,
- differences between motors.

---

## v3 — environment

Gradually:

- gravity,
- aerodynamic drag,
- wind,
- gusts,
- ground collision,
- ground effect, optionally.

The simulator does not have to be CFD.

It has to be good enough to test control.

---

# 5. Sensor Simulator

First sensor:

## IMU

Simulated:

```text
accelerometer x/y/z
gyro x/y/z
```

Later, the option to add:

```text
noise
bias
drift
sample rate
latency
dropout
outliers
```

Example scenario:

```text
gyro_bias_z = +2 deg/s
```

and checking how the estimator behaves.

Later:

- barometer,
- magnetometer,
- GPS,
- rangefinder.

---

# 6. Scenarios

The simulation should be driven by scenarios.

Example:

```text
Scenario: Roll recovery

initial roll:     +25°
initial velocity: 0
target roll:       0°

duration:          10 s
wind:              none
```

Pass criteria:

```text
|roll| < 2° after settling
no oscillation above a set limit
no NaN
motor outputs 0–100%
```

Other scenarios:

```text
hover
pitch recovery
yaw rotation
wind gust
gyro bias
sensor dropout
motor degradation
battery voltage drop
control-loop jitter
```

---

# 7. Fault Injection

It should be possible to break the simulation on purpose.

Examples:

```text
IMU freeze for 50 ms

gyro:
    +20°/s error

motor 3:
    max thrust = 70%

control loop:
    dt = random 1.8–3.5 ms

GPS:
    no data for 2 s
```

Fault injection should also work automatically in tests.

---

# 8. Map

The map should not be part of the physics engine.

The physics engine works locally:

```text
NED:
North
East
Down
```

A scenario has a starting point:

```text
latitude
longitude
altitude
```

DroneLab converts the local position:

```text
N/E/D
```

to:

```text
lat/lon/alt
```

for visualization only.

This way the simulator can run fully without internet and without a map.

---

# 9. Map UI

First implementation:

```text
MapLibre GL JS
+
OpenFreeMap
```

The map shows:

- drone position,
- heading,
- flight track,
- start,
- waypoints,
- target,
- geofence,
- planned route.

Example:

```text
        waypoint
           ●
          /
         /
HOME ●───────▲ drone
             \
              \
               ● waypoint
```

Any place in the world can be chosen to run the simulation there.

---

# 10. 3D view

Not needed in the MVP.

Eventually, two possible approaches:

### simple

Three.js:

```text
drone model
+
local terrain / grid
```

### geographic

MapLibre 3D or CesiumJS.

Treat Cesium as a later option, if global 3D terrain is really needed.

Do not make the physics engine depend on the 3D renderer.

---

# 11. Flight Controller panel

The UI should show:

```text
ROLL
actual:   +3.2°
target:    0.0°

P: -0.34
I: +0.02
D: -0.11
```

and charts:

```text
actual roll
target roll
gyro X
motor outputs
PID output
```

PID parameters should be adjustable while the simulation runs.

---

# 12. Timeline

The simulation can be:

```text
▶ Play
⏸ Pause
⏭ Step
⏪ Reset
```

Step is especially important.

For example:

```text
1 step = 2 ms
```

lets you analyze a single control loop iteration exactly.

Additionally:

```text
0.1×
0.5×
1×
2×
10×
```

The simulation does not have to run in real time.

Automated tests should run as fast as the CPU allows.

---

# 13. Hardware communication

The transport layer must be separate from the protocol.

```text
Protocol
   │
   ├── WebSerialTransport
   ├── WebSocketTransport
   ├── MockTransport
   └── ReplayTransport
```

The first implementation can use USB Serial.

Later, a local bridge:

```text
Browser
   ↕ WebSocket
small local process
   ↕ serial
STM32
```

---

# 14. Protocol

Eventually, do not send ad-hoc text:

```text
gyro x = 12
gyro y = 14
```

We need a real protocol.

Example messages:

```text
HEARTBEAT
SENSOR_FRAME
MOTOR_OUTPUT
STATE
PARAMETER_SET
PARAMETER_GET
LOG
ERROR
RESET
ARM
DISARM
```

Every frame should have at least:

```text
message type
sequence
timestamp
payload
checksum
```

The protocol can start simple.

A stable contract matters more than optimizing bytes.

---

# 15. Hardware Test Mode

The STM32 should have a dedicated diagnostic firmware.

DroneLab detects its capabilities.

For example:

```text
Device: STM32F411

✓ IMU
✓ PWM 1
✓ PWM 2
✓ PWM 3
✓ PWM 4
✓ UART
✓ scheduler

Control loop: 500 Hz
```

Tests can be run separately.

---

# 16. Safety

Commands that drive the real propulsion must clearly distinguish:

```text
SIMULATION
BENCH
ARMED
```

Connecting the application must not arm the motors automatically.

Default state:

```text
DISARMED
```

Loss of communication:

```text
→ DISARM
```

ESC/motor tests are initially done without propellers.

---

# 17. Proposed stack

Frontend:

```text
TypeScript
React
Vite
```

Map:

```text
MapLibre GL JS
OpenFreeMap
```

Visualizations:

```text
Canvas / SVG
optionally Three.js
```

Physics:

```text
TypeScript initially
```

Flight controller:

```text
C/C++
```

Target web integration:

```text
C/C++ flight-core
      ↓
WebAssembly
      ↓
DroneLab
```

Transport:

```text
Web Serial
or
WebSocket bridge
```

Tests:

```text
Vitest / native C tests
```

---

# 18. MVP

The first version of DroneLab does not need a 3D map or an STM32 yet.

It should have:

1. single-axis simulation,
2. a simple PID,
3. play/pause/reset,
4. manual angle disturbance,
5. a target vs actual chart,
6. a P/I/D view,
7. PID parameter changes,
8. run recording,
9. a deterministic simulation timestep.

This is already enough to test the first controllers.

---

# 19. Next milestones

## M0 — single-axis sandbox

```text
physics + PID + chart
```

## M1 — IMU simulation

```text
gyro + accel
noise + bias
```

## M2 — estimator

```text
raw IMU
→ orientation estimate
```

## M3 — quad 6DoF

```text
4 motors
position
orientation
```

## M4 — map

```text
MapLibre
GPS position
track
waypoints
```

## M5 — replay

```text
save/load telemetry
compare controller versions
```

## M6 — hardware diagnostics

```text
browser ↔ STM32
```

## M7 — HIL

```text
physics → simulated sensors → STM32
STM32 → motors → physics
```

## M8 — ground station

```text
real quad
→ live telemetry
→ map
→ logs
```

---

# 20. The most important project rule

The simulator, the flight controller and the hardware must not be tightly coupled.

It should be possible to swap freely:

```text
SimulatedIMU ↔ RealIMU

SimulatedMotors ↔ RealESC

FlightCore WASM ↔ FlightCore STM32

SimulationTransport ↔ SerialTransport
```

If we keep this boundary, the two independently developed tracks should be able to meet later without rewriting the whole system.

---

# 21. Decisions (2026-10-24)

They take precedence over the sections above.

- flight-core: C11 (not C++).
- Protocol: custom, small. One source (schema) → codegen C headers + TS types + encode/decode. MAVLink adapter later.
- PID in C from M0. Native + WASM builds from the start.
- Tooling: pnpm workspace, CMake, Emscripten, Unity + CTest.
- The flight-core API has explicit state and parameters (replaces the example in §3):

```c
FlightOutput flight_update(FlightState *state, const FlightParams *params,
                           const SensorFrame *sensors, const ControlTarget *target,
                           float dt);
```

- Conventions and hard rules: `CLAUDE.md`.

## M0 — scope (replaces §18 and M0 in §19)

Order:

1. PID in C11 + native unit tests (P sign, integrator, clamp / anti-windup).
2. Build flight-core to WASM right away.
3. Single-axis physics in TS.
4. Closed-loop scenario test in Vitest (WASM PID + TS physics): initial angle = 20°, target 0°, 10 s.
5. Minimal angle/target chart in the web app — last.

Scenario criterion: all samples in t ∈ [5, 10] s have `|angle| < 1°`, no NaN, motor outputs within the allowed range.

Contract: hand-written, minimal struct in C and TS + a compatibility test. Schema/codegen from M1.

Non-finite input (NaN/inf): `flight_update` validates sensors before the PID, sets a failsafe flag in the output, and motor outputs are always finite and in range. The PID does not do this (NaN in → NaN out, the integrator is protected).

## M0.1

Play/pause/step/reset, live PID tuning, manual angle disturbance, run recording.

## M8 — environment and faults (2026-10-29, replaces M8 in §19)

M8 finishes §4's v3, adds the differences between motors from v2, and adds §7's missing faults: wind,
gusts, ground collision, ground effect, an IMU freeze, a weak motor and control-loop jitter. RPM and
per-motor response times stay open in v2. The ground station of
§19's M8 becomes M9. Plan: `docs/milestones/m8.md`.
