# DroneLab

## 1. Cel projektu

DroneLab ma być środowiskiem służącym do równoległego rozwijania i testowania:

- algorytmów flight controllera bez fizycznego drona,
- firmware'u uruchomionego na prawdziwym mikrokontrolerze,
- pojedynczych elementów hardware'u,
- kompletnego systemu w trybie Hardware In The Loop,
- późniejszych prawdziwych lotów poprzez telemetrię i replay danych.

Podstawowym założeniem jest możliwość rozwijania dwóch niezależnych torów:

```text
TOR SOFTWARE                         TOR HARDWARE

symulator fizyki                     testy MCU
      ↓                                  ↓
symulowane sensory                   prawdziwe sensory
      ↓                                  ↓
flight controller                    sterowniki / peryferia
      ↓                                  ↓
symulowane silniki                   PWM / ESC / silniki
      │                                  │
      └────────────── HIL ───────────────┘
                       ↓
                 prawdziwy dron
```

Oba tory powinny używać tych samych kontraktów danych.

---

# 2. Tryby działania

## 2.1. Simulation / SIL

Całość działa na komputerze.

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

Przeznaczenie:

- rozwój PID,
- rozwój estimatorów orientacji,
- testowanie mixera silników,
- symulowanie awarii,
- automatyczne testy regresji.

Nie jest wymagany żaden hardware.

---

## 2.2. Hardware Diagnostics

Aplikacja komunikuje się z prawdziwym STM32, ale nie działa pełny flight controller.

Powinna umożliwiać osobne testowanie:

- IMU,
- PWM,
- serw,
- ESC,
- GPIO,
- timerów,
- częstotliwości control loop,
- UART/I²C/SPI,
- później GPS, barometru itd.

Przykładowo:

```text
[ PWM test ]

Motor 1: [------|-----] 35%
Motor 2: [----------|-] 80%

[STOP ALL]
```

albo:

```text
IMU

gyro X   +0.34 °/s
gyro Y   -0.08 °/s
gyro Z   +1.12 °/s

acc X    0.01 g
acc Y   -0.03 g
acc Z    0.99 g
```

Dzięki temu awarię hardware'u można diagnozować bez uruchamiania całego flight controllera.

---

## 2.3. Hardware In The Loop

Fizyka działa na komputerze, ale flight controller działa na prawdziwym STM32.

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

STM32 z punktu widzenia control loopa nie powinno wiedzieć, czy dane IMU pochodzą z:

```text
MPU6050
```

czy:

```text
DroneLab
```

Zmienia się jedynie implementacja warstwy sprzętowej.

---

## 2.4. Real Telemetry

Podczas prawdziwych testów DroneLab przestaje symulować świat i staje się ground station.

Wyświetlane dane:

- pozycja,
- wysokość,
- roll/pitch/yaw,
- gyro/accelerometer,
- target attitude,
- output każdego silnika,
- PID P/I/D,
- częstotliwość control loop,
- stan baterii,
- błędy/failsafe,
- GPS.

---

## 2.5. Replay

Każdy test lub lot może zostać zapisany.

Przykładowy rekord:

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

Nagranie może zostać później:

- odtworzone wizualnie,
- przepuszczone przez nową wersję flight controllera,
- porównane z poprzednią wersją algorytmu.

---

# 3. Architektura software'u

Projekt powinien zostać rozdzielony na niezależne moduły.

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

Najważniejsza część.

Nie może zależeć bezpośrednio od:

- STM32,
- Arduino,
- MPU6050,
- HAL STM32,
- UART,
- Webapp.

Przykładowe API:

```c
FlightOutput flight_update(
    SensorFrame sensors,
    ControlTarget target,
    float dt
);
```

Ten sam kod powinien móc zostać skompilowany:

```text
dla STM32
dla testów native na PC
do WebAssembly dla webappki
```

To pozwala uniknąć sytuacji:

> „symulator testował inny PID niż ten latający na dronie”.

---

# 4. Physics Engine

## v0 — jedna oś

Pierwsza wersja nie symuluje całego drona.

Stan:

```text
angle
angular_velocity
```

Wejście:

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

Pozwala testować PID roll.

---

## v1 — rigid body 6DoF

Stan:

```text
position      x y z
velocity      vx vy vz

orientation   quaternion
angular rate  wx wy wz
```

Nie używać Euler angles jako wewnętrznej reprezentacji orientacji.

Euler:

```text
roll
pitch
yaw
```

służą głównie do UI.

---

## v2 — model napędu

Każdy silnik posiada:

```text
command
RPM
thrust
torque
response time
```

Uwzględniamy:

- maksymalny ciąg,
- czas reakcji silnika,
- saturację,
- różnice między silnikami.

---

## v3 — environment

Stopniowo:

- gravity,
- aerodynamic drag,
- wind,
- gusts,
- ground collision,
- ground effect opcjonalnie.

Symulator nie musi być CFD.

Ma być wystarczająco dobry do testowania sterowania.

---

# 5. Sensor Simulator

Pierwszy sensor:

## IMU

Symulowane:

```text
accelerometer x/y/z
gyro x/y/z
```

Później możliwość dodania:

```text
noise
bias
drift
sample rate
latency
dropout
outliers
```

Przykładowy scenariusz:

```text
gyro_bias_z = +2 deg/s
```

i sprawdzenie, jak zachowuje się estimator.

Później:

- barometer,
- magnetometer,
- GPS,
- rangefinder.

---

# 6. Scenarios

Symulacja powinna być sterowana scenariuszami.

Przykład:

```text
Scenario: Roll recovery

initial roll:     +25°
initial velocity: 0
target roll:       0°

duration:          10 s
wind:              none
```

Warunki zaliczenia:

```text
|roll| < 2° po ustabilizowaniu
brak oscylacji > określony limit
brak NaN
motor outputs 0–100%
```

Inne scenariusze:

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

Powinna istnieć możliwość celowego psucia symulacji.

Przykłady:

```text
IMU freeze na 50 ms

gyro:
    +20°/s błędu

motor 3:
    max thrust = 70%

control loop:
    dt = losowe 1.8–3.5 ms

GPS:
    brak danych przez 2 s
```

Fault injection powinien działać także automatycznie w testach.

---

# 8. Mapa

Mapa nie powinna być częścią physics engine.

Physics engine operuje lokalnie:

```text
NED:
North
East
Down
```

Scenariusz posiada punkt początkowy:

```text
latitude
longitude
altitude
```

DroneLab konwertuje lokalną pozycję:

```text
N/E/D
```

na:

```text
lat/lon/alt
```

wyłącznie do wizualizacji.

Dzięki temu symulator może działać całkowicie bez internetu i bez mapy.

---

# 9. Map UI

Pierwsza implementacja:

```text
MapLibre GL JS
+
OpenFreeMap
```

Mapa pokazuje:

- pozycję drona,
- heading,
- ślad lotu,
- start,
- waypointy,
- target,
- geofence,
- planowaną trasę.

Przykład:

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

Można wybrać dowolne miejsce na świecie i uruchomić tam symulację.

---

# 10. Widok 3D

Nie jest potrzebny w MVP.

Docelowo dwa możliwe podejścia:

### prosty

Three.js:

```text
drone model
+
lokalny teren / grid
```

### geograficzny

MapLibre 3D albo CesiumJS.

Cesium traktować jako opcję późniejszą, jeśli rzeczywiście potrzebny będzie globalny teren 3D.

Nie uzależniać physics engine od renderera 3D.

---

# 11. Panel Flight Controller

UI powinno pokazywać:

```text
ROLL
actual:   +3.2°
target:    0.0°

P: -0.34
I: +0.02
D: -0.11
```

oraz wykresy:

```text
actual roll
target roll
gyro X
motor outputs
PID output
```

Parametry PID powinny być możliwe do zmiany w czasie symulacji.

---

# 12. Timeline

Symulację można:

```text
▶ Play
⏸ Pause
⏭ Step
⏪ Reset
```

Step jest szczególnie ważny.

Przykładowo:

```text
1 step = 2 ms
```

pozwala przeanalizować dokładnie pojedynczą iterację control loopa.

Dodatkowo:

```text
0.1×
0.5×
1×
2×
10×
```

Symulacja nie musi działać w real time.

Testy automatyczne powinny działać tak szybko, jak pozwoli CPU.

---

# 13. Hardware communication

Warstwa transportowa musi być oddzielona od protokołu.

```text
Protocol
   │
   ├── WebSerialTransport
   ├── WebSocketTransport
   ├── MockTransport
   └── ReplayTransport
```

Pierwsza implementacja może używać USB Serial.

Później lokalny bridge:

```text
Browser
   ↕ WebSocket
small local process
   ↕ serial
STM32
```

---

# 14. Protokół

Nie wysyłać docelowo przypadkowego tekstu:

```text
gyro x = 12
gyro y = 14
```

Potrzebujemy prawdziwego protokołu.

Przykładowe komunikaty:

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

Każdy frame powinien posiadać minimum:

```text
message type
sequence
timestamp
payload
checksum
```

Na początku protokół może być prosty.

Ważniejsze jest ustalenie stabilnego kontraktu niż optymalizacja bajtów.

---

# 15. Hardware Test Mode

STM32 powinno posiadać specjalny firmware diagnostyczny.

DroneLab wykrywa jego możliwości.

Przykładowo:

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

Można osobno uruchamiać testy.

---

# 16. Safety

Komendy sterujące rzeczywistym napędem muszą posiadać wyraźne rozróżnienie:

```text
SIMULATION
BENCH
ARMED
```

Połączenie aplikacji nie może automatycznie uzbrajać silników.

Domyślny stan:

```text
DISARMED
```

Utrata komunikacji:

```text
→ DISARM
```

Testy ESC/silników początkowo wykonywane bez śmigieł.

---

# 17. Proponowany stack

Frontend:

```text
TypeScript
React
Vite
```

Mapa:

```text
MapLibre GL JS
OpenFreeMap
```

Wizualizacje:

```text
Canvas / SVG
opcjonalnie Three.js
```

Physics:

```text
TypeScript początkowo
```

Flight controller:

```text
C/C++
```

Docelowa integracja web:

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
lub
WebSocket bridge
```

Testy:

```text
Vitest / native C tests
```

---

# 18. MVP

Pierwsza wersja DroneLab nie potrzebuje jeszcze mapy 3D ani STM32.

Powinna posiadać:

1. symulację jednej osi,
2. prosty PID,
3. play/pause/reset,
4. ręczne zakłócenie kąta,
5. wykres target vs actual,
6. podgląd P/I/D,
7. zmianę parametrów PID,
8. zapis przebiegu,
9. deterministyczny simulation timestep.

To już pozwoli testować pierwsze regulatory.

---

# 19. Kolejne milestone'y

## M0 — sandbox jednej osi

```text
physics + PID + wykres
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

## M4 — mapa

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
prawdziwy quad
→ live telemetry
→ map
→ logs
```

---

# 20. Najważniejsza zasada projektu

Symulator, flight controller i hardware nie mogą być ze sobą ciasno związane.

Powinno być możliwe swobodne podstawienie:

```text
SimulatedIMU ↔ RealIMU

SimulatedMotors ↔ RealESC

FlightCore WASM ↔ FlightCore STM32

SimulationTransport ↔ SerialTransport
```

Jeżeli zachowamy tę granicę, oba rozwijane niezależnie tory powinny móc się później spotkać bez przepisywania całego systemu.

---

# 21. Decyzje (2026-10-24)

Mają pierwszeństwo przed sekcjami powyżej.

- flight-core: C11 (nie C++).
- Protokół: własny, mały. Jedno źródło (schema) → codegen C headers + TS types + encode/decode. Adapter MAVLink później.
- PID w C od M0. Buildy native + WASM od początku.
- Tooling: pnpm workspace, CMake, Emscripten, Unity + CTest.
- API flight-core ma jawny stan i parametry (zastępuje przykład z §3):

```c
FlightOutput flight_update(FlightState *state, const FlightParams *params,
                           const SensorFrame *sensors, const ControlTarget *target,
                           float dt);
```

- Konwencje i twarde reguły: `CLAUDE.md`.

## M0 — zakres (zastępuje §18 i M0 z §19)

Kolejność:

1. PID w C11 + native unit testy (znak P, integrator, clamp / anti-windup).
2. Build flight-core do WASM od razu.
3. Physics 1 oś w TS.
4. Closed-loop scenario test w Vitest (WASM PID + TS physics): initial angle = 20°, target 0°, 10 s.
5. Minimalny wykres angle/target w webie — na końcu.

Kryterium scenariusza: wszystkie próbki w t ∈ [5, 10] s mają `|angle| < 1°`, brak NaN, motor outputs w dozwolonym zakresie.

Kontrakt: ręczny, minimalny struct w C i TS + test zgodności. Schema/codegen od M1.

Wejście non-finite (NaN/inf): `flight_update` waliduje sensory przed PID, ustawia flagę failsafe w outpucie, a motor outputs są zawsze skończone i w zakresie. PID tego nie robi (NaN na wejściu → NaN na wyjściu, integrator chroniony).

## M0.1

Play/pause/step/reset, live tuning PID, ręczne zakłócenie kąta, zapis przebiegu.
