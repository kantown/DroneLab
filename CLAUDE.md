# DroneLab

Drone lab: SIL simulation → hardware diagnostics → HIL → real telemetry and replay. Spec: `docs/spec.md` (§21 decisions override the rest). Milestone plans: `docs/milestones/`.

## Stack
- `apps/web` - TypeScript, React, Vite. `packages/*` - TS libs (protocol, physics, sim-sensors, telemetry, scenarios, flight-wasm). pnpm workspace, Vitest.
- `firmware/flight-core` - C11, CMake, Unity + CTest. Built native, to WASM (Emscripten) and for STM32 (arm-none-eabi-gcc).
- Contracts: `packages/protocol/schema/` is the single source → `pnpm codegen` writes the C headers and the TS types + encode/decode; a test fails when a generated file is stale, and a WASM test compares the C layout with the TS one.

## Commands
- `pnpm dev` - build flight-core to WASM, then the web app dev server
- `pnpm check` - lint + typecheck + C tests native and WASM + TS tests + web build
- `pnpm test` - full suite incl. scenario tests
- `pnpm wasm` - build flight-core to WASM (`packages/flight-wasm/wasm/`) and run its tests under node
- `pnpm codegen` - regenerate contracts from schema

## Definition of Done
- `pnpm check` green
- tests where a bug is costly: flight-core, the protocol and codec, safety, estimators and controllers, log reading and replay - one test per behaviour, failing without it, no exhaustive combinations. UI and glue: tests for their logic only, not layout or wiring. A bug found in review gets a regression test.
- mutation checks only on flight-core safety and the frame codec: a few targeted mutants, never a sweep
- contract changed → `pnpm codegen` re-run, generated files committed, C↔TS compatibility test green
- flight-core changed → native and WASM builds pass the same tests
- `reviewer` agent run with the branch name only; blocking findings fixed

## MUST
1. flight-core library code (`src/`, `include/`) depends on nothing platform-specific (no STM32 HAL, UART, sensor drivers, web). No heap, no globals: state in `FlightState*`, tunables in `FlightParams*`. Platform glue (`wasm/`, later `hal`) may hold the static instance it drives.
2. flight-core uses `float`, never `double`. Never `-ffast-math`; build with `-ffp-contract=off`.
3. SI units, radians internally - degrees only in UI. World NED, body FRD. Quaternion Hamilton, w-first, body→world. No Euler angles in state.
4. `physics`, `sim-sensors`, `scenarios` import no DOM, React or renderer - they run headless in Node.
5. Simulation is deterministic: fixed physics step, controller on its own clock, every random source seeded from the scenario.
6. Never hand-edit generated files; change the schema and run `pnpm codegen`.
7. Transport is separate from protocol; nothing above the transport knows whether it is serial, WebSocket, mock or replay.
8. Safety lives in firmware: boot DISARMED, connecting never arms, heartbeat loss → DISARM, HIL builds never drive PWM pins.
9. Comments only for what code cannot say: a non-obvious why, units/frame when the name lacks them, timing/safety constraints, a formula or datasheet reference. Never restate the code, no section banners, no narration of changes.
10. Commits and PRs carry no `Co-Authored-By` trailer and no Claude/AI attribution of any kind.
11. Everything in the repo is English: docs, code, comments, commit messages, PRs. No Polish in files.
