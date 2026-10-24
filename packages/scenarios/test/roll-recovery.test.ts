import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { createFlightCore } from '@dronelab/flight-wasm';
import { expect, it } from 'vitest';

import { createAxisSim, evaluateAxisRun, rollRecovery, runAxisScenario, type AxisScenario } from '../src/index';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));

const DEG = Math.PI / 180;
const run = async (scenario: AxisScenario) => runAxisScenario(scenario, await createFlightCore(wasm));

it('recovers from 20 deg and stays within 1 deg from 5 s to 10 s', async () => {
  expect(evaluateAxisRun(await run(rollRecovery), rollRecovery.criteria)).toEqual({ passed: true, failures: [] });
});

it('fails the same criteria without control', async () => {
  const uncontrolled: AxisScenario = {
    ...rollRecovery,
    flight: { ...rollRecovery.flight, roll: { ...rollRecovery.flight.roll, kp: 0, ki: 0, kd: 0 } },
  };
  expect(evaluateAxisRun(await run(uncontrolled), uncontrolled.criteria).passed).toBe(false);
});

it('is deterministic', async () => {
  expect(await run(rollRecovery)).toEqual(await run(rollRecovery));
});

it('reproduces a live session, kicked and retuned mid-run, from its event log', async () => {
  const core = await createFlightCore(wasm);
  const tickAt = (tS: number) => Math.round(tS / rollRecovery.controlDtS);
  const live = createAxisSim(rollRecovery, core);

  while (live.tick < tickAt(3)) live.step();
  live.apply({ kind: 'disturb', deltaRollRad: 10 * DEG, deltaRollRateRadS: 0 });
  while (live.tick < tickAt(3.5)) live.step();
  live.apply({ kind: 'params', flight: { ...rollRecovery.flight, roll: { ...rollRecovery.flight.roll, ki: 0.5 } } });
  while (!live.done) live.step();
  const recorded = [...live.samples];

  expect(recorded).not.toEqual(await run(rollRecovery));
  expect(evaluateAxisRun(recorded, rollRecovery.criteria).passed).toBe(true);
  // Same core: the replay also proves reset clears the integrator the retuned run built up.
  expect(runAxisScenario(rollRecovery, core, live.events)).toEqual(recorded);
});
