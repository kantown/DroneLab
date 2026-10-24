import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { createFlightCore } from '@dronelab/flight-wasm';
import { expect, it } from 'vitest';

import { evaluateAxisRun, rollRecovery, runAxisScenario, type AxisScenario } from '../src/index';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));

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
