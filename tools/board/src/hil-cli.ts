import { mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { fileURLToPath } from 'node:url';
import { parseArgs, styleText } from 'node:util';

import { createFlightCore } from '@dronelab/flight-wasm';
import { ESTIMATE_ATTITUDE, ESTIMATE_POSITION, TRUTH_ATTITUDE, TRUTH_POSITION, systemClock, type RunComparison } from '@dronelab/telemetry';

import { simId } from '../../../apps/web/plugins/simId';
import { builtFirmwareId, findPort } from './board';
import { HIL_REAL_TIME, HIL_SCENARIOS, HIL_SUITE, hil, type HilScenario } from './hil';
import { LINK_BAUD, NodeSerialTransport } from './transport/nodeSerial';

const ROOT = fileURLToPath(new URL('../../..', import.meta.url));
const SHOWN = 5;

const mark = (ok: boolean) => (ok ? styleText('green', '✓') : styleText('red', '✗'));
const line = (name: string, ok: boolean, detail: string) => console.log(`  ${mark(ok)} ${name.padEnd(12)} ${detail}`);

// Truth before the estimate, in mm and degrees, also when they are 0.
function derivedDifferences({ derived }: RunComparison): string[] {
  return [TRUTH_POSITION, TRUTH_ATTITUDE, ESTIMATE_POSITION, ESTIMATE_ATTITUDE].flatMap((path) => {
    const entry = derived.find((candidate) => candidate.path === path);
    if (entry?.largest === undefined) return [];
    const attitude = entry.kind === 'attitude';
    const shown = (value: number) => (attitude ? `${((value * 180) / Math.PI).toFixed(4)}°` : `${(value * 1000).toFixed(3)} mm`);
    const what = `${path.startsWith('truth.') ? 'truth' : 'estimated'} ${attitude ? 'attitude' : 'horizontal position'}`;
    return [`${what}: ${shown(entry.largest.value)} at ${entry.largest.tS.toFixed(3)} s, rms ${shown(entry.rms!)}`];
  });
}

// The motors, then the other outputs, then the rest, each in the order they diverged: their units
// differ, so their sizes do not rank them.
function fieldDifferences(comparison: RunComparison | undefined): string[] {
  const differing = (comparison?.fields ?? []).filter(({ firstDivergence }) => firstDivergence !== undefined);
  const motor = (path: string) => path.startsWith('output.motor_');
  const groups = [
    differing.filter(({ path }) => motor(path)),
    differing.filter(({ path }) => path.startsWith('output.') && !motor(path)),
    differing.filter(({ path }) => !path.startsWith('output.')),
  ];
  return groups.flatMap((group) =>
    group
      .sort((a, b) => a.firstDivergence!.tick - b.firstDivergence!.tick)
      .slice(0, SHOWN)
      .map(({ path, firstDivergence, largest, rms }) => `${path}: from ${firstDivergence!.tS.toFixed(3)} s, largest ${largest!.value.toPrecision(3)} at ${largest!.tS.toFixed(3)} s, rms ${rms!.toPrecision(3)}`),
  );
}

// Cut to `durationS`, with the events past the end dropped.
function cut({ scenario, schedule, bounded }: HilScenario, durationS: number): HilScenario {
  const lastTick = Math.round(durationS / scenario.controlDtS);
  return { scenario: { ...scenario, durationS }, schedule: schedule.filter(({ tick }) => tick <= lastTick), bounded };
}

// `pnpm board:hil [--port <path>] [<scenario>… | --all] [--real-time] [--duration <s>] [--save <dir>]`
export async function main(args: string[]): Promise<number> {
  const { values, positionals } = parseArgs({
    args,
    allowPositionals: true,
    options: { port: { type: 'string' }, all: { type: 'boolean' }, 'real-time': { type: 'boolean' }, duration: { type: 'string' }, save: { type: 'string' } },
  });
  const realTime = values['real-time'] === true;
  const suite = realTime ? HIL_REAL_TIME : HIL_SUITE;
  const names = values.all ? suite : positionals;
  if (names.length === 0) throw new Error(`name the scenarios to run, or pass --all for ${suite.join(', ')}`);
  const runnable = HIL_SCENARIOS.filter(({ scenario }) => !realTime || HIL_REAL_TIME.includes(scenario.name));
  const known = new Map(runnable.map((entry) => [entry.scenario.name.toLowerCase(), entry]));
  const unknown = names.filter((name) => !known.has(name.toLowerCase()));
  if (unknown.length) {
    const mode = realTime ? ' in real-time' : '';
    throw new Error(`no scenario ${unknown.map((name) => `"${name}"`).join(', ')}${mode}: they are ${runnable.map(({ scenario }) => scenario.name).join(', ')}`);
  }
  const durationS = values.duration === undefined ? undefined : Number(values.duration);
  if (durationS !== undefined && !(durationS > 0)) throw new Error(`--duration takes seconds, not "${values.duration}"`);
  const scenarios = names.map((name) => known.get(name.toLowerCase())!).map((entry) => (durationS === undefined ? entry : cut(entry, durationS)));

  const wasm = readFileSync(join(ROOT, 'packages/flight-wasm/wasm/flight_core.wasm'));
  const path = values.port ?? (await findPort());
  console.log(`${path} at ${LINK_BAUD} baud, ${realTime ? 'real-time' : 'lockstep'}: ${scenarios.map(({ scenario }) => scenario.name).join(', ')}`);
  const transport = await NodeSerialTransport.open(path, LINK_BAUD);
  const report = await hil(transport, scenarios, {
    clock: systemClock,
    wait: (ms) => new Promise((resolve) => setTimeout(resolve, ms)),
    wasmCore: () => createFlightCore(wasm),
    simId: simId(ROOT),
    firmwareId: builtFirmwareId('hil_firmware_id.txt'),
    realTime,
    progress: (step) => console.log(styleText('dim', `… ${step}`)),
  });

  console.log(`${mark(report.identity.ok)} identity     ${report.identity.detail}`);
  if (values.save !== undefined) mkdirSync(values.save, { recursive: true });
  for (const run of report.runs) {
    const scenario = scenarios.find((entry) => entry.scenario.name === run.name)!.scenario;
    console.log(run.name);
    for (const { name, ok, detail } of run.checks) line(name, ok, detail);
    const timing = run.timing;
    if (timing) {
      const rate = timing.ticksPerS === undefined ? '' : `${timing.ticksPerS.toFixed(0)} ticks/s (${(timing.ticksPerS * scenario.controlDtS).toFixed(2)}× real time), `;
      const { median, p99 } = timing.roundTripMs;
      const compute = timing.computeUs ? `, flight_update ${timing.computeUs.mean.toFixed(0)} µs mean, ${timing.computeUs.max.toFixed(0)} µs longest on the board` : '';
      const age = run.realTime ? `, input age ${(run.realTime.inputAgeUs.median / 1000).toFixed(2)} ms median, ${(run.realTime.inputAgeUs.p99 / 1000).toFixed(2)} ms p99` : '';
      console.log(`    timing: ${rate}round trip ${median.toFixed(2)} ms median, ${p99.toFixed(2)} ms p99${age}${compute}`);
    }
    if (run.comparison) {
      const fields = fieldDifferences(run.comparison);
      console.log(`    against WASM: ${fields.length ? '' : 'no field differs'}`);
      for (const difference of [...derivedDifferences(run.comparison), ...fields]) console.log(`      ${difference}`);
    }
    for (const difference of fieldDifferences(run.replayComparison)) console.log(`    replayed output, ${difference}`);
    if (values.save !== undefined && run.log) {
      const file = join(values.save, `${run.name.toLowerCase().replace(/\s+/g, '-')}.dlog`);
      writeFileSync(file, run.log);
      console.log(`    saved ${file}`);
    }
  }
  return report.identity.ok && report.runs.length === scenarios.length && report.runs.every(({ checks }) => checks.every(({ ok }) => ok)) ? 0 : 1;
}
