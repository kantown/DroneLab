import { mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { fileURLToPath } from 'node:url';
import { parseArgs, styleText } from 'node:util';

import { createFlightCore } from '@dronelab/flight-wasm';
import { systemClock, type RunComparison } from '@dronelab/telemetry';

import { simId } from '../../../apps/web/plugins/simId';
import { builtFirmwareId, findPort } from './board';
import { HIL_SCENARIOS, HIL_SUITE, hil, type HilScenario } from './hil';
import { LINK_BAUD, NodeSerialTransport } from './transport/nodeSerial';

const ROOT = fileURLToPath(new URL('../../..', import.meta.url));
const SHOWN = 5;

const mark = (ok: boolean) => (ok ? styleText('green', '✓') : styleText('red', '✗'));
const line = (name: string, ok: boolean, detail: string) => console.log(`  ${mark(ok)} ${name.padEnd(12)} ${detail}`);

// The fields that differ most, largest first; nothing when the runs are identical.
function differences(comparison: RunComparison | undefined): string[] {
  const differing = (comparison?.fields ?? []).filter(({ largest }) => largest !== undefined && largest.value !== 0);
  return differing
    .sort((a, b) => Math.abs(b.largest!.value) - Math.abs(a.largest!.value))
    .slice(0, SHOWN)
    .map(({ path, largest, rms }) => `${path}: ${largest!.value.toPrecision(3)} at ${largest!.tS.toFixed(3)} s, rms ${rms!.toPrecision(3)}`);
}

// Cut to `durationS`, with the events past the end dropped.
function cut({ scenario, schedule, bounded }: HilScenario, durationS: number): HilScenario {
  const lastTick = Math.round(durationS / scenario.controlDtS);
  return { scenario: { ...scenario, durationS }, schedule: schedule.filter(({ tick }) => tick <= lastTick), bounded };
}

// `pnpm board:hil [--port <path>] [<scenario>… | --all] [--duration <s>] [--save <dir>]`
export async function main(args: string[]): Promise<number> {
  const { values, positionals } = parseArgs({
    args,
    allowPositionals: true,
    options: { port: { type: 'string' }, all: { type: 'boolean' }, duration: { type: 'string' }, save: { type: 'string' } },
  });
  const names = values.all ? HIL_SUITE : positionals;
  if (names.length === 0) throw new Error(`name the scenarios to run, or pass --all for ${HIL_SUITE.join(', ')}`);
  const known = new Map(HIL_SCENARIOS.map((entry) => [entry.scenario.name.toLowerCase(), entry]));
  const unknown = names.filter((name) => !known.has(name.toLowerCase()));
  if (unknown.length) throw new Error(`no scenario ${unknown.map((name) => `"${name}"`).join(', ')}: they are ${HIL_SCENARIOS.map(({ scenario }) => scenario.name).join(', ')}`);
  const durationS = values.duration === undefined ? undefined : Number(values.duration);
  if (durationS !== undefined && !(durationS > 0)) throw new Error(`--duration takes seconds, not "${values.duration}"`);
  const scenarios = names.map((name) => known.get(name.toLowerCase())!).map((entry) => (durationS === undefined ? entry : cut(entry, durationS)));

  const wasm = readFileSync(join(ROOT, 'packages/flight-wasm/wasm/flight_core.wasm'));
  const path = values.port ?? (await findPort());
  console.log(`${path} at ${LINK_BAUD} baud, lockstep: ${scenarios.map(({ scenario }) => scenario.name).join(', ')}`);
  const transport = await NodeSerialTransport.open(path, LINK_BAUD);
  const report = await hil(transport, scenarios, {
    clock: systemClock,
    wait: (ms) => new Promise((resolve) => setTimeout(resolve, ms)),
    wasmCore: () => createFlightCore(wasm),
    simId: simId(ROOT),
    firmwareId: builtFirmwareId('hil_firmware_id.txt'),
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
      console.log(`    timing: ${rate}round trip ${median.toFixed(2)} ms median, ${p99.toFixed(2)} ms p99${compute}`);
    }
    if (run.comparison) {
      const differing = differences(run.comparison);
      console.log(`    against WASM: ${differing.length ? '' : 'identical'}`);
      for (const difference of differing) console.log(`      ${difference}`);
    }
    for (const difference of differences(run.replayComparison)) console.log(`    replayed output, ${difference}`);
    if (values.save !== undefined && run.log) {
      const file = join(values.save, `${run.name.toLowerCase().replace(/\s+/g, '-')}.dlog`);
      writeFileSync(file, run.log);
      console.log(`    saved ${file}`);
    }
  }
  return report.identity.ok && report.runs.length === scenarios.length && report.runs.every(({ checks }) => checks.every(({ ok }) => ok)) ? 0 : 1;
}
