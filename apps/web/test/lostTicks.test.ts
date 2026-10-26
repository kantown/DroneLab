import { MESSAGE_TYPE_FLIGHT_OUTPUT } from '@dronelab/flight-wasm';
import { readLog } from '@dronelab/telemetry';
import { describe, expect, it } from 'vitest';

import { LogSamples, logRunOf, type LogRun } from '../src/logRun';
import { posed, poseAt, runLines, shownOverlays, shownSample, type MapRun } from '../src/map';
import { DT_S, flightSamples, frameOffsets, tickMessages, tickViews, writeLog } from './logs';
import { quadSample } from './quad-samples';

const views = tickViews(flightSamples(300));
const outputs = (bytes: Uint8Array) => frameOffsets(bytes).filter((at) => bytes[at + 3] === MESSAGE_TYPE_FLIGHT_OUTPUT);

function played(bytes: Uint8Array): { run: LogRun; map: MapRun } {
  const read = readLog(bytes);
  if (!read.ok) throw new Error(read.reason);
  const run = logRunOf({ fileName: 'flight.dlog', model: read.model, report: read.report });
  const ticks = Array.from({ length: read.model.tickCount }, (_, i) => read.model.tick(i));
  return { run, map: { ...run, origin: run.origin!, samples: new LogSamples(run).update(ticks).scene } };
}

const finite = (values: readonly number[]) => values.every(Number.isFinite);

describe('a tick that lost the frames placing the vehicle', () => {
  it('keeps the vehicle where it last was at the end of a log cut in its last output', () => {
    const whole = writeLog(tickMessages(views));
    const { map } = played(whole.slice(0, outputs(whole).at(-1)! + 20));
    const last = map.samples.length - 1;
    expect(posed(map.samples[last]!)).toBe(false);

    const shown = shownOverlays(map, shownSample(map.samples, null));
    expect(finite([...shown.vehicle.at, shown.vehicle.headingDeg])).toBe(true);
    expect(shown.vehicle).toEqual(shownOverlays(map, { index: last - 1, hovered: false }).vehicle);
    expect(shown.estimate).toBeNull();
    const { track } = runLines(map.samples, DT_S, map.origin);
    expect(track.every(finite)).toBe(true);
    expect(track.at(-1)).toEqual(shown.vehicle.at);
  });

  it('keeps the vehicle at the estimate before a damaged output in a log without truth', () => {
    const whole = writeLog(tickMessages(views, { truth: false }));
    const damaged = whole.slice();
    damaged[outputs(whole)[150]! + 30]! ^= 0x10;
    const { run, map } = played(damaged);
    expect(run.report.badCrc).toBe(1);
    expect(posed(map.samples[150]!)).toBe(false);

    const hovered = shownOverlays(map, shownSample(map.samples, map.samples[150]!.tS));
    expect(hovered.vehicle).toEqual(shownOverlays(map, { index: 149, hovered: true }).vehicle);
    expect(finite(hovered.vehicle.at)).toBe(true);
    expect(runLines(map.samples, DT_S, map.origin).track.every(finite)).toBe(true);
  });

  it('draws no estimate from an output with no position, home or not', () => {
    const { map } = played(writeLog(tickMessages(views, { truth: false })));
    const last = map.samples.at(-1)!;
    const lost = { ...last, output: { ...last.output, positionM: { x: Number.NaN, y: 0, z: 0 } } };
    expect(shownOverlays(map, shownSample(map.samples, null)).estimate).not.toBeNull();
    expect(shownOverlays({ ...map, samples: [...map.samples.slice(0, -1), lost] }, shownSample(map.samples, null)).estimate).toBeNull();
  });

  it('goes back to the last sample that places the vehicle, or to the initial pose without one', () => {
    const initial = { positionM: { x: 1, y: 2, z: -3 }, attitude: { w: 1, x: 0, y: 0, z: 0 } };
    const lost = quadSample(0, { positionM: { x: Number.NaN, y: 0, z: 0 } });
    const turned = quadSample(0, { attitude: { w: Number.NaN, x: 0, y: 0, z: 0 } });
    expect(poseAt([lost, turned], 1, initial)).toBe(initial);
    const first = quadSample(0, { positionM: { x: 4, y: 5, z: -6 } });
    expect(poseAt([first, lost, turned], 2, initial)).toBe(first);
    expect(poseAt([], -1, initial)).toBe(initial);
    expect(['x', 'y', 'z'].every((axis) => !posed(quadSample(0, { positionM: { x: 0, y: 0, z: 0, [axis]: Number.POSITIVE_INFINITY } })))).toBe(true);
    expect(['w', 'x', 'y', 'z'].every((part) => !posed(quadSample(0, { attitude: { w: 1, x: 0, y: 0, z: 0, [part]: Number.NaN } })))).toBe(true);
  });
});
