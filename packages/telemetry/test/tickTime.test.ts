import { MESSAGE_TYPE_FLIGHT_OUTPUT, MESSAGE_TYPE_SIM_TRUTH } from '@dronelab/protocol';
import { expect, it } from 'vitest';

import { readLog } from '../src';
import { simMessages, writeLog } from './logs';

it('gives each tick view’s tick, its time and its last frame’s, the lost ticks skipped', () => {
  // Every frame of tick 4 lost, and tick 2's output and truth after its input, as on hardware.
  const later: Partial<Record<number, number>> = { [MESSAGE_TYPE_FLIGHT_OUTPUT]: 300, [MESSAGE_TYPE_SIM_TRUTH]: 700 };
  const messages = simMessages({ ticks: 10, startUs: 7_000 })
    .filter(({ timeUs }) => timeUs !== 15_000)
    .map((m) => (m.timeUs === 11_000 ? { ...m, timeUs: m.timeUs + (later[m.message.type] ?? 0) } : m));
  const read = readLog(writeLog(messages));
  if (!read.ok) throw new Error(read.reason);
  const log = read.model;
  const times = Array.from({ length: log.tickCount }, (_, i) => log.tickTime(i));
  expect(times.map(({ tick, timeUs }) => ({ tick, timeUs }))).toEqual(Array.from({ length: log.tickCount }, (_, i) => log.tick(i)).map(({ tick, timeUs }) => ({ tick, timeUs })));
  expect(times.map(({ tick }) => tick)).toEqual([0, 1, 2, 3, 5, 6, 7, 8, 9]);
  expect(times.slice(1, 5)).toEqual([
    { tick: 1, timeUs: 9_000, lastUs: 9_000 },
    { tick: 2, timeUs: 11_000, lastUs: 11_700 },
    { tick: 3, timeUs: 13_000, lastUs: 13_000 },
    { tick: 5, timeUs: 17_000, lastUs: 17_000 },
  ]);
  expect(() => log.tickTime(log.tickCount)).toThrow(RangeError);
});
