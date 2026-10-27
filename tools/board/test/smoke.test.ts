import { FakeBoard, ManualClock, MockTransport, type FakeBoardOptions } from '@dronelab/telemetry';
import { describe, expect, it } from 'vitest';

import { smoke } from '../src/smoke';

// The board has run `bootLeadMs` when the host connects, which sets its status phase against the
// host's heartbeat.
async function run(board: Omit<FakeBoardOptions, 'clock'> = {}, bootLeadMs = 0) {
  const clock = new ManualClock();
  const [host, device] = MockTransport.pair();
  new FakeBoard(device, { clock, ...board });
  clock.advance(bootLeadMs);
  const checks = await smoke(host, { clock, wait: async (ms) => clock.advance(ms), servo: true });
  return { checks, failed: checks.filter(({ ok }) => !ok) };
}

describe('smoke', () => {
  it.each([0, 98, 198, 1098])('passes against a FakeBoard that has run %i ms', async (bootLeadMs) => {
    const { checks, failed } = await run({}, bootLeadMs);
    expect(failed).toEqual([]);
    expect(checks.map(({ name }) => name)).toEqual([
      'identity',
      'link',
      'status rate',
      'loop rate',
      'IMU WHO_AM_I',
      'IMU rate',
      'IMU at rest',
      'arming',
      'servo',
      'disarm on heartbeat loss',
    ]);
  });

  it('fails on a dead IMU, naming it', async () => {
    const { failed } = await run({ imuDead: true });
    expect(failed).toEqual([
      { name: 'IMU WHO_AM_I', ok: false, detail: "nothing answered at 0x68: check the IMU's wiring and power" },
      { name: 'IMU at rest', ok: false, detail: expect.stringMatching(/^all \d+ samples failed to read$/) },
    ]);
  });

  it('fails on a board that never disarms', async () => {
    const { failed } = await run({ neverDisarms: true });
    expect(failed).toEqual([
      { name: 'disarm on heartbeat loss', ok: false, detail: 'still armed 1500 ms after the heartbeat stopped, and after DISARM too: power the board off' },
    ]);
  });
});
