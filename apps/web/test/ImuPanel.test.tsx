// @vitest-environment happy-dom
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { createFlightCore, type FlightCore } from '@dronelab/flight-wasm';
import { quadRollRecovery, type QuadScenario } from '@dronelab/scenarios';
import { mpu6050ImuParams, STANDARD_GRAVITY_MS2, type ImuParams } from '@dronelab/sim-sensors';
import { act, cleanup, fireEvent, render, screen, within } from '@testing-library/react';
import { afterEach, describe, expect, it, vi } from 'vitest';

import { ImuPanel, keepTunedImu } from '../src/ImuPanel';
import { useQuadSim, type LiveQuadSim } from '../src/useQuadSim';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));
const RAD = Math.PI / 180;
const MG = 1e-3 * STANDARD_GRAVITY_MS2;

// A scenario IMU with some of everything, so a field that drops the others shows.
const noisy: ImuParams = {
  gyroSigmaRadS: 0.5 * RAD,
  accelSigmaMS2: 0.02 * STANDARD_GRAVITY_MS2,
  gyroBiasRadS: { x: 1 * RAD, y: 0.3, z: -0.4 },
  accelBiasMS2: { x: 0.1, y: 0.2, z: 0.3 },
  frozen: false,
};
const scenario: QuadScenario = { ...quadRollRecovery, imu: { seed: 7, params: noisy } };

let current: LiveQuadSim | null = null;
const live = () => {
  if (!current) throw new Error('no live sim');
  return current;
};

function Panel({ core, replaying }: { core: FlightCore; replaying?: boolean }) {
  current = useQuadSim(scenario, core).live;
  return current && <ImuPanel live={current} defaults={noisy} replaying={replaying} />;
}

afterEach(() => {
  cleanup();
  vi.restoreAllMocks();
  current = null;
});

const GROUPS = { noise: 'IMU noise', gyro: 'Gyro bias', accel: 'Accelerometer bias' } as const;
const field = (group: keyof typeof GROUPS, label: string) =>
  within(screen.getByRole('group', { name: GROUPS[group] })).getByLabelText<HTMLInputElement>(new RegExp(`^${label} `));
const type = (input: HTMLInputElement, text: string) => fireEvent.change(input, { target: { value: text } });
const press = (input: HTMLInputElement, key: string) => fireEvent.keyDown(input, { key });
const button = (name: string) => screen.getByRole<HTMLButtonElement>('button', { name });
const AXES = ['x', 'y', 'z'] as const;

// A run in progress: ticks 0..4 have run, tick 5 is next. The quad is still held.
async function renderRunning(replaying?: boolean) {
  render(<Panel core={await createFlightCore(wasm)} replaying={replaying} />);
  act(() => live().step(5));
  return { gyro: field('noise', 'Gyro σ'), accel: field('noise', 'Accel σ'), bias: field('gyro', 'x') };
}

it("shows the run's IMU in °/s and mg, with the units on the labels", async () => {
  const { gyro, accel } = await renderRunning();
  expect([gyro.value, accel.value]).toEqual(['0.5', '20']);
  expect(AXES.map((axis) => field('gyro', axis).value)).toEqual(['1', '17.1887', '-22.9183']);
  expect(AXES.map((axis) => field('accel', axis).value)).toEqual(['10.1972', '20.3943', '30.5915']);
  expect(within(screen.getByRole('group', { name: 'IMU noise' })).getByLabelText('Gyro σ °/s')).toBe(gyro);
  expect(within(screen.getByRole('group', { name: 'IMU noise' })).getByLabelText('Accel σ mg')).toBe(accel);
  expect(within(screen.getByRole('group', { name: 'Gyro bias' })).getByLabelText('z °/s')).toBe(field('gyro', 'z'));
  expect(within(screen.getByRole('group', { name: 'Accelerometer bias' })).getByLabelText('y mg')).toBe(field('accel', 'y'));
  expect(screen.getByText(/^Enter or leaving a field sets the IMU/).textContent).toContain('whose estimate reads the gyro and the accelerometer');
});

it.each<[keyof typeof GROUPS, string, string, ImuParams]>([
  ['noise', 'Gyro σ', '0.25', { ...noisy, gyroSigmaRadS: 0.25 * RAD }],
  ['noise', 'Accel σ', '4', { ...noisy, accelSigmaMS2: 4e-3 * STANDARD_GRAVITY_MS2 }],
  ...AXES.map((axis): [keyof typeof GROUPS, string, string, ImuParams] => [
    'gyro',
    axis,
    '-2.5',
    { ...noisy, gyroBiasRadS: { ...noisy.gyroBiasRadS, [axis]: -2.5 * RAD } },
  ]),
  ...AXES.map((axis): [keyof typeof GROUPS, string, string, ImuParams] => [
    'accel',
    axis,
    '-12.5',
    { ...noisy, accelBiasMS2: { ...noisy.accelBiasMS2, [axis]: -12.5 * MG } },
  ]),
])('applies %s %s on Enter in SI at the next controller tick, keeping everything else', async (group, label, text, params) => {
  await renderRunning();
  type(field(group, label), text);
  expect(live().events).toEqual([]);

  press(field(group, label), 'Enter');
  expect(live().events).toEqual([{ tick: 5, event: { kind: 'imu', params } }]);
  expect(live().imuParams).toEqual(params);
  expect(field(group, label).value).toBe(text);
});

it.each(AXES)('reads the next sample with the gyro and accelerometer %s bias applied', async (axis) => {
  await renderRunning();
  type(field('gyro', axis), '10');
  fireEvent.blur(field('gyro', axis));
  type(field('accel', axis), '50');
  fireEvent.blur(field('accel', axis));
  act(() => live().step(1));

  // Held still, the true rates are zero and the specific force stays the same, so each reading moves
  // by the change in its bias, within a few sigma of the noise.
  const [before, after] = live().samples.slice(4, 6);
  expect(Math.abs(Number(after?.imu.gyroRadS[axis]) - 10 * RAD)).toBeLessThan(5 * noisy.gyroSigmaRadS);
  const accelChange = Number(after?.imu.accelMS2[axis]) - Number(before?.imu.accelMS2[axis]);
  expect(Math.abs(accelChange - (50 * MG - noisy.accelBiasMS2[axis]))).toBeLessThan(7 * noisy.accelSigmaMS2);
});

it('applies on leaving the field, on top of the IMU applied before', async () => {
  const { gyro, bias } = await renderRunning();
  type(gyro, '0');
  press(gyro, 'Enter');
  act(() => live().step(2));
  type(bias, '3');
  fireEvent.blur(bias);

  expect(live().imuParams).toEqual({ ...noisy, gyroSigmaRadS: 0, gyroBiasRadS: { ...noisy.gyroBiasRadS, x: 3 * RAD } });
  expect(live().events.map((e) => e.tick)).toEqual([5, 7]);
});

describe('rejects', () => {
  const bad = ['', '  ', 'abc', '.', '0x1', '1,5', '1e39', 'Infinity', 'NaN'];

  it.each([...bad, '-0.1', '-0'])('a noise sigma of %j and marks it invalid', async (text) => {
    const { gyro } = await renderRunning();
    type(gyro, text);
    press(gyro, 'Enter');
    fireEvent.blur(gyro);

    expect(live().events).toEqual([]);
    expect(gyro.getAttribute('aria-invalid')).toBe('true');
    expect(document.getElementById(gyro.getAttribute('aria-describedby') ?? '')?.textContent).toContain('Enter a number ≥ 0');
  });

  it.each(bad.flatMap((text) => [['gyro', 'y', text] as const, ['accel', 'z', text] as const]))(
    'a %s bias %s of %j and marks it invalid',
    async (group, axis, text) => {
      await renderRunning();
      const bias = field(group, axis);
      type(bias, text);
      press(bias, 'Enter');

      expect(live().events).toEqual([]);
      expect(bias.getAttribute('aria-invalid')).toBe('true');
      expect(document.getElementById(bias.getAttribute('aria-describedby') ?? '')?.textContent).toMatch(/Enter a number$/);
    },
  );
});

it('logs nothing for an unchanged value, and Escape reverts a draft', async () => {
  const { accel } = await renderRunning();
  type(accel, '20.0');
  press(accel, 'Enter');
  type(field('accel', 'x'), '10.1972');
  press(field('accel', 'x'), 'Enter');
  expect(live().events).toEqual([]);
  expect(accel.value).toBe('20');

  type(accel, 'abc');
  press(accel, 'Escape');
  expect([accel.value, accel.getAttribute('aria-invalid')]).toEqual(['20', 'false']);
});

it('shows the MPU6050 noise rounded to six digits after its unit conversions', async () => {
  const { gyro, accel, bias } = await renderRunning();
  fireEvent.click(button('MPU6050 noise'));

  // 0.005 °/s/√Hz and 400 µg/√Hz over 250 Hz.
  expect([gyro.value, accel.value, bias.value]).toEqual(['0.0790569', '6.32456', '1']);
  expect(live().events).toEqual([
    { tick: 5, event: { kind: 'imu', params: { ...noisy, gyroSigmaRadS: mpu6050ImuParams.gyroSigmaRadS, accelSigmaMS2: mpu6050ImuParams.accelSigmaMS2 } } },
  ]);
  expect(button('MPU6050 noise').disabled).toBe(true);
});

it('logs nothing when the text typed is what the field shows, though the stored value has more digits', async () => {
  const { gyro } = await renderRunning();
  fireEvent.click(button('MPU6050 noise'));
  // Edited and typed back: a change to the text the field already holds raises no change event.
  type(gyro, '0.079');
  type(gyro, '0.0790569');
  press(gyro, 'Enter');

  expect(live().events).toHaveLength(1);
  expect(live().imuParams.gyroSigmaRadS).toBe(mpu6050ImuParams.gyroSigmaRadS);
  expect([gyro.value, button('MPU6050 noise').disabled]).toEqual(['0.0790569', true]);
});

it('restores the scenario IMU at the next tick, and offers it only once it differs', async () => {
  const { bias } = await renderRunning();
  const restore = button('Scenario IMU');
  expect(restore.disabled).toBe(true);

  type(bias, '4');
  press(bias, 'Enter');
  expect(restore.disabled).toBe(false);

  fireEvent.click(restore);
  expect(live().imuParams).toEqual(noisy);
  expect(live().events.at(-1)).toEqual({ tick: 5, event: { kind: 'imu', params: noisy } });
  expect([bias.value, restore.disabled]).toEqual(['1', true]);
});

it('disables the IMU once the run is done, applies nothing left over and says what Reset does', async () => {
  const { bias } = await renderRunning();
  // Applied first, so Scenario IMU and MPU6050 noise would both be on offer but for the end of the run.
  type(bias, '4');
  press(bias, 'Enter');
  type(bias, '5');
  act(() => live().step(Number.POSITIVE_INFINITY));

  const inputs = screen.getAllByRole<HTMLInputElement>('textbox');
  expect(inputs).toHaveLength(8);
  expect([...inputs, button('Scenario IMU'), button('MPU6050 noise')].every((el) => el.disabled)).toBe(true);
  expect(screen.getByText('The run has ended; Reset starts over with this IMU.')).toBeTruthy();
  const reported = vi.spyOn(console, 'error');
  press(bias, 'Enter');
  fireEvent.blur(bias);
  expect(reported).not.toHaveBeenCalled();
  expect(live().events.map((e) => e.tick)).toEqual([5]);
});

it('says Reset replays the recorded IMU once a replay has ended', async () => {
  await renderRunning(true);
  act(() => live().step(Number.POSITIVE_INFINITY));
  expect(screen.getByText('The run has ended; Reset replays the recorded IMU too.')).toBeTruthy();
});

it("shows the scenario's IMU again after a reset", async () => {
  const { gyro, bias } = await renderRunning();
  type(bias, '4');
  press(bias, 'Enter');
  type(gyro, 'abc');

  act(() => live().reset());
  expect([gyro.value, bias.value, gyro.getAttribute('aria-invalid')]).toEqual(['0.5', '1', 'false']);
});

it('freezes the IMU from the next tick with the rest of it kept, and a reset starts unfrozen', async () => {
  const { bias } = await renderRunning();
  type(bias, '4');
  press(bias, 'Enter');
  const tuned = { ...noisy, gyroBiasRadS: { ...noisy.gyroBiasRadS, x: 4 * RAD } };

  fireEvent.click(screen.getByRole('checkbox', { name: 'Freeze' }));
  expect(live().events.at(-1)).toEqual({ tick: 5, event: { kind: 'imu', params: { ...tuned, frozen: true } } });
  expect(keepTunedImu(live(), noisy)).toEqual([{ tick: 0, event: { kind: 'imu', params: tuned } }]);
});

describe('keepTunedImu', () => {
  it('hands a reset nothing while the run kept the scenario IMU', async () => {
    await renderRunning();
    act(() => live().apply({ kind: 'params', flight: { ...quadRollRecovery.flight, angleKp: 3 } }));
    expect(keepTunedImu(live(), noisy)).toEqual([]);
  });

  it('hands a reset nothing once the IMU is back to the scenario one', async () => {
    const { bias } = await renderRunning();
    type(bias, '4');
    press(bias, 'Enter');
    fireEvent.click(button('Scenario IMU'));
    expect(keepTunedImu(live(), noisy)).toEqual([]);
  });

  it.each<[string, ImuParams]>([
    ['the gyro z bias', { ...noisy, gyroBiasRadS: { ...noisy.gyroBiasRadS, z: 0 } }],
    ['the accelerometer x bias', { ...noisy, accelBiasMS2: { ...noisy.accelBiasMS2, x: 0 } }],
  ])('keeps an IMU that differs from the scenario only in %s', async (_, params) => {
    await renderRunning();
    act(() => live().apply({ kind: 'imu', params }));
    expect(keepTunedImu(live(), noisy)).toEqual([{ tick: 0, event: { kind: 'imu', params } }]);
  });

  it('starts the reset run with the IMU in effect, so an IMU change survives Reset', async () => {
    const { bias } = await renderRunning();
    type(bias, '4');
    press(bias, 'Enter');
    const params = { ...noisy, gyroBiasRadS: { ...noisy.gyroBiasRadS, x: 4 * RAD } };
    expect(keepTunedImu(live(), noisy)).toEqual([{ tick: 0, event: { kind: 'imu', params } }]);

    act(() => live().reset(keepTunedImu(live(), noisy)));
    expect([live().tick, live().imuParams, bias.value]).toEqual([0, params, '4']);
  });
});

it('drops a value or preset committed in the gap between the last tick and the render that disables the controls', async () => {
  await renderRunning();
  // What the panel holds when the last playback frame has ended the sim but React has not rendered it.
  const stale: LiveQuadSim = {
    ...live(),
    // Neither the scenario IMU nor MPU6050 noise, so both presets are on offer.
    imuParams: { ...noisy, gyroBiasRadS: { ...noisy.gyroBiasRadS, x: 4 * RAD } },
    apply: () => {
      throw new Error('the run ended at tick 5000');
    },
  };
  cleanup();
  render(<ImuPanel live={stale} defaults={noisy} />);
  const reported = vi.spyOn(console, 'error');

  type(field('gyro', 'x'), '5');
  expect(() => press(field('gyro', 'x'), 'Enter')).not.toThrow();
  expect(() => fireEvent.click(button('Scenario IMU'))).not.toThrow();
  expect(() => fireEvent.click(button('MPU6050 noise'))).not.toThrow();
  expect(reported).not.toHaveBeenCalled();
});
