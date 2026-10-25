// @vitest-environment happy-dom
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { createAxisFlightCore, type AxisFlightCore } from '@dronelab/flight-wasm';
import { rollRecovery, type AxisScenario } from '@dronelab/scenarios';
import { idealImuParams, mpu6050ImuParams, STANDARD_GRAVITY_MS2, type ImuParams } from '@dronelab/sim-sensors';
import { act, cleanup, fireEvent, render, screen } from '@testing-library/react';
import { afterEach, describe, expect, it, vi } from 'vitest';

import { ImuPanel, keepTunedImu } from '../src/ImuPanel';
import { useAxisSim, type LiveAxisSim } from '../src/useAxisSim';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));
const RAD = Math.PI / 180;
const MG = 1e-3 * STANDARD_GRAVITY_MS2;

// A scenario IMU with some of everything, so a field that drops the others shows.
const noisy: ImuParams = {
  gyroSigmaRadS: 0.5 * RAD,
  accelSigmaMS2: 0.02 * STANDARD_GRAVITY_MS2,
  gyroBiasRadS: { x: 1 * RAD, y: 0.3, z: -0.4 },
  accelBiasMS2: { x: 0.1, y: 0.2, z: 0.3 },
};
const scenario: AxisScenario = { ...rollRecovery, imu: { seed: 7, params: noisy } };

let current: LiveAxisSim | null = null;
const live = () => {
  if (!current) throw new Error('no live sim');
  return current;
};

function Panel({ core, replaying }: { core: AxisFlightCore; replaying?: boolean }) {
  current = useAxisSim(scenario, core).live;
  return current && <ImuPanel live={current} defaults={noisy} replaying={replaying} />;
}

afterEach(() => {
  cleanup();
  vi.restoreAllMocks();
  current = null;
});

const field = (label: string) => screen.getByLabelText<HTMLInputElement>(new RegExp(`^${label} `));
const type = (input: HTMLInputElement, text: string) => fireEvent.change(input, { target: { value: text } });
const press = (input: HTMLInputElement, key: string) => fireEvent.keyDown(input, { key });
const button = (name: string) => screen.getByRole<HTMLButtonElement>('button', { name });

// A run in progress: ticks 0..4 have run, tick 5 is next.
async function renderRunning(replaying?: boolean) {
  render(<Panel core={await createAxisFlightCore(wasm)} replaying={replaying} />);
  act(() => live().step(5));
  return { gyro: field('Gyro noise σ'), accel: field('Accel noise σ'), bias: field('Gyro bias x'), accelBias: field('Accel bias y') };
}

it("shows the run's IMU in °/s and mg, with the units on the labels", async () => {
  const { gyro, accel, bias, accelBias } = await renderRunning();
  expect([gyro.value, accel.value, bias.value, accelBias.value]).toEqual(['0.5', '20', '1', '20.3943']);
  expect(screen.getByLabelText('Gyro noise σ °/s')).toBe(gyro);
  expect(screen.getByLabelText('Accel noise σ mg')).toBe(accel);
  expect(screen.getByLabelText('Gyro bias x °/s')).toBe(bias);
  expect(screen.getByLabelText('Accel bias y mg')).toBe(accelBias);
  expect(screen.getByText(/^Enter or leaving a field sets the IMU/).textContent).toContain('whose estimate reads the gyro and the accelerometer');
});

it.each<[string, string, ImuParams]>([
  ['Gyro noise σ', '0.25', { ...noisy, gyroSigmaRadS: 0.25 * RAD }],
  ['Accel noise σ', '4', { ...noisy, accelSigmaMS2: 4e-3 * STANDARD_GRAVITY_MS2 }],
  ['Gyro bias x', '-2.5', { ...noisy, gyroBiasRadS: { ...noisy.gyroBiasRadS, x: -2.5 * RAD } }],
  ['Accel bias y', '-12.5', { ...noisy, accelBiasMS2: { ...noisy.accelBiasMS2, y: -12.5 * MG } }],
])('applies %s on Enter in SI at the next controller tick, keeping everything else', async (label, text, params) => {
  await renderRunning();
  type(field(label), text);
  expect(live().events).toEqual([]);

  press(field(label), 'Enter');
  expect(live().events).toEqual([{ tick: 5, event: { kind: 'imu', params } }]);
  expect(live().imuParams).toEqual(params);
  expect(field(label).value).toBe(text);
});

it('reads the next sample with the IMU applied', async () => {
  const { bias } = await renderRunning();
  type(bias, '10');
  fireEvent.blur(bias);
  act(() => live().step(1));

  const sample = live().samples[5];
  // The gyro noise stays on, so the reading sits within a few sigma of rate + bias.
  expect(Math.abs(Number(sample?.imu.gyroRadS.x) - Number(sample?.rollRateRadS) - 10 * RAD)).toBeLessThan(5 * noisy.gyroSigmaRadS);
});

it('reads the next sample with the accelerometer bias applied', async () => {
  const { accelBias } = await renderRunning();
  type(accelBias, '50');
  fireEvent.blur(accelBias);
  act(() => live().step(1));

  const sample = live().samples[5];
  const ideal = -STANDARD_GRAVITY_MS2 * Math.sin(Number(sample?.rollRad));
  expect(Math.abs(Number(sample?.imu.accelMS2.y) - ideal - 50 * MG)).toBeLessThan(5 * noisy.accelSigmaMS2);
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

  it.each(bad.flatMap((text) => [['Gyro bias x', text] as const, ['Accel bias y', text] as const]))('%s of %j and marks it invalid', async (label, text) => {
    await renderRunning();
    const bias = field(label);
    type(bias, text);
    press(bias, 'Enter');

    expect(live().events).toEqual([]);
    expect(bias.getAttribute('aria-invalid')).toBe('true');
    expect(document.getElementById(bias.getAttribute('aria-describedby') ?? '')?.textContent).toMatch(/Enter a number$/);
  });
});

it('logs nothing for an unchanged value, and Escape reverts a draft', async () => {
  const { accel } = await renderRunning();
  type(accel, '20.0');
  press(accel, 'Enter');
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
  const { gyro, accel, bias, accelBias } = await renderRunning();
  // Applied first, so Scenario IMU and MPU6050 noise would both be on offer but for the end of the run.
  type(bias, '4');
  press(bias, 'Enter');
  type(bias, '5');
  act(() => live().step(Number.POSITIVE_INFINITY));

  expect([gyro, accel, bias, accelBias, button('Scenario IMU'), button('MPU6050 noise')].map((el) => el.disabled)).toEqual([
    true,
    true,
    true,
    true,
    true,
    true,
  ]);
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

describe('keepTunedImu', () => {
  it('hands a reset nothing while the run kept the scenario IMU', async () => {
    await renderRunning();
    act(() => live().apply({ kind: 'params', flight: { ...rollRecovery.flight, baseThrottle: 0.6 } }));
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
    ['the gyro y bias', { ...noisy, gyroBiasRadS: { ...noisy.gyroBiasRadS, y: 0 } }],
    ['the accelerometer x bias', { ...noisy, accelBiasMS2: { ...noisy.accelBiasMS2, x: idealImuParams.accelBiasMS2.x } }],
  ])('keeps an IMU that differs from the scenario only in %s, which has no field', async (_, params) => {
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
  const stale: LiveAxisSim = {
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

  type(field('Gyro bias x'), '5');
  expect(() => press(field('Gyro bias x'), 'Enter')).not.toThrow();
  expect(() => fireEvent.click(button('Scenario IMU'))).not.toThrow();
  expect(() => fireEvent.click(button('MPU6050 noise'))).not.toThrow();
  expect(reported).not.toHaveBeenCalled();
});
