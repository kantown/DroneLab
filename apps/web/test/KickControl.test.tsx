// @vitest-environment happy-dom
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { createFlightCore } from '@dronelab/flight-wasm';
import { quadRollRecovery, runQuadScenario } from '@dronelab/scenarios';
import { act, cleanup, fireEvent, render, screen, within } from '@testing-library/react';
import { afterEach, describe, expect, it, vi } from 'vitest';

import { KickControl, parseKickDegS } from '../src/KickControl';
import { useQuadSim, type LiveQuadSim } from '../src/useQuadSim';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));
const DEG = Math.PI / 180;

afterEach(cleanup);

// A live run that nothing steps unless the test does.
async function renderKick() {
  const core = await createFlightCore(wasm);
  let current: LiveQuadSim | null = null;
  function Harness() {
    const { live } = useQuadSim(quadRollRecovery, core);
    current = live;
    return live && <KickControl live={live} />;
  }
  render(<Harness />);
  const live = () => {
    if (!current) throw new Error('no live sim');
    return current;
  };
  const form = screen.getByRole<HTMLFormElement>('form', { name: 'Kick (°/s)' });
  const axis = (name: string) => within(form).getByLabelText<HTMLInputElement>(name);
  const release = () => {
    while (live().held) act(() => live().step(1));
  };
  return { live, form, axis, release, button: () => screen.getByRole<HTMLButtonElement>('button', { name: 'Kick' }) };
}

describe('parseKickDegS', () => {
  it.each([
    ['100', 100],
    ['-2.5', -2.5],
    ['0', 0],
    ['3600', 3600],
    ['-3600', -3600],
    [' 7 ', 7],
  ])('reads %j as %s°/s', (text, degS) => {
    expect(parseKickDegS(text)).toBe(degS);
  });

  it.each(['', '  ', 'abc', 'NaN', 'Infinity', '1e400', '3600.01', '-3601'])('refuses %j', (text) => {
    expect(parseKickDegS(text)).toBeNull();
  });
});

describe('KickControl', () => {
  it('kicks the body rates by the entered °/s, in rad/s, at the next tick once released', async () => {
    const { live, axis, button, release } = await renderKick();
    release();
    const tick = live().tick;
    expect(['Roll', 'Pitch', 'Yaw'].map((name) => axis(name).value)).toEqual(['100', '0', '0']);

    fireEvent.click(button());
    fireEvent.change(axis('Roll'), { target: { value: '-25' } });
    fireEvent.change(axis('Pitch'), { target: { value: '40' } });
    fireEvent.change(axis('Yaw'), { target: { value: '-3600' } });
    fireEvent.click(button());

    expect(live().events).toEqual([
      { tick, event: { kind: 'kick', deltaBodyRateRadS: { x: 100 * DEG, y: 0, z: 0 } } },
      { tick, event: { kind: 'kick', deltaBodyRateRadS: { x: -25 * DEG, y: 40 * DEG, z: -3600 * DEG } } },
    ]);
    act(() => live().step(1));
    const unkicked = runQuadScenario(quadRollRecovery, await createFlightCore(wasm))[tick];
    const rate = live().samples[tick]?.bodyRateRadS;
    expect(live().samples[tick]?.attitude).toEqual(unkicked?.attitude);
    expect(rate?.x).toBeCloseTo((unkicked?.bodyRateRadS.x ?? Number.NaN) + 75 * DEG, 12);
    expect(rate?.y).toBeCloseTo((unkicked?.bodyRateRadS.y ?? Number.NaN) + 40 * DEG, 12);
    expect(rate?.z).toBeCloseTo((unkicked?.bodyRateRadS.z ?? Number.NaN) - 3600 * DEG, 12);
  });

  it('is off while the quad is held, and says why', async () => {
    const { live, form, button, release } = await renderKick();
    expect(live().held).toBe(true);
    expect(button().disabled).toBe(true);
    expect(screen.getByText('The quad is still held, so a kick has nothing to push; it is released once the core has aligned.')).toBeTruthy();
    fireEvent.submit(form);
    expect(live().events).toEqual([]);

    release();
    expect(button().disabled).toBe(false);
    expect(screen.queryByText(/still held/)).toBeNull();
  });

  it.each([
    ['Roll', ''],
    ['Pitch', '3601'],
    ['Yaw', '-3600.5'],
    ['Roll', '1e400'],
  ])('never applies %s = %j, even when the form is submitted', async (name, text) => {
    const { live, axis, form, button, release } = await renderKick();
    release();
    fireEvent.change(axis(name), { target: { value: text } });

    expect(button().disabled).toBe(true);
    expect(['Roll', 'Pitch', 'Yaw'].map((n) => axis(n).getAttribute('aria-invalid'))).toEqual(
      ['Roll', 'Pitch', 'Yaw'].map((n) => String(n === name)),
    );
    expect(screen.getByText('Enter rates from −3600°/s to 3600°/s.')).toBeTruthy();
    fireEvent.submit(form);
    expect(live().events).toEqual([]);
  });

  it('accepts the rates again once they are fixed', async () => {
    const { axis, button, release } = await renderKick();
    release();
    fireEvent.change(axis('Pitch'), { target: { value: '4000' } });
    fireEvent.change(axis('Pitch'), { target: { value: '3600' } });

    expect(button().disabled).toBe(false);
    expect(axis('Pitch').getAttribute('aria-invalid')).toBe('false');
    expect(screen.queryByText(/Enter rates/)).toBeNull();
  });

  it('drops a kick quietly when the run ended after the last render', () => {
    const errors: unknown[] = [];
    const onError = (e: ErrorEvent) => errors.push(e.error);
    window.addEventListener('error', onError);
    const apply = vi.fn(() => {
      throw new Error('the run ended at tick 5000');
    });
    render(<KickControl live={{ done: false, held: false, apply }} />);

    fireEvent.click(screen.getByRole('button', { name: 'Kick' }));
    window.removeEventListener('error', onError);
    expect(apply).toHaveBeenCalledOnce();
    expect(errors).toEqual([]);
  });

  it('is disabled once the run has ended, and says why', async () => {
    const { live, form, button, release } = await renderKick();
    release();
    expect(button().disabled).toBe(false);

    act(() => live().step(Number.POSITIVE_INFINITY));
    expect(button().disabled).toBe(true);
    expect(screen.getByText('The run has ended; a kick applies only while it runs.')).toBeTruthy();
    expect(() => fireEvent.submit(form)).not.toThrow();
    expect(live().events).toEqual([]);
  });
});
