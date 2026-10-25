// @vitest-environment happy-dom
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { createAxisFlightCore } from '@dronelab/flight-wasm';
import { rollRecovery, runAxisScenario } from '@dronelab/scenarios';
import { act, cleanup, fireEvent, render, screen } from '@testing-library/react';
import { afterEach, describe, expect, it, vi } from 'vitest';

import { DisturbControl, parseKickDegS } from '../src/DisturbControl';
import { useAxisSim, type LiveAxisSim } from '../src/useAxisSim';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));
const DEG = Math.PI / 180;

afterEach(cleanup);

// A live run that nothing steps unless the test does.
async function renderKick() {
  const core = await createAxisFlightCore(wasm);
  let current: LiveAxisSim | null = null;
  function Harness() {
    const { live } = useAxisSim(rollRecovery, core);
    current = live;
    return live && <DisturbControl live={live} />;
  }
  render(<Harness />);
  const live = () => {
    if (!current) throw new Error('no live sim');
    return current;
  };
  const input = screen.getByLabelText('Roll rate kick (°/s)') as HTMLInputElement;
  const form = input.closest('form');
  if (!form) throw new Error('no form');
  return { live, input, form, button: () => screen.getByRole('button', { name: 'Kick' }) as HTMLButtonElement };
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

describe('DisturbControl', () => {
  it('kicks the roll rate by the entered °/s, in rad/s, at the next tick of a running sim', async () => {
    const { live, input, button } = await renderKick();
    act(() => live().step(5));
    expect(input.value).toBe('100');

    fireEvent.click(button());
    fireEvent.change(input, { target: { value: '-25' } });
    fireEvent.click(button());

    expect(live().events).toEqual([
      { tick: 5, event: { kind: 'disturb', deltaRollRateRadS: 100 * DEG } },
      { tick: 5, event: { kind: 'disturb', deltaRollRateRadS: -25 * DEG } },
    ]);
    act(() => live().step(1));
    const undisturbed = runAxisScenario(rollRecovery, await createAxisFlightCore(wasm))[5];
    expect(live().samples[5]?.rollRad).toBe(undisturbed?.rollRad);
    expect(live().samples[5]?.rollRateRadS).toBeCloseTo((undisturbed?.rollRateRadS ?? Number.NaN) + 75 * DEG, 12);
  });

  it.each(['', '3601', '-3600.5', '1e400'])('never applies %j, even when the form is submitted', async (text) => {
    const { live, input, form, button } = await renderKick();
    fireEvent.change(input, { target: { value: text } });

    expect(button().disabled).toBe(true);
    expect(input.getAttribute('aria-invalid')).toBe('true');
    expect(screen.getByText('Enter a rate from −3600°/s to 3600°/s.')).toBeTruthy();
    fireEvent.submit(form);
    expect(live().events).toEqual([]);
  });

  it('accepts the rate again once it is fixed', async () => {
    const { input, button } = await renderKick();
    fireEvent.change(input, { target: { value: '4000' } });
    fireEvent.change(input, { target: { value: '3600' } });

    expect(button().disabled).toBe(false);
    expect(input.getAttribute('aria-invalid')).toBe('false');
    expect(screen.queryByText(/Enter a rate/)).toBeNull();
  });

  it('drops a kick quietly when the run ended after the last render', () => {
    const errors: unknown[] = [];
    const onError = (e: ErrorEvent) => errors.push(e.error);
    window.addEventListener('error', onError);
    const apply = vi.fn(() => {
      throw new Error('the run ended at tick 5000');
    });
    render(<DisturbControl live={{ done: false, apply }} />);

    fireEvent.click(screen.getByRole('button', { name: 'Kick' }));
    window.removeEventListener('error', onError);
    expect(apply).toHaveBeenCalledOnce();
    expect(errors).toEqual([]);
  });

  it('is disabled once the run has ended, and says why', async () => {
    const { live, form, button } = await renderKick();
    expect(button().disabled).toBe(false);

    act(() => live().step(Number.POSITIVE_INFINITY));
    expect(button().disabled).toBe(true);
    expect(screen.getByText('The run has ended; a kick applies only while it runs.')).toBeTruthy();
    expect(() => fireEvent.submit(form)).not.toThrow();
    expect(live().events).toEqual([]);
  });
});
