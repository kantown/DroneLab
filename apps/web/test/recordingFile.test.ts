// @vitest-environment happy-dom
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { createFlightCore } from '@dronelab/flight-wasm';
import { createQuadRecording, createQuadSim, quadRollRecovery } from '@dronelab/scenarios';
import { afterEach, describe, expect, it, vi } from 'vitest';

import { downloadJson, parseRecording, recordingFileName } from '../src/recordingFile';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));

describe('parseRecording', () => {
  it('refuses a quad run with control-loop jitter, whose ticks the page would time wrongly', async () => {
    const scenario = { ...quadRollRecovery, durationS: 0.1, controlJitter: { seed: 0, minS: 0.0018, maxS: 0.0035 } };
    const sim = createQuadSim(scenario, await createFlightCore(wasm));
    while (!sim.done) sim.step();
    expect(() => parseRecording(JSON.parse(JSON.stringify(createQuadRecording(scenario, sim))))).toThrow(
      'scenario.controlJitter: this page cannot show a run with control-loop jitter, whose ticks are not controlDtS apart',
    );
  });
});

describe('recordingFileName', () => {
  it.each([
    ['roll recovery', 'roll-recovery.json'],
    ['  Roll / Recovery: v2?*  ', 'roll-recovery-v2.json'],
    ['../../etc/passwd', 'etc-passwd.json'],
    ['Café crème', 'cafe-creme.json'],
    ['', 'run.json'],
    ['***', 'run.json'],
  ])('names %j as %s', (name, fileName) => {
    expect(recordingFileName(name)).toBe(fileName);
  });

  it('caps the name at 64 characters without a trailing dash', () => {
    expect(recordingFileName(`${'a'.repeat(63)} b`)).toBe(`${'a'.repeat(63)}.json`);
  });
});

describe('downloadJson', () => {
  afterEach(() => {
    vi.restoreAllMocks();
    vi.useRealTimers();
  });

  it('downloads through a temporary link to a JSON blob and revokes the URL later', async () => {
    vi.useFakeTimers();
    const create = vi.spyOn(URL, 'createObjectURL').mockReturnValue('blob:recording');
    const revoke = vi.spyOn(URL, 'revokeObjectURL').mockImplementation(() => {});
    const clicked: { href: string; download: string; inDocument: boolean }[] = [];
    vi.spyOn(HTMLAnchorElement.prototype, 'click').mockImplementation(function (this: HTMLAnchorElement) {
      clicked.push({ href: this.href, download: this.download, inDocument: document.body.contains(this) });
    });

    downloadJson('{"a":1}', 'run.json');

    const blob = create.mock.calls[0]?.[0] as Blob;
    expect(blob.type).toBe('application/json');
    expect(await blob.text()).toBe('{"a":1}');
    expect(clicked).toEqual([{ href: 'blob:recording', download: 'run.json', inDocument: true }]);
    expect(document.querySelector('a')).toBeNull();

    expect(revoke).not.toHaveBeenCalled();
    vi.runAllTimers();
    expect(revoke).toHaveBeenCalledWith('blob:recording');
  });
});
