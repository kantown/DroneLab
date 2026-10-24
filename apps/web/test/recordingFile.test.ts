// @vitest-environment happy-dom
import { afterEach, describe, expect, it, vi } from 'vitest';

import { downloadJson, recordingFileName } from '../src/recordingFile';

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
