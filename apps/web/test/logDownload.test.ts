// @vitest-environment happy-dom
import { afterEach, describe, expect, it, vi } from 'vitest';

import { downloadBytes, logFileName } from '../src/recordingFile';

describe('logFileName', () => {
  it('names a log after its scenario and the UTC time to the second, with no colon', () => {
    expect(logFileName('Square mission', new Date(Date.UTC(2026, 9, 26, 7, 5, 9, 999)))).toBe('square-mission-2026-10-26T07-05-09Z.dlog');
    expect(logFileName('../***', new Date(0))).toBe('run-1970-01-01T00-00-00Z.dlog');
  });
});

describe('downloadBytes', () => {
  afterEach(() => {
    vi.restoreAllMocks();
  });

  it('downloads the bytes as they are, as a binary blob under the name', async () => {
    let blob: Blob | undefined;
    vi.spyOn(URL, 'createObjectURL').mockImplementation((made) => {
      blob = made as Blob;
      return 'blob:log';
    });
    vi.spyOn(URL, 'revokeObjectURL').mockImplementation(() => {});
    const names: string[] = [];
    vi.spyOn(HTMLAnchorElement.prototype, 'click').mockImplementation(function (this: HTMLAnchorElement) {
      names.push(this.download);
    });

    downloadBytes(new Uint8Array([0xd5, 0x4c, 0, 0xff]), 'square-mission.dlog');
    expect(names).toEqual(['square-mission.dlog']);
    expect(blob?.type).toBe('application/octet-stream');
    expect(new Uint8Array(await blob!.arrayBuffer())).toEqual(new Uint8Array([0xd5, 0x4c, 0, 0xff]));
  });
});
