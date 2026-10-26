import { createHash } from 'node:crypto';

import { readLog } from '@dronelab/telemetry';
import { describe, expect, it, vi } from 'vitest';

import { importPath, LOG_IMPORT_LIMIT_BYTES, readImportedFile, recordingFileHash, sha256Id } from '../src/logFile';
import { parseRecording } from '../src/recordingFile';
import { axisRecording } from './axis-runs';
import { flightSamples, logFile, tickMessages, tickViews, writeLog } from './logs';

const bytes = (text: string) => new TextEncoder().encode(text);
const BOM = [0xef, 0xbb, 0xbf];
const log = writeLog(tickMessages(tickViews(flightSamples(30))));

// A file that says it is this big, without the bytes behind it.
function sized(file: File, size: number) {
  Object.defineProperty(file, 'size', { value: size });
  return file;
}

describe('importPath', () => {
  it('takes a .json by its name, whatever it holds', () => {
    expect(importPath('run.json', log)).toBe('json');
    expect(importPath('RUN.JSON', new Uint8Array())).toBe('json');
  });

  it('takes a .dlog by its name, even one whose first byte is a brace', () => {
    expect(importPath('flight.dlog', bytes('{"format": 1}'))).toBe('log');
    expect(importPath('Flight.DLOG', bytes('{'))).toBe('log');
  });

  it.each([
    ['a brace', bytes('{}'), 'json'],
    ['whitespace, then a brace', bytes(' \t\r\n{}'), 'json'],
    ['a byte order mark, then a brace', new Uint8Array([...BOM, 0x7b]), 'json'],
    ['a byte order mark and whitespace, then a brace', new Uint8Array([...BOM, 0x0a, 0x20, 0x7b]), 'json'],
    ['a bracket', bytes('[1]'), 'log'],
    ['whitespace, then text', bytes('  roll'), 'log'],
    ['a byte order mark only part of the way', new Uint8Array([0xef, 0xbb, 0x7b]), 'log'],
    ['a form feed, which JSON does not take as whitespace, then a brace', bytes('\f{'), 'log'],
    ['nothing', new Uint8Array(), 'log'],
    ['a log', log, 'log'],
  ] as const)('takes a file of another extension starting with %s by its content', (_, head, path) => {
    expect(importPath('flight.bin', head)).toBe(path);
    expect(importPath('flight', head)).toBe(path);
  });
});

describe('readImportedFile', () => {
  it('reads a log, with its report', async () => {
    const read = await readImportedFile(logFile(log));
    const expected = readLog(log);
    if (read.path !== 'log' || !expected.ok) throw new Error('not read as a log');
    expect(read.log.fileName).toBe('flight.dlog');
    expect(read.log.report).toEqual(expected.report);
    expect(read.log.model.tickCount).toBe(30);
  });

  it('reads as a log a .dlog whose first sync byte is a brace', async () => {
    const damaged = log.slice();
    damaged[0] = 0x7b;
    const read = await readImportedFile(logFile(damaged));
    if (read.path !== 'log') throw new Error('not read as a log');
    expect(read.log.report.skippedBytes).toBeGreaterThan(0);
    expect(read.log.model.tickCount).toBe(30);
  });

  it('reads a file of another extension by what it starts with', async () => {
    expect((await readImportedFile(logFile(log, 'flight.bin'))).path).toBe('log');
    await expect(readImportedFile(new File(['﻿ {}'], 'run.txt'))).rejects.toThrow('format must be "dronelab.quad-run" or "dronelab.axis-run", got nothing');
  });

  it('says what is wrong with a file on the log path that holds no log', async () => {
    await expect(readImportedFile(new File(['roll recovery'], 'flight.dlog'))).rejects.toThrow('not a log: no intact LOG_START in any header copy');
  });

  it('reads a .json as JSON whatever it holds', async () => {
    await expect(readImportedFile(logFile(log, 'run.json'))).rejects.toThrow(/JSON/);
  });

  it.each(['flight.dlog', 'flight.bin', 'flight'])('refuses %s over 256 MB on the log path before reading it', async (name) => {
    const file = sized(logFile(log, name), LOG_IMPORT_LIMIT_BYTES + 1);
    const read = vi.spyOn(file, 'arrayBuffer');
    await expect(readImportedFile(file)).rejects.toThrow('the log is 256.0 MB, over the 256 MB a log may be');
    expect(read).not.toHaveBeenCalled();
    expect(LOG_IMPORT_LIMIT_BYTES).toBe(256 * 2 ** 20);
  });

  it('reads a log of exactly 256 MB', async () => {
    const read = await readImportedFile(sized(logFile(log), LOG_IMPORT_LIMIT_BYTES));
    expect(read.path).toBe('log');
  });

  it.each(['run.json', 'run'])('does not refuse %s on the JSON path by its size', async (name) => {
    const file = sized(new File(['{}'], name), 300 * 2 ** 20);
    await expect(readImportedFile(file)).rejects.toThrow('format must be "dronelab.quad-run" or "dronelab.axis-run", got nothing');
  });

  it('reads only the first bytes of a file of another extension to pick its path', async () => {
    const file = logFile(log, 'flight.bin');
    const slice = vi.spyOn(file, 'slice');
    await readImportedFile(file);
    expect(slice).toHaveBeenCalledWith(0, 4096);
  });

  it('reads nothing of a .json or a .dlog to pick its path', async () => {
    for (const name of ['flight.dlog', 'run.json']) {
      const file = logFile(log, name);
      const slice = vi.spyOn(file, 'slice');
      await readImportedFile(file).catch(() => {});
      expect(slice).not.toHaveBeenCalled();
    }
  });
});

describe('sha256Id', () => {
  it('is the first 32 bits of the SHA-256, big-endian', async () => {
    const file = bytes('{"format":"dronelab.quad-run"}');
    expect(await sha256Id(file)).toBe(createHash('sha256').update(file).digest().readUInt32BE(0));
  });

  it('gives the same file the same id, and two files a byte apart different ones', async () => {
    const a = bytes('{"version":2}');
    const b = bytes('{"version":3}');
    expect(await sha256Id(a)).toBe(await sha256Id(a.slice()));
    expect(await sha256Id(a)).not.toBe(await sha256Id(b));
  });
});

describe('recordingFileHash', () => {
  const json = JSON.stringify(axisRecording());
  const hashOf = async (text: string, name = 'run.json') => {
    const read = await readImportedFile(new File([text], name));
    if (read.path !== 'json') throw new Error('not read as JSON');
    return recordingFileHash(read.recording);
  };

  it('is the sha256Id of the file a recording was read from, whatever its extension', async () => {
    expect(await hashOf(json)).toBe(createHash('sha256').update(json).digest().readUInt32BE(0));
    expect(await hashOf(`\n${json}`, 'run.txt')).toBe(createHash('sha256').update(`\n${json}`).digest().readUInt32BE(0));
  });

  it('gives the same file the same hash, and one a byte longer another', async () => {
    expect(await hashOf(json, 'again.json')).toBe(await hashOf(json));
    expect(await hashOf(`${json} `)).not.toBe(await hashOf(json));
  });

  it('knows no hash of a recording not read from a file', () => {
    expect(recordingFileHash(parseRecording(JSON.parse(json)))).toBeUndefined();
  });
});
