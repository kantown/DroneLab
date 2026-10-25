import { describe, expect, it } from 'vitest';

import { createRng, type Rng } from '../src/index';

const draw = (rng: Rng, n: number, next: (rng: Rng) => number) => Array.from({ length: n }, () => next(rng));

// Its first word is 0, found by searching every seed: the worst case for the log in Box–Muller.
const ZERO_FIRST_WORD_SEED = 3880103276;

describe('createRng', () => {
  it('gives seed 42 the same words every time, so a change of algorithm shows', () => {
    expect(draw(createRng(42), 8, (r) => r.uint32())).toEqual([
      1264412219, 1947509147, 3919439299, 1251167922, 656401615, 478193053, 3278332503, 1360198844,
    ]);
  });

  it('gives seed 42 the same normals every time', () => {
    expect(draw(createRng(42), 4, (r) => r.normal())).toEqual([
      -0.7996212637643689, -0.5666055853628813, 0.4406686826034102, -0.6907672129247758,
    ]);
  });

  it('gives different seeds, even neighbours, different words at every position', () => {
    const streams = [0, 1, 2, 42, 2 ** 32 - 1].map((seed) => draw(createRng(seed), 16, (r) => r.uint32()));
    for (let i = 0; i < 16; i++) {
      expect(new Set(streams.map((words) => words[i])).size).toBe(streams.length);
    }
  });

  it.each([
    ['negative', -1],
    ['2^32', 2 ** 32],
    ['a fraction', 0.5],
    ['NaN', Number.NaN],
    ['infinite', Number.POSITIVE_INFINITY],
  ])('rejects a seed that is %s', (_, seed) => {
    expect(() => createRng(seed)).toThrow(new Error(`seed must be a whole number in [0, 4294967295], got ${seed}`));
  });
});

describe('uint32', () => {
  it('stays a whole number in [0, 2^32)', () => {
    const words = draw(createRng(7), 10_000, (r) => r.uint32());
    expect(words.every((w) => Number.isInteger(w) && w >= 0 && w < 2 ** 32)).toBe(true);
    expect(words.some((w) => w >= 2 ** 31)).toBe(true);
  });
});

describe('uniform', () => {
  it('is the next word over 2^32', () => {
    const words = draw(createRng(42), 4, (r) => r.uint32());
    expect(draw(createRng(42), 4, (r) => r.uniform())).toEqual(words.map((w) => w / 2 ** 32));
  });
});

describe('normal', () => {
  it('takes exactly two words per draw', () => {
    const normals = createRng(42);
    const words = createRng(42);
    for (let i = 0; i < 5; i++) {
      normals.normal();
      words.uint32();
      words.uint32();
      expect(normals.uint32()).toBe(words.uint32());
    }
  });

  it('stays finite when the radius word is 0', () => {
    expect(createRng(ZERO_FIRST_WORD_SEED).uint32()).toBe(0);
    expect(Number.isFinite(createRng(ZERO_FIRST_WORD_SEED).normal())).toBe(true);
  });

  it('has mean 0, sigma 1 and normal tails over 100000 draws', () => {
    const n = 100_000;
    const z = draw(createRng(42), n, (r) => r.normal());
    const mean = z.reduce((sum, x) => sum + x, 0) / n;
    const sigma = Math.sqrt(z.reduce((sum, x) => sum + (x - mean) ** 2, 0) / (n - 1));
    const within = (k: number) => z.filter((x) => Math.abs(x) < k).length / n;

    // About 5 standard errors each: 1/sqrt(n) for the mean, 1/sqrt(2n) for sigma and
    // sqrt(p(1 - p)/n) for a share p.
    expect(Math.abs(mean)).toBeLessThan(0.016);
    expect(Math.abs(sigma - 1)).toBeLessThan(0.011);
    expect(Math.abs(within(1) - 0.6827)).toBeLessThan(0.0074);
    expect(Math.abs(within(2) - 0.9545)).toBeLessThan(0.0033);
  });
});
