import { describe, expect, it } from 'vitest';

import { parseInRange, parseNonNegative, parseSigned, sameValues, show } from '../src/fields';

describe('parseSigned', () => {
  it('reads plain, signed and exponent forms', () => {
    expect(['0.3', '.5', '3.', '+1', '-2', '-1e-3', ' 2 ', '0'].map(parseSigned)).toEqual([0.3, 0.5, 3, 1, -2, -0.001, 2, 0]);
  });

  it('rejects text that is not a plain number', () => {
    const texts = ['', 'abc', '1,5', '0x10', 'Infinity', 'NaN', '1e', '--1', '1 2'];
    expect(texts.map(parseSigned)).toEqual(texts.map(() => null));
  });

  it('rejects a value float32 cannot hold as finite', () => {
    expect(parseSigned('-3e38')).toBe(-3e38);
    expect(parseSigned('1e39')).toBeNull();
    expect(parseSigned('-1e39')).toBeNull();
  });
});

describe('parseNonNegative', () => {
  it('reads what parseSigned does without a minus sign, negative exponents included', () => {
    expect(['0.3', '+1', '1e-3', ' 2 ', '0'].map(parseNonNegative)).toEqual([0.3, 1, 0.001, 2, 0]);
  });

  it('rejects a minus sign, even on zero', () => {
    expect(['-1', ' -0.5', '-0'].map(parseNonNegative)).toEqual([null, null, null]);
  });

  it('rejects a value float32 cannot hold as finite', () => {
    expect(parseNonNegative('3e38')).toBe(3e38);
    expect(parseNonNegative('1e39')).toBeNull();
  });
});

describe('parseInRange', () => {
  it('reads what parseSigned does inside the range, its ends included', () => {
    expect(['-180', '180', '0', ' 12.5 ', '-1e2'].map((t) => parseInRange(t, -180, 180))).toEqual([-180, 180, 0, 12.5, -100]);
  });

  it('rejects a value just outside the range, and text parseSigned rejects', () => {
    expect(['-180.001', '180.001', '1e39', 'abc', ''].map((t) => parseInRange(t, -180, 180))).toEqual([null, null, null, null, null]);
  });
});

describe('show', () => {
  it('rounds to six significant digits and drops trailing zeros', () => {
    expect([0.1 + 0.2, 229.18311805232929, 0.06, -22.918311805232928, 1e-7, 0].map((v) => show(v))).toEqual([
      '0.3',
      '229.183',
      '0.06',
      '-22.9183',
      '1e-7',
      '0',
    ]);
  });

  it('takes more digits when asked, as a latitude in degrees needs', () => {
    expect(show(52.213200000001, 10)).toBe('52.2132');
    expect(show(52.21321234567, 10)).toBe('52.21321235');
  });
});

describe('sameValues', () => {
  const tree = { a: 1, b: { c: 2, d: { e: 3 } } };

  it('holds for equal trees in other objects', () => {
    expect(sameValues(tree, structuredClone(tree))).toBe(true);
    expect(sameValues(2, 2)).toBe(true);
  });

  it('fails on a number that differs at any depth, or on a key one tree lacks', () => {
    expect(sameValues(tree, { ...tree, a: 0 })).toBe(false);
    expect(sameValues(tree, { ...tree, b: { ...tree.b, d: { e: 4 } } })).toBe(false);
    expect(sameValues(tree, { ...tree, f: 5 })).toBe(false);
    expect(sameValues({ ...tree, f: 5 }, tree)).toBe(false);
    expect(sameValues(tree, { a: 1, b: 2 })).toBe(false);
    expect(sameValues(null, tree)).toBe(false);
  });
});
