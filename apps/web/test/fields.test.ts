import { describe, expect, it } from 'vitest';

import { parseNonNegative, parseSigned } from '../src/fields';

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
