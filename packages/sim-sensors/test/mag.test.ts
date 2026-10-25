import { describe, expect, it } from 'vitest';

import { checkMagParams, createMagnetometer, createRng, hmc5883lMagParams, idealMagParams, type MagInput, type MagParams } from '../src/index';

const level = { w: 1, x: 0, y: 0, z: 0 };
const field = { x: 18.5, y: 1.8, z: 46.2 };
const yawed = (rad: number) => ({ w: Math.cos(rad / 2), x: 0, y: 0, z: Math.sin(rad / 2) });

const readings = (seed: number, paramsAt: (i: number) => MagParams, n: number, input: MagInput = { attitude: level, fieldUt: field }) => {
  const mag = createMagnetometer(seed);
  return Array.from({ length: n }, (_, i) => mag.sense(input, paramsAt(i)));
};
const reads = (seed: number, paramsAt: (i: number) => MagParams, n: number, input?: MagInput) => readings(seed, paramsAt, n, input).map((r) => r!.fieldUt);

describe('createMagnetometer', () => {
  it('reads the world field in body axes: level it is the field, yawed 90° right north reads on the left', () => {
    expect(reads(1, () => idealMagParams, 1)[0]).toEqual(field);
    const [right] = reads(1, () => idealMagParams, 1, { attitude: yawed(Math.PI / 2), fieldUt: field });
    expect(right!.x).toBeCloseTo(field.y, 12);
    expect(right!.y).toBeCloseTo(-field.x, 12);
    expect(right!.z).toBeCloseTo(field.z, 12);
  });

  it('turns the reading with the body: rolled upside down, down reads up', () => {
    const [flipped] = reads(1, () => idealMagParams, 1, { attitude: { w: 0, x: 1, y: 0, z: 0 }, fieldUt: field });
    expect(flipped!.x).toBeCloseTo(field.x, 12);
    expect(flipped!.y).toBeCloseTo(-field.y, 12);
    expect(flipped!.z).toBeCloseTo(-field.z, 12);
  });

  it('adds the hard-iron offset in body axes and three normals of its seed times sigma: x, y, z', () => {
    const params: MagParams = { sigmaUt: 0.3, offsetUt: { x: 5, y: -12, z: 3 }, outage: false };
    const rng = createRng(4);
    const input = { attitude: yawed(1.1), fieldUt: field };
    const ideal = reads(4, () => idealMagParams, 1, input)[0]!;
    for (const r of reads(4, () => params, 3, input)) {
      const z = [rng.normal(), rng.normal(), rng.normal()];
      expect(r).toEqual({ x: ideal.x + 5 + 0.3 * z[0]!, y: ideal.y - 12 + 0.3 * z[1]!, z: ideal.z + 3 + 0.3 * z[2]! });
    }
  });

  it('draws at sigma 0 too, and keeps its stream for a seed', () => {
    const switchedOn = reads(9, (i) => (i < 10 ? idealMagParams : hmc5883lMagParams), 20);
    expect(switchedOn.slice(10)).toEqual(reads(9, () => hmc5883lMagParams, 20).slice(10));
    expect(reads(9, () => hmc5883lMagParams, 5)).not.toEqual(reads(10, () => hmc5883lMagParams, 5));
  });

  it('reads nothing during an outage and the readings of an unbroken run after it', () => {
    const broken = readings(6, (i) => ({ ...hmc5883lMagParams, outage: i >= 5 && i < 25 }), 40);
    expect(broken.map((r) => r === null)).toEqual(Array.from({ length: 40 }, (_, i) => i >= 5 && i < 25));
    expect(broken.slice(25)).toEqual(readings(6, () => hmc5883lMagParams, 40).slice(25));
  });

  it('rejects bad params before drawing', () => {
    const mag = createMagnetometer(13);
    const input = { attitude: level, fieldUt: field };
    expect(() => mag.sense(input, { ...hmc5883lMagParams, offsetUt: { x: 0, y: Number.NaN, z: 0 } })).toThrow(
      new Error('params.offsetUt.y must be finite as float32, got NaN'),
    );
    expect(mag.sense(input, hmc5883lMagParams)).toEqual(createMagnetometer(13).sense(input, hmc5883lMagParams));
  });
});

describe('hmc5883lMagParams', () => {
  it('is the data sheet 2 milligauss noise floor without an offset, frozen', () => {
    expect(hmc5883lMagParams).toEqual({ sigmaUt: 0.2, offsetUt: { x: 0, y: 0, z: 0 }, outage: false });
    expect(idealMagParams).toEqual({ sigmaUt: 0, offsetUt: { x: 0, y: 0, z: 0 }, outage: false });
    expect([hmc5883lMagParams, idealMagParams].every(Object.isFrozen)).toBe(true);
  });
});

describe('checkMagParams', () => {
  it.each([Number.NaN, -0.1, 1e39])('rejects sigmaUt = %s', (value) => {
    expect(() => checkMagParams({ ...hmc5883lMagParams, sigmaUt: value }, 'scenario.mag.params')).toThrow(
      new Error(`scenario.mag.params.sigmaUt must be >= 0 and finite as float32, got ${value}`),
    );
  });

  it('rejects an outage that is not a boolean', () => {
    expect(() => checkMagParams({ ...hmc5883lMagParams, outage: 'no' as unknown as boolean })).toThrow(new Error('params.outage must be a boolean, got no'));
  });
});
