import { expect, it } from 'vitest';

import { headingDeg } from '../src/heading';
import { about } from './quad-samples';

it('reads the heading clockwise from north, from 0 to 359', () => {
  expect(headingDeg({ positionM: { x: 0, y: 0, z: 0 }, attitude: about('z', -90) })).toBe(270);
  expect(headingDeg({ positionM: { x: 0, y: 0, z: 0 }, attitude: about('z', -0.2) })).toBe(0);
  expect(headingDeg({ positionM: { x: 0, y: 0, z: 0 }, attitude: about('z', 359.6) })).toBe(0);
});
