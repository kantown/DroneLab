import { defaultQuadParams } from '@dronelab/physics';
import { expect, it } from 'vitest';

import { show } from '../src/fields';
import { MOTOR_FIELDS } from '../src/MotorsPanel';

it('turns percentages into thrust scales, and refuses what is not a number from 0 to 100', () => {
  const scale = defaultQuadParams.motorThrustScale;
  const rearRight = MOTOR_FIELDS.find((field) => field.key === 'motorRearRight')!;

  const weak = rearRight.set(scale, rearRight.parse('70')!);
  expect(weak).toEqual({ ...scale, motorRearRight: 0.7 });
  expect(show(rearRight.get(weak))).toBe('70');
  expect(['0', '100', ' 12.5 '].map(rearRight.parse)).toEqual([0, 100, 12.5]);
  expect(['-1', '-0', '100.5', '1e3', 'abc', '', 'NaN'].map(rearRight.parse)).toEqual(Array(7).fill(null));
});
