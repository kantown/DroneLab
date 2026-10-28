import { expect, it } from 'vitest';

import { stm32Unavailable, type HilBoard } from '../src/hil';

const hil: HilBoard = { firmware: 'hil', contract: 'match', readOnly: undefined, linkState: 'live' };

it('offers STM32 only for a connected board on the HIL firmware whose contract matches', () => {
  expect(stm32Unavailable(hil)).toBeUndefined();
  expect(stm32Unavailable(undefined)).toMatch(/^Connect a board/);
  expect(stm32Unavailable({ ...hil, linkState: 'closed' })).toMatch(/^Connect a board/);
  expect(stm32Unavailable({ ...hil, firmware: undefined })).toMatch(/not said yet/);
  expect(stm32Unavailable({ ...hil, firmware: 'diagnostics' })).toMatch(/diagnostics firmware/);
  expect(stm32Unavailable({ ...hil, contract: 'mismatch', readOnly: "the board's contract 1 is not this page's 2" })).toBe(
    "The board cannot take this page’s calls: the board's contract 1 is not this page's 2.",
  );
});
