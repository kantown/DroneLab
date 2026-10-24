import { renderToStaticMarkup } from 'react-dom/server';
import { expect, it } from 'vitest';

import { ReplayStatus } from '../src/RecordingPanel';

it('says the replay is running until there is a check, in the live region the verdict will use', () => {
  expect(renderToStaticMarkup(<ReplayStatus check={null} />)).toBe('<p class="tool-hint" role="status">Replaying the recording…</p>');
});

it('pairs a match with a success icon and words, not colour alone', () => {
  expect(renderToStaticMarkup(<ReplayStatus check={{ matches: true }} />)).toBe(
    '<p class="verdict" role="status"><span class="icon good" aria-hidden="true">✓</span>Replay matches recording</p>',
  );
});

it('pairs a mismatch with a failure icon and the reason', () => {
  const html = renderToStaticMarkup(
    <ReplayStatus check={{ matches: false, tick: 7, reason: 'rollRad differs at tick 7: 0.1 recorded, 0.2 replayed' }} />,
  );
  expect(html).toBe(
    '<p class="verdict" role="status"><span class="icon critical" aria-hidden="true">✗</span>' +
      'Replay differs from recording: rollRad differs at tick 7: 0.1 recorded, 0.2 replayed</p>',
  );
});
