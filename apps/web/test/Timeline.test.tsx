// @vitest-environment happy-dom
import { cleanup, render, screen } from '@testing-library/react';
import { afterEach, expect, it } from 'vitest';

import { Timeline, type TimelineProps } from '../src/Timeline';
import type { TimelineControls } from '../src/useTimeline';

const noop = () => {};
const controls: TimelineControls = {
  playing: true,
  speed: 1,
  togglePlay: noop,
  play: noop,
  step: noop,
  reset: noop,
  runToEnd: noop,
  setSpeed: noop,
};
const props: TimelineProps = { controls, tick: 4999, done: false, controlDtS: 0.002, durationS: 10 };
const ended: TimelineProps = { ...props, controls: { ...controls, playing: false }, tick: 5001, done: true };

afterEach(cleanup);

it.each(['Pause', 'Step 2 ms', 'Run to end'])('hands focus to Reset when %s goes disabled at the end', (name) => {
  const view = render(<Timeline {...props} />);
  screen.getByRole('button', { name }).focus();

  view.rerender(<Timeline {...ended} />);
  expect(document.activeElement).toBe(screen.getByRole('button', { name: 'Reset' }));
});

it('leaves a button outside the timeline alone when the end disables it too', () => {
  const Page = ({ done }: { done: boolean }) => (
    <>
      <button type="button" disabled={done}>
        Elsewhere
      </button>
      <Timeline {...(done ? ended : props)} />
    </>
  );
  const view = render(<Page done={false} />);
  screen.getByRole('button', { name: 'Elsewhere' }).focus();
  view.rerender(<Page done />);
  expect(document.activeElement).not.toBe(screen.getByRole('button', { name: 'Reset' }));
});

it('leaves focus alone when it was not on a control the end disables', () => {
  const view = render(<Timeline {...props} />);
  const speed = screen.getByRole('combobox', { name: 'Speed' });
  speed.focus();
  view.rerender(<Timeline {...ended} />);
  expect(document.activeElement).toBe(speed);

  cleanup();
  const other = render(<Timeline {...props} />);
  other.rerender(<Timeline {...ended} />);
  expect(document.activeElement).toBe(document.body);
});
