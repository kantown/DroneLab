// @vitest-environment happy-dom
import { cleanup, fireEvent, render, screen, within } from '@testing-library/react';
import { renderToStaticMarkup } from 'react-dom/server';
import { afterEach, expect, it, vi } from 'vitest';

import { LogProgress, Timeline, type TimelineMarker, type TimelineProps } from '../src/Timeline';
import type { TimelineControls } from '../src/useTimeline';

const noop = () => {};
const controls: TimelineControls = { playing: false, speed: 1, togglePlay: noop, play: noop, step: noop, reset: noop, runToEnd: noop, setSpeed: noop };
const markers: TimelineMarker[] = [
  { timeS: 0.5, kind: 'release', label: 'Release' },
  { timeS: 2.5, kind: 'arm', label: 'ARM' },
  { timeS: 7.5, kind: 'disarm', label: 'DISARM' },
];
const props = (onSeek = noop, change: Partial<TimelineProps> = {}): TimelineProps => ({
  controls,
  tick: 0,
  done: false,
  controlDtS: 0.002,
  durationS: 10,
  scrub: { timeS: 1.234, markers, onSeek },
  ...change,
});

afterEach(cleanup);

const range = () => screen.getByRole<HTMLInputElement>('slider', { name: 'Time' });

it('shows the playhead’s time on a scrubber over the whole log', () => {
  render(<Timeline {...props()} />);
  expect(range()).toMatchObject({ min: '0', max: '5000', step: '1', value: '617' });
  expect(range().getAttribute('aria-valuetext')).toBe('1.234 s');
  expect(screen.getByText(/^t = /).textContent).toBe('t = 1.234 s / 10 s');
  expect(screen.getByRole('group', { name: 'Timeline' }).className).toBe('timeline timeline-scrubbed');
});

it('seeks to where the scrubber is moved, a control period a step', () => {
  const onSeek = vi.fn();
  render(<Timeline {...props(onSeek)} />);
  fireEvent.change(range(), { target: { value: '2250' } });
  expect(onSeek).toHaveBeenLastCalledWith(4.5);
});

it('seeks to the log’s very end from the scrubber’s, at an f32 period that does not divide the log', () => {
  const onSeek = vi.fn();
  const dtS = Math.fround(0.002);
  const view = render(<Timeline {...props(onSeek, { controlDtS: dtS, durationS: 0.598, scrub: { timeS: 0.1, markers: [], onSeek } })} />);
  expect(range()).toMatchObject({ max: '299', value: '50' });
  fireEvent.change(range(), { target: { value: '298' } });
  expect(onSeek).toHaveBeenLastCalledWith(298 * dtS);
  fireEvent.change(range(), { target: { value: '299' } });
  expect(onSeek).toHaveBeenLastCalledWith(0.598);
  view.rerender(<Timeline {...props(onSeek, { controlDtS: dtS, durationS: 0.598, scrub: { timeS: 0.598, markers: [], onSeek } })} />);
  expect(range().value).toBe('299');

  // A log from a clock that drifts ends a fraction of a period past its last whole one.
  view.rerender(<Timeline {...props(onSeek, { controlDtS: dtS, durationS: 0.5987, scrub: { timeS: 0.1, markers: [], onSeek } })} />);
  expect(range().max).toBe('299');
  fireEvent.change(range(), { target: { value: '299' } });
  expect(onSeek).toHaveBeenLastCalledWith(0.5987);

  view.rerender(<Timeline {...props(onSeek, { controlDtS: 0, durationS: 0.598, scrub: { timeS: 0.25, markers: [], onSeek } })} />);
  expect(range()).toMatchObject({ max: '598', value: '250' });
  view.rerender(<Timeline {...props(onSeek, { durationS: 0, scrub: { timeS: 0, markers: [], onSeek } })} />);
  expect(range()).toMatchObject({ max: '1', value: '0' });
  fireEvent.change(range(), { target: { value: '1' } });
  expect(onSeek).toHaveBeenLastCalledWith(0);
});

it('marks the log’s markers along it, ARM and DISARM among them', () => {
  render(<Timeline {...props()} />);
  const items = within(screen.getByRole('list', { name: 'Markers' })).getAllByRole('listitem');
  expect(items.map((item) => item.textContent)).toEqual(['Release at 0.500 s', 'ARM at 2.500 s', 'DISARM at 7.500 s']);
  expect(items.map((item) => item.className)).toEqual([
    'timeline-marker timeline-marker-release',
    'timeline-marker timeline-marker-arm',
    'timeline-marker timeline-marker-disarm',
  ]);
  expect(items.map((item) => item.style.getPropertyValue('--at'))).toEqual(['0.05', '0.25', '0.75']);
  expect(items[1]!.title).toBe('ARM at 2.500 s');
});

it('lists no markers for a log without any, and puts a marker of an empty log at the start', () => {
  const view = render(<Timeline {...props(noop, { scrub: { timeS: 0, markers: [], onSeek: noop } })} />);
  expect(screen.queryByRole('list', { name: 'Markers' })).toBeNull();
  view.rerender(<Timeline {...props(noop, { durationS: 0, scrub: { timeS: 0, markers: [markers[0]!], onSeek: noop } })} />);
  expect(screen.getByRole('listitem').style.getPropertyValue('--at')).toBe('0');
});

it('turns the scrubber off with the other controls', () => {
  render(<Timeline {...props(noop, { disabled: true })} />);
  expect(range().disabled).toBe(true);
});

it('has no scrubber for a sim run, which only goes forward', () => {
  render(<Timeline {...props(noop, { scrub: undefined, tick: 617 })} />);
  expect(screen.queryByRole('slider')).toBeNull();
  expect(screen.getByRole('group', { name: 'Timeline' }).className).toBe('timeline');
  expect(screen.getByText(/^t = /).textContent).toBe('t = 1.234 s / 10 s');
});

it('says how far through a log the playhead is', () => {
  expect(renderToStaticMarkup(<LogProgress playing timeS={2.5} durationS={10} />)).toBe('<p class="verdict-chip run-progress">Playing… 25 %</p>');
  expect(renderToStaticMarkup(<LogProgress playing={false} timeS={9.999} durationS={10} />)).toBe('<p class="verdict-chip run-progress">Paused at 99 %</p>');
  expect(renderToStaticMarkup(<LogProgress playing={false} timeS={0} durationS={0} />)).toBe('<p class="verdict-chip run-progress">Paused at 100 %</p>');
});
