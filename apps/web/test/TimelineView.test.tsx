import { renderToStaticMarkup } from 'react-dom/server';
import { expect, it } from 'vitest';

import { RunProgress, Timeline, type TimelineProps } from '../src/Timeline';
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

const render = (props: Partial<TimelineProps> = {}, over: Partial<TimelineControls> = {}) =>
  renderToStaticMarkup(
    <Timeline controls={{ ...controls, ...over }} tick={0} done={false} controlDtS={0.002} durationS={10} {...props} />,
  );

const button = (html: string, name: string) => {
  const match = [...html.matchAll(/<button([^>]*)>(.*?)<\/button>/g)].find((m) => m[2]?.replace(/<[^>]+>/g, '') === name);
  if (!match) throw new Error(`no button "${name}" in ${html}`);
  return { disabled: / disabled=""/.test(match[1] ?? '') };
};

it('toggles one button between Pause while playing and Play while paused', () => {
  expect(button(render(), 'Pause').disabled).toBe(false);
  expect(button(render({}, { playing: false }), 'Play').disabled).toBe(false);
  expect(render()).not.toMatch(/>Play</);
});

it('labels Step with the controller tick it advances', () => {
  expect(button(render(), 'Step 2 ms').disabled).toBe(false);
  expect(button(render({ controlDtS: 0.0025 }), 'Step 2.5 ms').disabled).toBe(false);
});

it('disables Play, Step and Run to end once the run is done, but not Reset', () => {
  const html = render({ done: true, tick: 5001 }, { playing: false });
  expect(button(html, 'Play').disabled).toBe(true);
  expect(button(html, 'Step 2 ms').disabled).toBe(true);
  expect(button(html, 'Run to end').disabled).toBe(true);
  expect(button(html, 'Reset').disabled).toBe(false);
});

it('disables every control, Reset and speed too, mid-run', () => {
  const html = render({ disabled: true, tick: 2500 }, { playing: false });
  for (const name of ['Play', 'Step 2 ms', 'Reset', 'Run to end']) expect(button(html, name).disabled, name).toBe(true);
  expect(html).toMatch(/<select[^>]* disabled=""/);
  expect(render()).not.toMatch(/<select[^>]* disabled=""/);
});

it('offers the speeds from the spec with the current one selected', () => {
  const html = render({}, { speed: 0.5 });
  expect([...html.matchAll(/<option[^>]*>([^<]+)<\/option>/g)].map((m) => m[1])).toEqual(['0.1×', '0.5×', '1×', '2×', '10×']);
  expect(html).toMatch(/<option value="0.5" selected="">/);
  expect(html).toMatch(/<label class="timeline-speed"><span class="bar-label">Speed<\/span><select/);
});

it('shows the sim time to the millisecond out of the duration', () => {
  const text = (html: string) => html.replace(/<[^>]+>/g, '');
  expect(text(render())).toContain('t = 0.000 s / 10 s');
  expect(text(render({ tick: 1 }))).toContain('t = 0.002 s / 10 s');
  expect(text(render({ tick: 5001, done: true }))).toContain('t = 10.000 s / 10 s');
  // Kept whole, so that a narrow bar breaks the readout before the duration rather than inside it.
  expect(render()).toContain('<span class="timeline-of">/ 10 s</span>');
});

it('reports progress while running or paused, in place of a verdict', () => {
  const at = (playing: boolean, tick: number) =>
    renderToStaticMarkup(<RunProgress playing={playing} tick={tick} controlDtS={0.002} durationS={10} />);
  expect(at(true, 2501)).toContain('Running… 50 %');
  expect(at(false, 0)).toContain('Paused at 0 %');
});
