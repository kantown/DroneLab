// @vitest-environment happy-dom
import { cleanup, render, screen } from '@testing-library/react';
import { Profiler } from 'react';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';

import { ViewBoundary } from '../src/ViewBoundary';

function View({ fails }: { fails: boolean }) {
  if (fails) throw new Error('a bad frame');
  return <p>The view</p>;
}

beforeEach(() => {
  // React reports each error a boundary catches.
  vi.spyOn(console, 'error').mockImplementation(() => {});
});

afterEach(() => {
  cleanup();
  vi.restoreAllMocks();
});

it('says why a view failed, and tries it again only once what it retries on changes', () => {
  const { rerender } = render(
    <ViewBoundary name="map" retry={1}>
      <View fails />
    </ViewBoundary>,
  );
  expect(screen.getByText('The map could not load: a bad frame.')).toBeTruthy();

  rerender(
    <ViewBoundary name="map" retry={1}>
      <View fails={false} />
    </ViewBoundary>,
  );
  expect(screen.queryByText('The view')).toBeNull();

  rerender(
    <ViewBoundary name="map" retry={2}>
      <View fails={false} />
    </ViewBoundary>,
  );
  expect(screen.getByText('The view')).toBeTruthy();
  expect(screen.queryByText(/could not load/)).toBeNull();
});

it('stays down when the view fails again, and without anything to retry on', () => {
  const { rerender } = render(
    <ViewBoundary name="3D view" retry={1}>
      <View fails />
    </ViewBoundary>,
  );
  rerender(
    <ViewBoundary name="3D view" retry={2}>
      <View fails />
    </ViewBoundary>,
  );
  expect(screen.getByText('The 3D view could not load: a bad frame.')).toBeTruthy();
  cleanup();

  const once = render(
    <ViewBoundary name="map">
      <View fails />
    </ViewBoundary>,
  );
  once.rerender(
    <ViewBoundary name="map">
      <View fails={false} />
    </ViewBoundary>,
  );
  expect(screen.getByText('The map could not load: a bad frame.')).toBeTruthy();
});

it('draws a working view once for each change in what it retries on, as a log plays', () => {
  const commits = vi.fn();
  const shown = (retry: number) => (
    <Profiler id="view" onRender={commits}>
      <ViewBoundary name="map" retry={retry}>
        <View fails={false} />
      </ViewBoundary>
    </Profiler>
  );
  const { rerender } = render(shown(1));
  commits.mockClear();
  rerender(shown(2));
  expect(commits).toHaveBeenCalledOnce();
});
