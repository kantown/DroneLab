import { act } from '@testing-library/react';
import { vi } from 'vitest';

// requestAnimationFrame under the test's control: frames run only when the test calls frame(ms).
export function fakeFrames() {
  const queue = new Map<number, FrameRequestCallback>();
  let nextId = 1;
  let nowMs = 0;
  vi.stubGlobal('requestAnimationFrame', (callback: FrameRequestCallback) => {
    queue.set(nextId, callback);
    return nextId++;
  });
  vi.stubGlobal('cancelAnimationFrame', (id: number) => queue.delete(id));

  return {
    get pending() {
      return queue.size;
    },
    // Advances the frame clock by ms and runs every callback that was waiting for a frame.
    frame(ms: number) {
      nowMs += ms;
      const due = [...queue.values()];
      queue.clear();
      act(() => due.forEach((callback) => callback(nowMs)));
    },
  };
}
