import { useState } from 'react';

const NUMBER = /^\s*[+-]?(\d+\.?\d*|\.\d+)(e[+-]?\d+)?\s*$/i;

// The core and the IMU hold values as float32, where a double past ~3.4e38 is already Infinity.
export function parseSigned(text: string): number | null {
  if (!NUMBER.test(text)) return null;
  const value = Number(text);
  return Number.isFinite(Math.fround(value)) ? value : null;
}

// A negative gain turns the loop into positive feedback and a negative sigma means nothing, so a minus
// sign is rejected as a typo rather than applied.
export function parseNonNegative(text: string): number | null {
  return /^\s*-/.test(text) ? null : parseSigned(text);
}

// Text typed into fields over the values `over`. Once `over` changes (a field applied, the run
// changing it, or a reset) the drafts are stale and the fields show the run again.
export function useDrafts<K extends string>(over: object) {
  const [drafts, setDrafts] = useState<{ over: object; text: Partial<Record<K, string>> } | null>(null);
  const text: Partial<Record<K, string>> = drafts?.over === over ? drafts.text : {};
  const edit = (key: K, value: string | undefined) => {
    const next = { ...text };
    if (value === undefined) delete next[key];
    else next[key] = value;
    setDrafts({ over, text: next });
  };
  return { text, edit };
}
