// @vitest-environment happy-dom
import { cleanup, fireEvent, render, screen } from '@testing-library/react';
import { useState } from 'react';
import { afterEach, expect, it } from 'vitest';

import { Tabs } from '../src/Tabs';

afterEach(cleanup);

function Kept() {
  const [text, setText] = useState('');
  return <input aria-label="Kept field" value={text} onChange={(e) => setText(e.target.value)} />;
}

function Picker() {
  const [selected, setSelected] = useState('b');
  return (
    <Tabs
      label="Letters"
      tabs={[
        { id: 'a', label: 'Alpha', panel: <p>Alpha panel</p> },
        { id: 'b', label: 'Beta', panel: <Kept />, keep: true },
        { id: 'c', label: 'Gamma', panel: <p>Gamma panel</p> },
      ]}
      selected={selected}
      onSelect={setSelected}
      aside={<p>Beside the tabs</p>}
    />
  );
}

const tab = (name: string) => screen.getByRole('tab', { name });
const selected = () => screen.getByRole('tab', { selected: true }).textContent;

it('names its tablist, selects one tab, and ties each tab to its panel', () => {
  render(<Picker />);
  expect(screen.getByRole('tablist', { name: 'Letters' })).toBeTruthy();
  expect(screen.getAllByRole('tab').map((t) => [t.textContent, t.getAttribute('aria-selected'), t.tabIndex])).toEqual([
    ['Alpha', 'false', -1],
    ['Beta', 'true', 0],
    ['Gamma', 'false', -1],
  ]);
  for (const t of screen.getAllByRole('tab')) {
    const panel = document.getElementById(t.getAttribute('aria-controls')!)!;
    expect(panel.getAttribute('role')).toBe('tabpanel');
    expect(panel.getAttribute('aria-labelledby')).toBe(t.id);
    expect(panel.hidden).toBe(t.getAttribute('aria-selected') !== 'true');
  }
  expect(screen.getByRole('tabpanel', { name: 'Beta' })).toBeTruthy();
  expect(screen.getByText('Beside the tabs')).toBeTruthy();
});

it('selects a tab on a click, rendering its panel only while selected unless it is kept', () => {
  render(<Picker />);
  expect(screen.queryByText('Alpha panel')).toBeNull();
  fireEvent.click(tab('Alpha'));
  expect(selected()).toBe('Alpha');
  expect(screen.getByRole('tabpanel', { name: 'Alpha' }).textContent).toBe('Alpha panel');
  expect(screen.queryByText('Gamma panel')).toBeNull();
  // Kept: mounted, hidden.
  expect(screen.queryByRole('tabpanel', { name: 'Beta' })).toBeNull();
  expect(screen.getByLabelText('Kept field')).toBeTruthy();
});

it('keeps a kept panel mounted, and what it holds, through other tabs', () => {
  render(<Picker />);
  fireEvent.change(screen.getByLabelText('Kept field'), { target: { value: 'typed' } });
  fireEvent.click(tab('Gamma'));
  fireEvent.click(tab('Beta'));
  expect(screen.getByLabelText<HTMLInputElement>('Kept field').value).toBe('typed');
});

it('moves the selection and the focus with the arrow keys, wrapping, and to the ends with Home and End', () => {
  render(<Picker />);
  tab('Beta').focus();
  const keys: [string, string][] = [
    ['ArrowRight', 'Gamma'],
    ['ArrowRight', 'Alpha'],
    ['ArrowLeft', 'Gamma'],
    ['ArrowLeft', 'Beta'],
    ['Home', 'Alpha'],
    ['End', 'Gamma'],
  ];
  for (const [key, name] of keys) {
    fireEvent.keyDown(document.activeElement!, { key });
    expect([key, selected(), document.activeElement?.textContent]).toEqual([key, name, name]);
    expect(tab(name).tabIndex).toBe(0);
    expect(screen.getByRole('tabpanel', { name })).toBeTruthy();
  }
});

it('leaves any other key to the page', () => {
  render(<Picker />);
  for (const key of ['ArrowDown', 'ArrowUp', 'Enter', 'a']) {
    expect(fireEvent.keyDown(tab('Beta'), { key }), key).toBe(true);
    expect(selected()).toBe('Beta');
  }
  expect(fireEvent.keyDown(tab('Beta'), { key: 'ArrowRight' })).toBe(false);
});
