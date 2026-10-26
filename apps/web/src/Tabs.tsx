import { useId, useRef, type KeyboardEvent, type ReactNode } from 'react';

import './tabs.css';

export interface Tab<T extends string> {
  id: T;
  label: string;
  panel: ReactNode;
  // Mounted, hidden, while another tab is selected, so that it keeps what it holds; otherwise it
  // renders only while selected.
  keep?: boolean;
}

export interface TabsProps<T extends string> {
  label: string;
  tabs: readonly Tab<T>[];
  selected: T;
  onSelect(id: T): void;
  // Beside the tabs, for what applies to every panel.
  aside?: ReactNode;
}

const STEP: Partial<Record<string, number>> = { ArrowLeft: -1, ArrowRight: 1 };

// Selection follows focus: the arrow keys move between the tabs, Home and End go to the first and the last.
export function Tabs<T extends string>({ label, tabs, selected, onSelect, aside }: TabsProps<T>) {
  const id = useId();
  const buttons = useRef<(HTMLButtonElement | null)[]>([]);
  const at = tabs.findIndex((tab) => tab.id === selected);

  const onKeyDown = (e: KeyboardEvent) => {
    const step = STEP[e.key];
    const next = e.key === 'Home' ? 0 : e.key === 'End' ? tabs.length - 1 : step === undefined ? null : (at + step + tabs.length) % tabs.length;
    if (next === null) return;
    e.preventDefault();
    onSelect(tabs[next]!.id);
    buttons.current[next]?.focus();
  };

  return (
    <>
      <div className="tabs-bar">
        <div className="tabs" role="tablist" aria-label={label} onKeyDown={onKeyDown}>
          {tabs.map((tab, i) => (
            <button
              key={tab.id}
              ref={(el) => {
                buttons.current[i] = el;
              }}
              type="button"
              role="tab"
              id={`${id}-tab-${i}`}
              aria-selected={i === at}
              aria-controls={`${id}-panel-${i}`}
              tabIndex={i === at ? 0 : -1}
              onClick={() => onSelect(tab.id)}
            >
              {tab.label}
            </button>
          ))}
        </div>
        {aside}
      </div>
      {tabs.map((tab, i) => (
        <div key={tab.id} className="tab-panel" role="tabpanel" id={`${id}-panel-${i}`} aria-labelledby={`${id}-tab-${i}`} hidden={i !== at} tabIndex={0}>
          {(i === at || tab.keep) && tab.panel}
        </div>
      ))}
    </>
  );
}
