import { useId, type KeyboardEvent } from 'react';

import { show, useDrafts } from './fields';
import './pid.css';

export interface Field<T> {
  key: string;
  label: string;
  unit: string;
  get(value: T): number;
  set(value: T, field: number): T;
  // Null for text that is not a value the field takes.
  parse(text: string): number | null;
  // Says what parse takes, under a field whose text it refuses.
  error: string;
  // Significant digits shown, 6 unless a value needs more.
  digits?: number;
}

export interface FieldGroupProps<T> {
  legend: string;
  fields: readonly Field<T>[];
  value: T;
  disabled: boolean;
  onApply(value: T): void;
}

// Enter or leaving a field applies it, Escape reverts it. What is typed stays until `value` changes
// (a field applied, the run changing it, or a reset).
export function FieldGroup<T extends object>({ legend, fields, value, disabled, onApply }: FieldGroupProps<T>) {
  const id = useId();
  const { text, edit } = useDrafts<string>(value);

  const commit = (field: Field<T>) => {
    const draft = text[field.key];
    const parsed = draft === undefined ? null : field.parse(draft);
    if (parsed === null) return;
    // Against what the field shows rather than the stored value, which can have more digits.
    if (parsed === Number(show(field.get(value), field.digits))) return edit(field.key, undefined);
    onApply(field.set(value, parsed));
  };

  const onKeyDown = (field: Field<T>) => (e: KeyboardEvent<HTMLInputElement>) => {
    if (e.key === 'Enter') commit(field);
    else if (e.key === 'Escape') edit(field.key, undefined);
  };

  return (
    <fieldset className="gains">
      <legend>{legend}</legend>
      <div className="gain-fields">
        {fields.map((field) => {
          const draft = text[field.key];
          const invalid = draft !== undefined && field.parse(draft) === null;
          const input = `${id}-${field.key}`;
          return (
            <div key={field.key} className="gain-field">
              <label htmlFor={input}>
                {field.label} {field.unit && <span className="unit">{field.unit}</span>}
              </label>
              <input
                id={input}
                type="text"
                inputMode="decimal"
                autoComplete="off"
                spellCheck={false}
                disabled={disabled}
                value={draft ?? show(field.get(value), field.digits)}
                aria-invalid={invalid}
                aria-describedby={invalid ? `${input}-error` : undefined}
                onChange={(e) => edit(field.key, e.target.value)}
                onBlur={() => commit(field)}
                onKeyDown={onKeyDown(field)}
              />
              {invalid && (
                <span id={`${input}-error`} className="field-error">
                  <span className="icon" aria-hidden="true">
                    ✗
                  </span>
                  {field.error}
                </span>
              )}
            </div>
          );
        })}
      </div>
    </fieldset>
  );
}
