import {
  FRAME_SCHEMA_CHUNK_MAX,
  MESSAGES,
  MESSAGE_TYPE_LOG_START,
  MESSAGE_TYPE_SCHEMA,
  encodeMessage,
  fnv1a32,
  type LogStart,
  type Message,
} from '@dronelab/protocol';

import { HEADER_INTERVAL_US, OWN_DESCRIPTION, type ContractDescription, type DescribedField } from '../src';
import { logStart, rawFrame, concat, type Timed } from './logs';

// Another contract, as test data: its description, the text a log carries, and that text's hash.
export interface Contract {
  description: ContractDescription;
  text: string;
  hash: number;
}

export function contractOf(description: ContractDescription, text = JSON.stringify(description)): Contract {
  return { description, text, hash: fnv1a32(new TextEncoder().encode(text)) };
}

// This reader's contract, changed.
export function changed(change: (description: ContractDescription) => void): Contract {
  const description = structuredClone(OWN_DESCRIPTION);
  change(description);
  return contractOf(description);
}

const camelCase = (snake: string) => snake.replace(/_([a-z0-9])/g, (_, c: string) => c.toUpperCase());
const SCALARS = new Set(['f32', 'u32', 'i32']);

// Fields with the offsets their order gives them, and the struct's size.
export function laidOut(description: ContractDescription, fields: readonly (readonly [name: string, kind: string, holds?: string])[]) {
  let size = 0;
  const out = fields.map(([name, kind, holds]): DescribedField => {
    const field: DescribedField = holds === undefined ? [name, kind, size] : [name, kind, size, holds];
    size += SCALARS.has(kind) ? 4 : description.structs[kind]!.size;
    return field;
  });
  return { size, fields: out };
}

// The byte offset of a field path in `struct`, under `description`.
export function offsetOf(description: ContractDescription, struct: string, path: string): number {
  const [name, ...rest] = path.split('.');
  const [, kind, offset] = description.structs[struct]!.fields.find(([field]) => field === name)!;
  return rest.length === 0 ? offset : offset + offsetOf(description, kind, rest.join('.'));
}

// A field the contract has and this reader's value lacks.
const FILL = 7;

const byName = (values: Record<string, number>) => new Map(Object.entries(values).map(([name, value]) => [value, name]));

// This reader's value as the contract numbers it, by name; as it is under a set the contract lacks,
// or has of the other kind.
function numbered(description: ContractDescription, set: string, value: number): number {
  const enumSet = OWN_DESCRIPTION.enums[set];
  if ((enumSet ? description.enums[set] : description.flagSets[set]) === undefined) return value;
  if (enumSet) return description.enums[set]![byName(enumSet).get(value)!]!;
  let out = 0;
  for (const [bit, name] of byName(OWN_DESCRIPTION.flagSets[set]!)) if (value & (2 ** bit)) out |= 2 ** description.flagSets[set]![name]!;
  return out >>> 0;
}

function write(description: ContractDescription, struct: string, value: Record<string, unknown> | undefined, view: DataView, at: number) {
  for (const [name, kind, offset, holds] of description.structs[struct]!.fields) {
    const part = value?.[camelCase(name)];
    if (!SCALARS.has(kind)) {
      write(description, kind, part as Record<string, unknown> | undefined, view, at + offset);
      continue;
    }
    const n = part === undefined ? FILL : holds === undefined ? (part as number) : numbered(description, holds, part as number);
    if (kind === 'f32') view.setFloat32(at + offset, n, true);
    else if (kind === 'i32') view.setInt32(at + offset, n, true);
    else view.setUint32(at + offset, n, true);
  }
}

// A message of this reader's contract, encoded by name into the contract's layout and id.
export function encodeByName(contract: Contract, message: Message): { type: number; payload: Uint8Array } {
  const name = MESSAGES.find((row) => row.type === message.type)!.name;
  const spec = contract.description.messages[name]!;
  const items = 'items' in message ? (message.items as unknown as Record<string, unknown>[]) : [];
  const payload = new Uint8Array((spec.size ?? 0) + items.length * (spec.itemSize ?? 0));
  const view = new DataView(payload.buffer);
  if (spec.payload !== undefined) write(contract.description, spec.payload, (message as { payload?: Record<string, unknown> }).payload, view, 0);
  items.forEach((item, i) => write(contract.description, spec.item!, item, view, spec.size! + i * spec.itemSize!));
  return { type: spec.id, payload };
}

// A frame the contract has as it is, such as a reserved one or a message only it has.
export interface Raw {
  raw: { type: number; payload: Uint8Array };
  timeUs: number;
}

export interface ForeignLogOptions {
  start?: LogStart;
  intervalUs?: number;
  // The description each header copy carries, by its number from 0: the contract's by default.
  copy?: (copy: number) => string | Uint8Array;
}

// A log written under `contract` as LogWriter writes one under this reader's: the header before the
// first frame, a copy before the first frame at or past each interval mark, and one at the end.
export function foreignLog(contract: Contract, entries: readonly (Timed | Raw)[], options: ForeignLogOptions = {}): Uint8Array {
  const start = { ...(options.start ?? logStart()), contractHash: contract.hash };
  const interval = options.intervalUs ?? HEADER_INTERVAL_US;
  const frames: Uint8Array[] = [];
  let sequence = 0;
  let copies = 0;
  const frame = (type: number, payload: Uint8Array, timeUs: number) => frames.push(rawFrame(type, sequence++, timeUs, payload));
  const header = (timeUs: number) => {
    const copied = options.copy?.(copies) ?? contract.text;
    const text = typeof copied === 'string' ? new TextEncoder().encode(copied) : copied;
    copies++;
    frame(MESSAGE_TYPE_LOG_START, encodeMessage({ type: MESSAGE_TYPE_LOG_START, payload: start }), timeUs);
    for (let offset = 0; offset < text.length; offset += FRAME_SCHEMA_CHUNK_MAX) {
      const items = text.subarray(offset, offset + FRAME_SCHEMA_CHUNK_MAX);
      frame(MESSAGE_TYPE_SCHEMA, encodeMessage({ type: MESSAGE_TYPE_SCHEMA, payload: { offset, totalLength: text.length }, items }), timeUs);
    }
  };
  let next: number | undefined;
  let lastUs = 0;
  for (const entry of entries) {
    if (next === undefined || entry.timeUs >= next) {
      header(entry.timeUs);
      next = (next ?? entry.timeUs) + interval;
      while (next <= entry.timeUs) next += interval;
    }
    const { type, payload } = 'raw' in entry ? entry.raw : encodeByName(contract, entry.message);
    frame(type, payload, entry.timeUs);
    lastUs = entry.timeUs;
  }
  header(lastUs);
  return concat(...frames);
}
