import { CONTRACT_SCHEMA, FRAME_MAX_PAYLOAD } from '@dronelab/protocol';

import type { FlagBit } from '../compare';

// A field as the description writes it: name, kind (f32, u32, i32 or a struct's name), byte offset,
// and for a u32 the enum or flag set it holds.
export type DescribedField = readonly [name: string, kind: string, offset: number, holds?: string];

export interface ContractDescription {
  constants: Record<string, number>;
  enums: Record<string, Record<string, number>>;
  // Each flag's bit number.
  flagSets: Record<string, Record<string, number>>;
  structs: Record<string, { size: number; fields: readonly DescribedField[] }>;
  messages: Record<string, { id: number; payload?: string; size?: number; item?: string; itemSize?: number; maxItems?: number; reserved?: boolean }>;
}

export const OWN_DESCRIPTION = JSON.parse(CONTRACT_SCHEMA) as ContractDescription;

export type ScalarKind = 'f32' | 'u32' | 'i32';

const SCALAR_SIZE = 4;

export const isScalar = (kind: unknown): kind is ScalarKind => kind === 'f32' || kind === 'u32' || kind === 'i32';

// A schema name as codegen names it in TS.
export const camelCase = (snake: string): string => snake.replace(/_([a-z0-9])/g, (_, c: string) => c.toUpperCase());

export interface Leaf {
  // Field names joined by dots, as the schema writes them: `position_m.x`.
  path: string;
  kind: ScalarKind;
  offset: number;
  flags?: readonly FlagBit[];
  // A u32 of a log under another contract, numbered as this reader numbers its enum or flag set.
  map?: (raw: number) => number | undefined;
}

// Every scalar of `struct`, nested structs flattened.
export function leaves(description: ContractDescription, struct: string, prefix = '', base = 0): Leaf[] {
  const spec = description.structs[struct];
  if (spec === undefined) throw new Error(`the description has no struct ${struct}`);
  return spec.fields.flatMap(([name, kind, offset, holds]): Leaf[] => {
    const path = prefix + name;
    if (!isScalar(kind)) return leaves(description, kind, `${path}.`, base + offset);
    const set = holds === undefined ? undefined : description.flagSets[holds];
    const flags = set && Object.entries(set).map(([flag, bit]) => ({ name: flag, mask: 2 ** bit }));
    return [{ path, kind, offset: base + offset, ...(flags && { flags }) }];
  });
}

export function readLeaf(view: DataView, at: number, leaf: Leaf): number {
  if (leaf.kind === 'f32') return view.getFloat32(at + leaf.offset, true);
  if (leaf.kind === 'i32') return view.getInt32(at + leaf.offset, true);
  return view.getUint32(at + leaf.offset, true);
}

const isRecord = (value: unknown): value is Record<string, unknown> => typeof value === 'object' && value !== null && !Array.isArray(value);
const whole = (value: unknown, max = FRAME_MAX_PAYLOAD): value is number => Number.isInteger(value) && (value as number) >= 0 && (value as number) <= max;

// A log's description, checked so that every read it lays out stays inside a frame the message
// layer passed: a field inside its struct, a payload inside its message, an item inside its stride.
// A struct holds only structs listed before it, as C defines them, so none holds itself.
export function parseDescription(text: string): ContractDescription {
  const d: unknown = JSON.parse(text);
  if (!isRecord(d) || ![d.structs, d.messages, d.enums, d.flagSets].every(isRecord)) throw new Error('it is not a contract description');
  const { structs, messages, enums, flagSets } = d as Record<string, Record<string, unknown>>;
  for (const [name, set] of [...Object.entries(enums!), ...Object.entries(flagSets!)]) if (!isRecord(set)) throw new Error(`set ${name} is malformed`);
  const sizes = new Map<string, number>();
  for (const [name, spec] of Object.entries(structs!)) {
    if (!isRecord(spec) || !whole(spec.size) || !Array.isArray(spec.fields)) throw new Error(`struct ${name} is malformed`);
    for (const field of spec.fields as unknown[]) {
      const [fieldName, kind, offset] = Array.isArray(field) ? (field as unknown[]) : [];
      const size = isScalar(kind) ? SCALAR_SIZE : sizes.get(kind as string);
      if (typeof fieldName !== 'string' || size === undefined || !whole(offset, spec.size - size)) throw new Error(`${name}.${String(fieldName)} is malformed`);
    }
    sizes.set(name, spec.size);
  }
  for (const [name, message] of Object.entries(messages!)) {
    if (!isRecord(message)) throw new Error(`${name} is malformed`);
    if (message.reserved === true) continue;
    const size = message.size ?? 0;
    const payload = message.payload === undefined ? 0 : sizes.get(message.payload as string);
    const item = message.item === undefined ? 0 : message.item === 'u8' ? 1 : sizes.get(message.item as string);
    if (!whole(size) || payload === undefined || payload > size || item === undefined || (message.item !== undefined && !(whole(message.itemSize) && item <= message.itemSize))) {
      throw new Error(`${name} is laid out wrong`);
    }
  }
  return d as unknown as ContractDescription;
}
