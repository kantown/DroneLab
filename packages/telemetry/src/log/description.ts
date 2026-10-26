import { CONTRACT_SCHEMA } from '@dronelab/protocol';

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

export interface Leaf {
  // Field names joined by dots, as the schema writes them: `position_m.x`.
  path: string;
  kind: ScalarKind;
  offset: number;
  flags?: readonly FlagBit[];
}

// Every scalar of `struct`, nested structs flattened.
export function leaves(description: ContractDescription, struct: string, prefix = '', base = 0): Leaf[] {
  const spec = description.structs[struct];
  if (spec === undefined) throw new Error(`the description has no struct ${struct}`);
  return spec.fields.flatMap(([name, kind, offset, holds]): Leaf[] => {
    const path = prefix + name;
    if (kind !== 'f32' && kind !== 'u32' && kind !== 'i32') return leaves(description, kind, `${path}.`, base + offset);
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
