import { OWN_DESCRIPTION, type ContractDescription, type DescribedField } from '../log/description';

// The messages open-loop replay feeds the core and reads back. Matched by name, as a reader decodes
// by name, so their ids may differ.
export const REPLAYED_MESSAGES = [
  'MESSAGE_TYPE_PARAMS',
  'MESSAGE_TYPE_RESET',
  'MESSAGE_TYPE_MISSION_LOAD',
  'MESSAGE_TYPE_CONTROL_TARGET',
  'MESSAGE_TYPE_SENSOR_FRAME',
  'MESSAGE_TYPE_FLIGHT_OUTPUT',
] as const;

const MESSAGE_KEYS = ['payload', 'size', 'item', 'itemSize', 'maxItems', 'reserved'] as const;

const short = (message: string) => message.replace(/^MESSAGE_TYPE_/, '');

const sameValues = (a: Record<string, number> | undefined, b: Record<string, number> | undefined) => {
  if (a === undefined || b === undefined) return a === b;
  const keys = Object.keys(a);
  return keys.length === Object.keys(b).length && keys.every((key) => a[key] === b[key]);
};

// The first difference between the log's description and the generated one, which the core is
// built from, in what replay feeds and reads: names, kinds, offsets, sizes, enum values and flag
// bits. Undefined when there is none.
export function replayLayoutDifference(log: ContractDescription): string | undefined {
  for (const message of REPLAYED_MESSAGES) {
    const name = short(message);
    const mine = OWN_DESCRIPTION.messages[message]!;
    const theirs = log.messages[message];
    if (theirs === undefined) return `${name}: the log has no such message`;
    for (const key of MESSAGE_KEYS) {
      if (mine[key] !== theirs[key]) return `${name}: its ${key} is ${String(theirs[key])} in the log, ${String(mine[key])} in the core`;
    }
    for (const struct of [mine.payload, mine.item]) {
      if (struct === undefined) continue;
      const difference = structDifference(log, struct, '');
      if (difference) return `${name}: ${difference}`;
    }
  }
  return undefined;
}

function structDifference(log: ContractDescription, struct: string, prefix: string): string | undefined {
  const own = OWN_DESCRIPTION;
  const mine = own.structs[struct]!;
  const theirs = log.structs[struct];
  const where = prefix === '' ? struct : prefix.slice(0, -1);
  if (theirs === undefined) return `the log has no struct ${struct}`;
  if (mine.size !== theirs.size) return `${where} is ${theirs.size} bytes in the log, ${mine.size} in the core`;
  const byName = new Map<string, DescribedField>(theirs.fields.map((field) => [field[0], field]));
  for (const [field, kind, offset, holds] of mine.fields) {
    const path = prefix + field;
    const other = byName.get(field);
    if (other === undefined) return `${path} is not in the log`;
    byName.delete(field);
    const [, otherKind, otherOffset, otherHolds] = other;
    if (otherKind !== kind) return `${path} is ${otherKind} in the log, ${kind} in the core`;
    if (otherOffset !== offset) return `${path} is at byte ${otherOffset} in the log, ${offset} in the core`;
    if (otherHolds !== holds) return `${path} holds ${otherHolds ?? 'nothing named'} in the log, ${holds ?? 'nothing named'} in the core`;
    if (holds !== undefined) {
      const set = own.enums[holds] !== undefined ? 'enums' : 'flagSets';
      if (!sameValues(log[set][holds], own[set][holds])) return `${path} holds ${holds}, whose values differ`;
    }
    if (own.structs[kind] !== undefined) {
      const difference = structDifference(log, kind, `${path}.`);
      if (difference) return difference;
    }
  }
  const extra = byName.keys().next();
  if (!extra.done) return `${prefix}${extra.value} is in the log, not in the core`;
  return undefined;
}
