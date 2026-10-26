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

// What a message's structs are; its sizes come after the fields, as a field change moves them too.
const STRUCT_KEYS = ['payload', 'item', 'reserved'] as const;
const SIZE_KEYS = ['size', 'itemSize', 'maxItems'] as const;

const short = (message: string) => message.replace(/^MESSAGE_TYPE_/, '');

const sameValues = (a: Record<string, number> | undefined, b: Record<string, number> | undefined) => {
  if (a === undefined || b === undefined) return a === b;
  const keys = Object.keys(a);
  return keys.length === Object.keys(b).length && keys.every((key) => a[key] === b[key]);
};

// The first difference between the log's description and the generated one, which the core is
// built from, in what replay feeds and reads: names, kinds, offsets, enum values and flag bits,
// then sizes. Undefined when there is none.
export function replayLayoutDifference(log: ContractDescription): string | undefined {
  for (const message of REPLAYED_MESSAGES) {
    const difference = messageDifference(log, message);
    if (difference) return `${short(message)}: ${difference}`;
  }
  return undefined;
}

function messageDifference(log: ContractDescription, message: string): string | undefined {
  const mine = OWN_DESCRIPTION.messages[message]!;
  const theirs = log.messages[message];
  if (theirs === undefined) return 'the log has no such message';
  const key = (name: (typeof STRUCT_KEYS)[number] | (typeof SIZE_KEYS)[number]) => () =>
    mine[name] === theirs[name] ? undefined : `its ${name} is ${String(theirs[name])} in the log, ${String(mine[name])} in the core`;
  const structs = [mine.payload, mine.item].filter((struct) => struct !== undefined);
  const checks = [
    ...STRUCT_KEYS.map(key),
    ...structs.map((struct) => () => fieldDifference(log, struct, '')),
    ...structs.map((struct) => () => sizeDifference(log, struct, '')),
    ...SIZE_KEYS.map(key),
  ];
  for (const check of checks) {
    const difference = check();
    if (difference) return difference;
  }
  return undefined;
}

// Fields missing or added, by name, before any kind or offset: a field inserted moves the ones
// after it, which is not their change.
function fieldDifference(log: ContractDescription, struct: string, prefix: string): string | undefined {
  const own = OWN_DESCRIPTION;
  const mine = own.structs[struct]!;
  const theirs = log.structs[struct];
  if (theirs === undefined) return `the log has no struct ${struct}`;
  const byName = new Map<string, DescribedField>(theirs.fields.map((field) => [field[0], field]));
  const names = new Set(mine.fields.map(([field]) => field));
  const missing = mine.fields.find(([field]) => !byName.has(field));
  if (missing) return `${prefix}${missing[0]} is not in the log`;
  const added = theirs.fields.find(([field]) => !names.has(field));
  if (added) return `${prefix}${added[0]} is in the log, not in the core`;
  for (const [field, kind, offset, holds] of mine.fields) {
    const path = prefix + field;
    const [, otherKind, otherOffset, otherHolds] = byName.get(field)!;
    if (otherKind !== kind) return `${path} is ${otherKind} in the log, ${kind} in the core`;
    if (otherOffset !== offset) return `${path} is at byte ${otherOffset} in the log, ${offset} in the core`;
    if (otherHolds !== holds) return `${path} holds ${otherHolds ?? 'nothing named'} in the log, ${holds ?? 'nothing named'} in the core`;
    if (holds !== undefined) {
      const set = own.enums[holds] !== undefined ? 'enums' : 'flagSets';
      if (!sameValues(log[set][holds], own[set][holds])) return `${path} holds ${holds}, whose values differ`;
    }
    if (own.structs[kind] !== undefined) {
      const difference = fieldDifference(log, kind, `${path}.`);
      if (difference) return difference;
    }
  }
  return undefined;
}

// Run after fieldDifference found none, so every struct named is in the log. The innermost first.
function sizeDifference(log: ContractDescription, struct: string, prefix: string): string | undefined {
  const mine = OWN_DESCRIPTION.structs[struct]!;
  for (const [field, kind] of mine.fields) {
    if (OWN_DESCRIPTION.structs[kind] === undefined) continue;
    const difference = sizeDifference(log, kind, `${prefix}${field}.`);
    if (difference) return difference;
  }
  const size = log.structs[struct]!.size;
  const where = prefix === '' ? struct : prefix.slice(0, -1);
  return size === mine.size ? undefined : `${where} is ${size} bytes in the log, ${mine.size} in the core`;
}
