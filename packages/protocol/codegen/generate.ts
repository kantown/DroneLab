import { fnv1a32 } from '../src/hash.ts';

export interface FieldSpec {
  name: string;
  // A scalar (f32, u32, i32), an enum, or a struct defined earlier in the schema.
  type: string;
  // The flag set a u32 field holds, so a reader maps its bits by name.
  set?: string;
  doc?: string;
}

export interface StructSpec {
  name: string;
  fields: FieldSpec[];
  doc?: string;
}

export interface FlagSpec {
  name: string;
  bit: number;
  // Bits are unique within a set.
  set: string;
  doc?: string;
}

export interface EnumValueSpec {
  name: string;
  value: number;
  doc?: string;
}

// A u32 field type with named values.
export interface EnumSpec {
  name: string;
  values: EnumValueSpec[];
  doc?: string;
}

export interface ConstantSpec {
  name: string;
  value: number;
  doc?: string;
}

// One entry of the message table: a MessageType value and its payload, a struct and then up to
// `max` items, each a struct or one byte (u8).
export interface MessageSpec {
  type: string;
  payload?: string;
  items?: { type: string; max: string };
  // Reserved for a later milestone: no payload codec, so nothing encodes or decodes one.
  reserved?: boolean;
}

export interface Schema {
  flags: FlagSpec[];
  enums?: EnumSpec[];
  constants?: ConstantSpec[];
  structs: StructSpec[];
  messages?: MessageSpec[];
}

export interface GeneratedFile {
  // Relative to the repo root.
  path: string;
  contents: string;
}

export const SCHEMA_PATH = 'packages/protocol/schema/flight.json';
export const C_HEADER_PATH = 'firmware/flight-core/include/flight_core/contract.h';
export const C_LAYOUT_PATH = 'firmware/flight-core/wasm/contract_layout.h';
export const C_SCHEMA_PATH = 'firmware/flight-core/include/flight_core/contract_schema.h';
export const TS_PATH = 'packages/protocol/src/contract.ts';

const MESSAGE_TYPE_ENUM = 'MessageType';
const MAX_PAYLOAD_CONSTANT = 'FRAME_MAX_PAYLOAD';
const BYTE_ITEM = 'u8';
const MAX_MESSAGE_ID = 255;

// A reader decodes by name and the hash covers no doc string, so a unit changed under the same name
// would read as a wrong value. So an f32 field carries its unit in its name, and so does a field of
// one of these composites, whose components take the unit of the field that holds them.
const UNIT_CARRIERS = new Set(['Vec3', 'Quat']);
const UNIT_SUFFIXES = ['s', 'hz', 'm', 'm_s', 'm_s2', 'rad', 'rad_s', 'ut', 'pa', 'n', 'c'];
// Closed: a new field needs a unit suffix or a place here. These have their unit, or none, only in
// their doc string.
export const UNITLESS_FIELDS: ReadonlySet<string> = new Set([
  'PidParams.kp',
  'PidParams.ki',
  'PidParams.kd',
  'PidParams.i_limit',
  'PidParams.out_limit',
  'EstimatorParams.kp',
  'EstimatorParams.ki',
  'EstimatorParams.mag_kp',
  'EstimatorParams.compensated_kp',
  'NavigationParams.position_kp',
  'NavigationParams.altitude_kp',
  'NavigationParams.heading_kp',
  'NavigationParams.hover_throttle',
  'NavigationParams.min_collective',
  'PidOutput.p',
  'PidOutput.i',
  'PidOutput.d',
  'PidOutput.out',
  'ControlTarget.throttle',
  'FlightParams.angle_kp',
  'FlightOutput.motor_front_left',
  'FlightOutput.motor_front_right',
  'FlightOutput.motor_rear_right',
  'FlightOutput.motor_rear_left',
  'FlightOutput.attitude',
  'FlightOutput.collective',
  'SimTruth.attitude',
  'HilTick.motor_front_left',
  'HilTick.motor_front_right',
  'HilTick.motor_rear_right',
  'HilTick.motor_rear_left',
]);

// Every scalar is 4 bytes, so no field needs padding; a smaller or larger one would need C's
// alignment rules here.
const SCALARS: Record<string, { c: string; get: string; set: string } | undefined> = {
  f32: { c: 'float', get: 'getFloat32', set: 'setFloat32' },
  u32: { c: 'uint32_t', get: 'getUint32', set: 'setUint32' },
  i32: { c: 'int32_t', get: 'getInt32', set: 'setInt32' },
};
const ENUM_SCALAR = 'u32';
const SCALAR_SIZE = 4;

// Only C's matter: TS takes reserved words as property names. The rest of C11's start with _ or a
// capital, which snake_case already rules out.
const C_KEYWORDS = new Set(
  'auto break case char const continue default do double else enum extern float for goto if inline int long register restrict return short signed sizeof static struct switch typedef union unsigned void volatile while'.split(
    ' ',
  ),
);

export interface FieldLayout extends FieldSpec {
  offset: number;
}

export interface StructLayout {
  size: number;
  fields: FieldLayout[];
}

const UPPER_SNAKE = /^[A-Z][A-Z0-9_]*$/;
const PASCAL_CASE = /^[A-Z][A-Za-z0-9]*$/;

// Every flag, enum value and constant with the value C and TS must agree on, in the order of the
// values table.
function namedValues(schema: Schema): { kind: string; name: string; value: number }[] {
  return [
    ...schema.flags.map((flag) => ({ kind: 'flag', name: flag.name, value: 2 ** flag.bit })),
    ...(schema.enums ?? []).flatMap((e) => e.values.map((v) => ({ kind: `enum ${e.name} value`, name: v.name, value: v.value }))),
    ...(schema.constants ?? []).map((c) => ({ kind: 'constant', name: c.name, value: c.value })),
  ];
}

// The scalar a field's type is stored as, an enum's included; undefined for a struct.
function scalarOf(schema: Schema, type: string) {
  return SCALARS[type] ?? ((schema.enums ?? []).some((e) => e.name === type) ? SCALARS[ENUM_SCALAR] : undefined);
}

// Also checks the schema, throwing on the first problem.
export function layout(schema: Schema): Map<string, StructLayout> {
  const valueNames = new Set<string>();
  const enums = new Set<string>();
  for (const e of schema.enums ?? []) {
    if (!PASCAL_CASE.test(e.name)) throw new Error(`enum ${e.name}: name must be PascalCase`);
    if (enums.has(e.name)) throw new Error(`enum ${e.name}: defined twice`);
    if (e.values.length === 0) throw new Error(`enum ${e.name}: has no values`);
    const values = new Set<number>();
    for (const v of e.values) {
      if (!Number.isInteger(v.value) || v.value < 0 || v.value > 0xffffffff) throw new Error(`enum ${e.name} value ${v.name}: value must be a whole number in [0, 2^32)`);
      if (values.has(v.value)) throw new Error(`enum ${e.name} value ${v.name}: value ${v.value} is taken`);
      values.add(v.value);
    }
    enums.add(e.name);
  }
  for (const c of schema.constants ?? []) {
    if (!Number.isInteger(c.value) || c.value < 0 || c.value > 0xffffffff) throw new Error(`constant ${c.name}: value must be a whole number in [0, 2^32)`);
  }
  for (const { kind, name } of namedValues(schema)) {
    if (!UPPER_SNAKE.test(name)) throw new Error(`${kind} ${name}: name must be UPPER_SNAKE_CASE`);
    if (valueNames.has(name)) throw new Error(`${kind} ${name}: defined twice`);
    valueNames.add(name);
  }
  const sets = new Set<string>();
  for (const flag of schema.flags) {
    if (typeof flag.set !== 'string') throw new Error(`flag ${flag.name}: needs a set`);
    if (!PASCAL_CASE.test(flag.set)) throw new Error(`flag ${flag.name}: set ${flag.set} must be PascalCase`);
    if (enums.has(flag.set)) throw new Error(`flag ${flag.name}: set ${flag.set} is named like an enum`);
    sets.add(flag.set);
  }

  const structs = new Map<string, StructLayout>();
  const held = new Set<string>();
  for (const struct of schema.structs) {
    if (!PASCAL_CASE.test(struct.name)) throw new Error(`struct ${struct.name}: name must be PascalCase`);
    if (structs.has(struct.name) || enums.has(struct.name) || sets.has(struct.name)) throw new Error(`struct ${struct.name}: defined twice`);
    if (struct.fields.length === 0) throw new Error(`struct ${struct.name}: has no fields`);

    const names = new Set<string>();
    const camelNames = new Map<string, string>();
    let offset = 0;
    const fields = struct.fields.map((field) => {
      const at = `${struct.name}.${field.name}`;
      if (!/^[a-z][a-z0-9]*(_[a-z0-9]+)*$/.test(field.name)) throw new Error(`${at}: name must be snake_case`);
      if (names.has(field.name)) throw new Error(`${at}: defined twice`);
      if (C_KEYWORDS.has(field.name)) throw new Error(`${at}: name is a C keyword`);
      const camel = camelCase(field.name);
      const clash = camelNames.get(camel);
      if (clash !== undefined) throw new Error(`${at}: is ${camel} in TS, like ${clash}`);
      names.add(field.name);
      camelNames.set(camel, field.name);
      const size = scalarOf(schema, field.type) ? SCALAR_SIZE : structs.get(field.type)?.size;
      if (size === undefined) throw new Error(`${at}: unknown type ${field.type} (a struct must be defined before use)`);
      if (field.set !== undefined) {
        if (field.type !== 'u32') throw new Error(`${at}: only a u32 holds a flag set`);
        if (!sets.has(field.set)) throw new Error(`${at}: holds flag set ${field.set}, which no flag is in`);
        held.add(field.set);
      }
      const placed = { ...field, offset };
      offset += size;
      return placed;
    });
    structs.set(struct.name, { size: offset, fields });
  }

  const bits = new Set<string>();
  for (const flag of schema.flags) {
    if (!Number.isInteger(flag.bit) || flag.bit < 0 || flag.bit > 31) throw new Error(`flag ${flag.name}: bit must be a whole number in [0, 31]`);
    const key = `${flag.set}:${flag.bit}`;
    if (bits.has(key)) throw new Error(`flag ${flag.name}: bit ${flag.bit} is taken in ${flag.set}`);
    bits.add(key);
  }
  for (const set of sets) if (!held.has(set)) throw new Error(`flag set ${set}: no field holds it`);

  messageTable(schema, structs);
  checkUnits(schema);
  return structs;
}

// A row of the message table as C and TS hold it.
export interface MessageLayout {
  type: number;
  name: string;
  payload: string | null;
  size: number;
  item: string | null;
  itemSize: number;
  maxItems: number;
  reserved: boolean;
}

function messageTable(schema: Schema, structs: Map<string, StructLayout>): MessageLayout[] {
  if (schema.messages === undefined) return [];
  const types = (schema.enums ?? []).find((e) => e.name === MESSAGE_TYPE_ENUM);
  if (types === undefined) throw new Error(`messages: need the ${MESSAGE_TYPE_ENUM} enum`);
  const constants = new Map((schema.constants ?? []).map((c) => [c.name, c.value]));
  const maxPayload = constants.get(MAX_PAYLOAD_CONSTANT);
  if (maxPayload === undefined) throw new Error(`messages: need the constant ${MAX_PAYLOAD_CONSTANT}`);

  const listed = new Set<string>();
  const rows = schema.messages.map((message): MessageLayout => {
    const at = `message ${message.type}`;
    const id = types.values.find((v) => v.name === message.type)?.value;
    if (id === undefined) throw new Error(`${at}: not a ${MESSAGE_TYPE_ENUM} value`);
    if (listed.has(message.type)) throw new Error(`${at}: listed twice`);
    listed.add(message.type);
    if (id === 0) throw new Error(`${at}: id 0 is never a message`);
    if (id > MAX_MESSAGE_ID) throw new Error(`${at}: id ${id} does not fit the type byte`);
    if (message.reserved) {
      if (message.payload !== undefined || message.items !== undefined) throw new Error(`${at}: a reserved message has no payload`);
      return { type: id, name: message.type, payload: null, size: 0, item: null, itemSize: 0, maxItems: 0, reserved: true };
    }
    const size = message.payload === undefined ? 0 : structs.get(message.payload)?.size;
    if (size === undefined) throw new Error(`${at}: unknown struct ${message.payload}`);
    let item: string | null = null;
    let itemSize = 0;
    let maxItems = 0;
    if (message.items !== undefined) {
      item = message.items.type;
      const found = item === BYTE_ITEM ? 1 : structs.get(item)?.size;
      if (found === undefined) throw new Error(`${at}: unknown item type ${item}`);
      itemSize = found;
      const max = constants.get(message.items.max);
      if (max === undefined) throw new Error(`${at}: item maximum ${message.items.max} is not a constant`);
      maxItems = max;
    }
    const largest = size + itemSize * maxItems;
    if (largest > maxPayload) throw new Error(`${at}: up to ${largest} bytes, over ${MAX_PAYLOAD_CONSTANT} (${maxPayload})`);
    return { type: id, name: message.type, payload: message.payload ?? null, size, item, itemSize, maxItems, reserved: false };
  });
  for (const v of types.values) if (!listed.has(v.name)) throw new Error(`${MESSAGE_TYPE_ENUM} value ${v.name}: not in the message table`);
  if (rows.every((row) => row.reserved)) throw new Error('messages: every one is reserved, so none encodes');
  return rows;
}

function checkUnits(schema: Schema) {
  for (const struct of schema.structs) {
    if (UNIT_CARRIERS.has(struct.name)) continue;
    for (const field of struct.fields) {
      if (field.type !== 'f32' && !UNIT_CARRIERS.has(field.type)) continue;
      const at = `${struct.name}.${field.name}`;
      if (UNIT_SUFFIXES.some((suffix) => field.name.endsWith(`_${suffix}`)) || UNITLESS_FIELDS.has(at)) continue;
      throw new Error(`${at}: needs a unit suffix (${UNIT_SUFFIXES.map((u) => `_${u}`).join(', ')}) or a place on the unit-less list`);
    }
  }
}

export function camelCase(snake: string): string {
  return snake.replace(/_([a-z0-9])/g, (_, c: string) => c.toUpperCase());
}

export function generateFiles(schema: Schema): GeneratedFile[] {
  const structs = layout(schema);
  const messages = messageTable(schema, structs);
  const description = describe(schema, structs, messages);
  const contract = { structs, messages, description, hash: fnv1a32(new TextEncoder().encode(description)) };
  return [
    { path: C_HEADER_PATH, contents: cHeader(schema, contract) },
    { path: C_LAYOUT_PATH, contents: cLayout(schema, structs) },
    { path: C_SCHEMA_PATH, contents: cSchema(contract.description) },
    { path: TS_PATH, contents: tsModule(schema, contract) },
  ];
}

interface Contract {
  structs: Map<string, StructLayout>;
  messages: MessageLayout[];
  description: string;
  hash: number;
}

// [name, kind, offset], then for a u32 that holds an enum or a flag set, its name.
export type DescribedField = [name: string, kind: string, offset: number, holds?: string];

export interface DescribedMessage {
  id: number;
  payload?: string;
  size?: number;
  item?: string;
  itemSize?: number;
  maxItems?: number;
  reserved?: true;
}

// What a log carries so a later reader decodes it by name: every struct, enum, flag set, constant
// and message, without doc strings.
export interface ContractDescription {
  constants: Record<string, number>;
  enums: Record<string, Record<string, number>>;
  // Each flag's bit.
  flagSets: Record<string, Record<string, number>>;
  structs: Record<string, { size: number; fields: DescribedField[] }>;
  messages: Record<string, DescribedMessage>;
}

export function describeContract(schema: Schema): string {
  const structs = layout(schema);
  return describe(schema, structs, messageTable(schema, structs));
}

function describe(schema: Schema, structs: Map<string, StructLayout>, messages: MessageLayout[]): string {
  const enums = new Set((schema.enums ?? []).map((e) => e.name));
  const flagSets: Record<string, Record<string, number>> = {};
  for (const flag of schema.flags) (flagSets[flag.set] ??= {})[flag.name] = flag.bit;
  const field = (f: FieldLayout): DescribedField => {
    if (enums.has(f.type)) return [f.name, ENUM_SCALAR, f.offset, f.type];
    return f.set === undefined ? [f.name, f.type, f.offset] : [f.name, f.type, f.offset, f.set];
  };
  const message = (m: MessageLayout): DescribedMessage => {
    if (m.reserved) return { id: m.type, reserved: true };
    const items = m.item === null ? {} : { item: m.item, itemSize: m.itemSize, maxItems: m.maxItems };
    return { id: m.type, ...(m.payload === null ? {} : { payload: m.payload }), size: m.size, ...items };
  };
  const description: ContractDescription = {
    constants: Object.fromEntries((schema.constants ?? []).map((c) => [c.name, c.value])),
    enums: Object.fromEntries((schema.enums ?? []).map((e) => [e.name, Object.fromEntries(e.values.map((v) => [v.name, v.value]))])),
    flagSets,
    structs: Object.fromEntries(
      [...structs].map(([name, { size, fields }]) => [name, { size, fields: fields.map(field) }]),
    ),
    messages: Object.fromEntries(messages.map((m) => [m.name, message(m)])),
  };
  return JSON.stringify(description);
}

const BANNER = `Generated by \`pnpm codegen\` from ${SCHEMA_PATH}. Do not edit.`;
const LAYOUT_ORDER = 'sizeof each struct, then the offset of each of its scalar fields, nested ones depth first:';
const VALUES_ORDER = 'every flag, then every enum value, then every constant, in schema order:';

function cHeader(schema: Schema, contract: Contract): string {
  const out = [`/* ${BANNER} */`, '', '#ifndef FLIGHT_CORE_CONTRACT_H', '#define FLIGHT_CORE_CONTRACT_H', '', '#include <stdint.h>', ''];
  for (const flag of schema.flags) {
    if (flag.doc) out.push(`/* ${flag.doc} */`);
    out.push(`#define ${flag.name} (1u << ${flag.bit})`, '');
  }
  for (const e of schema.enums ?? []) {
    if (e.doc) out.push(`/* ${e.doc} */`);
    out.push(`typedef uint32_t ${e.name};`);
    for (const v of e.values) {
      if (v.doc) out.push(`/* ${v.doc} */`);
      out.push(`#define ${v.name} ${v.value}u`);
    }
    out.push('');
  }
  for (const c of schema.constants ?? []) {
    if (c.doc) out.push(`/* ${c.doc} */`);
    out.push(`#define ${c.name} ${c.value}u`, '');
  }
  for (const struct of schema.structs) {
    if (struct.doc) out.push(`/* ${struct.doc} */`);
    out.push('typedef struct {');
    for (const field of struct.fields) {
      if (field.doc) out.push(`    /* ${field.doc} */`);
      out.push(`    ${SCALARS[field.type]?.c ?? field.type} ${field.name};`);
    }
    // A payload is the struct's memory image, so a target that lays one out otherwise cannot build.
    const size = contract.structs.get(struct.name)?.size;
    out.push(`} ${struct.name};`, `_Static_assert(sizeof(${struct.name}) == ${size}u, "${struct.name} is not the contract's ${size} bytes");`, '');
  }
  out.push(`/* FNV-1a 32 of the contract description, the bytes of ${C_SCHEMA_PATH}. */`, `#define CONTRACT_HASH ${hex(contract.hash)}u`, '');
  if (schema.messages !== undefined) {
    const row = (m: MessageLayout) => {
      const size = m.payload === null ? '0u' : `sizeof(${m.payload})`;
      const itemSize = m.item === null ? '0u' : m.item === BYTE_ITEM ? '1u' : `sizeof(${m.item})`;
      const maxItems = schema.messages?.find((spec) => spec.type === m.name)?.items?.max ?? '0u';
      return `    X(${m.name}, ${size}, ${itemSize}, ${maxItems}, ${m.reserved ? 1 : 0}u)`;
    };
    out.push(
      '/* The message table, in schema order: X(type, payload size, item size, most items, reserved), the',
      '   item size 1 for bytes. */',
      '#define CONTRACT_MESSAGES(X) \\',
      contract.messages.map(row).join(' \\\n'),
      '',
    );
  }
  out.push('#endif', '');
  return out.join('\n');
}

const hex = (value: number) => `0x${value.toString(16).padStart(8, '0')}`;

function cSchema(description: string): string {
  const bytes = [...new TextEncoder().encode(description)].map((b) => `0x${b.toString(16).padStart(2, '0')}`);
  const lines = Array.from({ length: Math.ceil(bytes.length / 16) }, (_, i) => `    ${bytes.slice(i * 16, i * 16 + 16).join(', ')}`);
  return [
    `/* ${BANNER} */`,
    '',
    '#ifndef FLIGHT_CORE_CONTRACT_SCHEMA_H',
    '#define FLIGHT_CORE_CONTRACT_SCHEMA_H',
    '',
    `/* The bytes of CONTRACT_SCHEMA in ${TS_PATH}, with no terminating NUL.`,
    '   CONTRACT_HASH is their FNV-1a 32. */',
    '#define CONTRACT_SCHEMA_BYTES \\',
    lines.join(', \\\n'),
    '',
    '#endif',
    '',
  ].join('\n');
}

// Each scalar field of `name` as a C member path and its offset from the start of the struct.
function leaves(structs: Map<string, StructLayout>, name: string, base = 0, prefix = ''): { path: string; offset: number }[] {
  return (structs.get(name)?.fields ?? []).flatMap((field) =>
    structs.has(field.type)
      ? leaves(structs, field.type, base + field.offset, `${prefix}${field.name}.`)
      : [{ path: prefix + field.name, offset: base + field.offset }],
  );
}

function cLayout(schema: Schema, structs: Map<string, StructLayout>): string {
  const entries = schema.structs.flatMap((struct) => [
    `sizeof(${struct.name})`,
    ...leaves(structs, struct.name).map((leaf) => `offsetof(${struct.name}, ${leaf.path})`),
  ]);
  return [
    `/* ${BANNER} */`,
    '',
    '#ifndef FLIGHT_CORE_CONTRACT_LAYOUT_H',
    '#define FLIGHT_CORE_CONTRACT_LAYOUT_H',
    '',
    '#include <stddef.h>',
    '',
    '#include "flight_core/contract.h"',
    '',
    `/* ${LAYOUT_ORDER}`,
    `   the order of layoutTable() in ${TS_PATH}. */`,
    '#define CONTRACT_LAYOUT \\',
    entries.map((entry) => `    ${entry}`).join(', \\\n'),
    '',
    `/* ${VALUES_ORDER}`,
    `   the order of valuesTable() in ${TS_PATH}. */`,
    '#define CONTRACT_VALUES \\',
    namedValues(schema)
      .map(({ name }) => `    ${name}`)
      .join(', \\\n'),
    '',
    '#endif',
    '',
  ].join('\n');
}

function tsModule(schema: Schema, { structs, messages, description, hash }: Contract): string {
  const out = [`// ${BANNER}`, ''];
  for (const flag of schema.flags) {
    if (flag.doc) out.push(`// ${flag.doc}`);
    // Not 1 << bit, which is negative for bit 31 while getUint32 reads flags unsigned.
    out.push(`export const ${flag.name} = 2 ** ${flag.bit};`, '');
  }
  for (const e of schema.enums ?? []) {
    if (e.doc) out.push(`// ${e.doc}`);
    for (const v of e.values) {
      if (v.doc) out.push(`// ${v.doc}`);
      out.push(`export const ${v.name} = ${v.value};`);
    }
    out.push(`export type ${e.name} = ${e.values.map((v) => `typeof ${v.name}`).join(' | ')};`, '');
  }
  for (const c of schema.constants ?? []) {
    if (c.doc) out.push(`// ${c.doc}`);
    out.push(`export const ${c.name} = ${c.value};`, '');
  }
  for (const struct of schema.structs) {
    if (struct.doc) out.push(`// ${struct.doc}`);
    out.push(`export interface ${struct.name} {`);
    for (const field of struct.fields) {
      if (field.doc) out.push(`  // ${field.doc}`);
      out.push(`  ${camelCase(field.name)}: ${SCALARS[field.type] ? 'number' : field.type};`);
    }
    out.push('}', '');
  }

  out.push('// The structs as laid out in C, little-endian as in WASM and on the Cortex-M targets.');
  for (const struct of schema.structs) {
    const fields = structs.get(struct.name)?.fields ?? [];
    const at = (offset: number) => (offset === 0 ? 'ptr' : `ptr + ${offset}`);
    out.push(`export function write${struct.name}(view: DataView, ptr: number, value: ${struct.name}): void {`);
    for (const field of fields) {
      const scalar = scalarOf(schema, field.type);
      const value = `value.${camelCase(field.name)}`;
      out.push(scalar ? `  view.${scalar.set}(${at(field.offset)}, ${value}, true);` : `  write${field.type}(view, ${at(field.offset)}, ${value});`);
    }
    out.push('}', '');
    out.push(`export function read${struct.name}(view: DataView, ptr: number): ${struct.name} {`, '  return {');
    for (const field of fields) {
      const scalar = scalarOf(schema, field.type);
      // An enum is read back as whatever C holds; only TS writes one.
      const cast = scalar && !SCALARS[field.type] ? ` as ${field.type}` : '';
      const read = scalar ? `view.${scalar.get}(${at(field.offset)}, true)${cast}` : `read${field.type}(view, ${at(field.offset)})`;
      out.push(`    ${camelCase(field.name)}: ${read},`);
    }
    out.push('  };', '}', '');
  }

  out.push('// sizeof each struct in C, for arrays of one laid out back to back.', 'export const STRUCT_SIZE = {');
  for (const struct of schema.structs) out.push(`  ${struct.name}: ${structs.get(struct.name)?.size ?? 0},`);
  out.push('} as const;', '');

  out.push(
    `// ${LAYOUT_ORDER}`,
    `// the order of CONTRACT_LAYOUT in ${C_LAYOUT_PATH}.`,
    'export function layoutTable(): number[] {',
    '  return [',
  );
  for (const struct of schema.structs) {
    const size = structs.get(struct.name)?.size ?? 0;
    out.push(`    // ${struct.name}`, `    ${[size, ...leaves(structs, struct.name).map((leaf) => leaf.offset)].join(', ')},`);
  }
  out.push('  ];', '}', '');

  out.push(`// ${VALUES_ORDER}`, `// the order of CONTRACT_VALUES in ${C_LAYOUT_PATH}.`, 'export function valuesTable(): number[] {', '  return [');
  for (const { name } of namedValues(schema)) out.push(`    ${name},`);
  out.push('  ];', '}', '');

  out.push("// Each struct's codec by name, for a table that names a payload's struct.", 'export const STRUCT_CODECS = {');
  for (const struct of schema.structs) out.push(`  ${struct.name}: { write: write${struct.name}, read: read${struct.name} },`);
  out.push('};', '');

  if (schema.messages !== undefined) {
    out.push(
      "// A row of the message table: the payload's struct, then up to maxItems items, each a struct or one",
      '// byte (u8). A reserved type has no codec.',
      'export interface MessageLayout {',
      '  type: number;',
      '  name: string;',
      '  payload: string | null;',
      '  size: number;',
      '  item: string | null;',
      '  itemSize: number;',
      '  maxItems: number;',
      '  reserved: boolean;',
      '}',
      '',
      `// In schema order, the order of CONTRACT_MESSAGES in ${C_HEADER_PATH}.`,
      'export const MESSAGES: readonly MessageLayout[] = [',
    );
    for (const m of messages) {
      const text = (value: string | null) => (value === null ? 'null' : `'${value}'`);
      out.push(
        `  { type: ${m.name}, name: '${m.name}', payload: ${text(m.payload)}, size: ${m.size}, item: ${text(m.item)}, itemSize: ${m.itemSize}, maxItems: ${m.maxItems}, reserved: ${m.reserved} },`,
      );
    }
    out.push('];', '');
    out.push('// What encodeMessage takes and decodeMessage gives.', 'export type Message =');
    for (const m of messages.filter((row) => !row.reserved)) {
      const parts = [`type: typeof ${m.name}`];
      if (m.payload !== null) parts.push(`payload: ${m.payload}`);
      if (m.item !== null) parts.push(`items: ${m.item === BYTE_ITEM ? 'Uint8Array' : `${m.item}[]`}`);
      out.push(`  | { ${parts.join('; ')} }`);
    }
    out[out.length - 1] += ';';
    out.push('');
  }

  out.push(
    "// The contract's description as a log carries it: compact JSON without doc strings.",
    `export const CONTRACT_SCHEMA = ${JSON.stringify(description)};`,
    '',
    '// FNV-1a 32 of the bytes of CONTRACT_SCHEMA.',
    `export const CONTRACT_HASH = ${hex(hash)};`,
    '',
  );
  return out.join('\n');
}
