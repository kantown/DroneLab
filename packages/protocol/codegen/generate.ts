export interface FieldSpec {
  name: string;
  // A scalar (f32, u32, i32), an enum, or a struct defined earlier in the schema.
  type: string;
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
  // Bits are unique within a set; flags without one share the default set.
  set?: string;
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

export interface Schema {
  flags: FlagSpec[];
  enums?: EnumSpec[];
  constants?: ConstantSpec[];
  structs: StructSpec[];
}

export interface GeneratedFile {
  // Relative to the repo root.
  path: string;
  contents: string;
}

export const SCHEMA_PATH = 'packages/protocol/schema/flight.json';
export const C_HEADER_PATH = 'firmware/flight-core/include/flight_core/contract.h';
export const C_LAYOUT_PATH = 'firmware/flight-core/wasm/contract_layout.h';
export const TS_PATH = 'packages/protocol/src/contract.ts';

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
    if (!/^[A-Z][A-Za-z0-9]*$/.test(e.name)) throw new Error(`enum ${e.name}: name must be PascalCase`);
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

  const structs = new Map<string, StructLayout>();
  for (const struct of schema.structs) {
    if (!/^[A-Z][A-Za-z0-9]*$/.test(struct.name)) throw new Error(`struct ${struct.name}: name must be PascalCase`);
    if (structs.has(struct.name) || enums.has(struct.name)) throw new Error(`struct ${struct.name}: defined twice`);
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
      const placed = { ...field, offset };
      offset += size;
      return placed;
    });
    structs.set(struct.name, { size: offset, fields });
  }

  const bits = new Set<string>();
  for (const flag of schema.flags) {
    if (!Number.isInteger(flag.bit) || flag.bit < 0 || flag.bit > 31) throw new Error(`flag ${flag.name}: bit must be a whole number in [0, 31]`);
    const key = `${flag.set ?? ''}:${flag.bit}`;
    if (bits.has(key)) throw new Error(`flag ${flag.name}: bit ${flag.bit} is taken${flag.set ? ` in ${flag.set}` : ''}`);
    bits.add(key);
  }
  return structs;
}

export function camelCase(snake: string): string {
  return snake.replace(/_([a-z0-9])/g, (_, c: string) => c.toUpperCase());
}

export function generateFiles(schema: Schema): GeneratedFile[] {
  const structs = layout(schema);
  return [
    { path: C_HEADER_PATH, contents: cHeader(schema) },
    { path: C_LAYOUT_PATH, contents: cLayout(schema, structs) },
    { path: TS_PATH, contents: tsModule(schema, structs) },
  ];
}

const BANNER = `Generated by \`pnpm codegen\` from ${SCHEMA_PATH}. Do not edit.`;
const LAYOUT_ORDER = 'sizeof each struct, then the offset of each of its scalar fields, nested ones depth first:';
const VALUES_ORDER = 'every flag, then every enum value, then every constant, in schema order:';

function cHeader(schema: Schema): string {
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
    out.push(`} ${struct.name};`, '');
  }
  out.push('#endif', '');
  return out.join('\n');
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

function tsModule(schema: Schema, structs: Map<string, StructLayout>): string {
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
  return out.join('\n');
}
