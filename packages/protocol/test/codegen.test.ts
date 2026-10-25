import { readFileSync } from 'node:fs';
import { join } from 'node:path';
import { fileURLToPath } from 'node:url';

import { describe, expect, it } from 'vitest';

import {
  C_HEADER_PATH,
  C_LAYOUT_PATH,
  camelCase,
  generateFiles,
  layout,
  SCHEMA_PATH,
  TS_PATH,
  type Schema,
  type StructSpec,
} from '../codegen/generate';

const root = fileURLToPath(new URL('../../..', import.meta.url));

const vec2: StructSpec = {
  name: 'Vec2',
  fields: [
    { name: 'x_m', type: 'f32' },
    { name: 'y_m', type: 'f32' },
  ],
};
const sample: StructSpec = {
  name: 'Sample',
  doc: 'One reading.',
  fields: [
    { name: 'tick_count', type: 'u32' },
    { name: 'pos', type: 'Vec2', doc: 'World NED.' },
    { name: 'flags', type: 'u32' },
  ],
};
const schema: Schema = { flags: [{ name: 'DEMO_FLAG_LATE', bit: 3, doc: 'Came after its tick.' }], structs: [vec2, sample] };

const generated = (path: string) => generateFiles(schema).find((f) => f.path === path)?.contents ?? '';

const fix: StructSpec = {
  name: 'Fix',
  fields: [
    { name: 'latitude_bam', type: 'i32' },
    { name: 'mode', type: 'DemoMode' },
  ],
};
const named: Schema = {
  flags: [
    { name: 'DEMO_FLAG_LATE', bit: 3 },
    { name: 'DEMO_FRESH_GPS', bit: 3, set: 'DemoFresh' },
  ],
  enums: [
    {
      name: 'DemoMode',
      doc: 'What the demo flies.',
      values: [
        { name: 'DEMO_MODE_IDLE', value: 0 },
        { name: 'DEMO_MODE_HOLD', value: 2, doc: 'Stays put.' },
      ],
    },
  ],
  constants: [{ name: 'DEMO_CAPACITY', value: 32, doc: 'Items it holds.' }],
  structs: [vec2, fix],
};
const generatedNamed = (path: string) => generateFiles(named).find((f) => f.path === path)?.contents ?? '';

describe('the committed contract', () => {
  const flight = JSON.parse(readFileSync(join(root, SCHEMA_PATH), 'utf8')) as Schema;

  it.each(generateFiles(flight))('$path matches the schema (run pnpm codegen after changing it)', ({ path, contents }) => {
    expect(readFileSync(join(root, path), 'utf8')).toBe(contents);
  });
});

describe('layout', () => {
  it('packs fields in schema order, a nested struct taking its whole size', () => {
    const structs = layout(schema);
    expect(structs.get('Vec2')).toMatchObject({ size: 8, fields: [{ offset: 0 }, { offset: 4 }] });
    expect(structs.get('Sample')).toMatchObject({
      size: 16,
      fields: [
        { name: 'tick_count', offset: 0 },
        { name: 'pos', offset: 4 },
        { name: 'flags', offset: 12 },
      ],
    });
  });

  it('takes an enum field as a u32 and an i32 as 4 bytes', () => {
    expect(layout(named).get('Fix')).toMatchObject({ size: 8, fields: [{ offset: 0 }, { offset: 4 }] });
  });

  it('lets two flag sets use the same bit', () => {
    expect(() => layout(named)).not.toThrow();
  });

  const withStruct = (struct: StructSpec): Schema => ({ flags: [], structs: [vec2, struct] });
  const withFlag = (name: string, bit: number, set?: string): Schema => ({
    flags: [{ name: 'DEMO_FLAG_A', bit: 0, set }, { name, bit, set }],
    structs: [vec2],
  });
  const withEnum = (values: { name: string; value: number }[], name = 'DemoMode'): Schema => ({ ...named, enums: [{ name, values }] });
  const withConstant = (name: string, value: number): Schema => ({ ...named, constants: [{ name, value }] });

  it.each<[string, Schema, string]>([
    ['a struct name not in PascalCase', withStruct({ ...sample, name: 'sample' }), 'struct sample: name must be PascalCase'],
    ['a struct defined twice', withStruct(vec2), 'struct Vec2: defined twice'],
    ['a struct with no fields', withStruct({ name: 'Empty', fields: [] }), 'struct Empty: has no fields'],
    ['a field name not in snake_case', withStruct({ name: 'Bad', fields: [{ name: 'xM', type: 'f32' }] }), 'Bad.xM: name must be snake_case'],
    [
      'a field defined twice',
      withStruct({ name: 'Bad', fields: [{ name: 'x', type: 'f32' }, { name: 'x', type: 'u32' }] }),
      'Bad.x: defined twice',
    ],
    ['a field named after a C keyword', withStruct({ name: 'Bad', fields: [{ name: 'default', type: 'f32' }] }), 'Bad.default: name is a C keyword'],
    [
      'two fields with the same camelCase name',
      withStruct({ name: 'Bad', fields: [{ name: 'motor_2_pwm', type: 'f32' }, { name: 'motor2_pwm', type: 'f32' }] }),
      'Bad.motor2_pwm: is motor2Pwm in TS, like motor_2_pwm',
    ],
    ['an unknown scalar', withStruct({ name: 'Bad', fields: [{ name: 'x', type: 'f64' }] }), 'Bad.x: unknown type f64'],
    [
      'a struct used before it is defined',
      { flags: [], structs: [sample, vec2] },
      'Sample.pos: unknown type Vec2 (a struct must be defined before use)',
    ],
    ['a flag name not in UPPER_SNAKE_CASE', withFlag('demoFlag', 1), 'flag demoFlag: name must be UPPER_SNAKE_CASE'],
    ['a flag defined twice', withFlag('DEMO_FLAG_A', 1), 'flag DEMO_FLAG_A: defined twice'],
    ['a flag bit past 31', withFlag('DEMO_FLAG_B', 32), 'flag DEMO_FLAG_B: bit must be a whole number in [0, 31]'],
    ['a fractional flag bit', withFlag('DEMO_FLAG_B', 1.5), 'flag DEMO_FLAG_B: bit must be a whole number in [0, 31]'],
    ['a negative flag bit', withFlag('DEMO_FLAG_B', -1), 'flag DEMO_FLAG_B: bit must be a whole number in [0, 31]'],
    ['a flag bit taken twice', withFlag('DEMO_FLAG_B', 0), 'flag DEMO_FLAG_B: bit 0 is taken'],
    ['a flag bit taken twice in one set', withFlag('DEMO_FLAG_B', 0, 'DemoSet'), 'flag DEMO_FLAG_B: bit 0 is taken in DemoSet'],
    ['an enum name not in PascalCase', withEnum([{ name: 'DEMO_MODE_IDLE', value: 0 }], 'demoMode'), 'enum demoMode: name must be PascalCase'],
    [
      'an enum defined twice',
      { ...named, enums: [...(named.enums ?? []), { name: 'DemoMode', values: [{ name: 'DEMO_MODE_X', value: 0 }] }] },
      'enum DemoMode: defined twice',
    ],
    ['an enum with no values', withEnum([]), 'enum DemoMode: has no values'],
    ['a fractional enum value', withEnum([{ name: 'DEMO_MODE_IDLE', value: 0.5 }]), 'enum DemoMode value DEMO_MODE_IDLE: value must be a whole number in [0, 2^32)'],
    ['a negative enum value', withEnum([{ name: 'DEMO_MODE_IDLE', value: -1 }]), 'enum DemoMode value DEMO_MODE_IDLE: value must be a whole number in [0, 2^32)'],
    ['an enum value past u32', withEnum([{ name: 'DEMO_MODE_IDLE', value: 2 ** 32 }]), 'enum DemoMode value DEMO_MODE_IDLE: value must be a whole number in [0, 2^32)'],
    [
      'an enum value taken twice',
      withEnum([
        { name: 'DEMO_MODE_IDLE', value: 1 },
        { name: 'DEMO_MODE_HOLD', value: 1 },
      ]),
      'enum DemoMode value DEMO_MODE_HOLD: value 1 is taken',
    ],
    ['an enum value name not in UPPER_SNAKE_CASE', withEnum([{ name: 'idle', value: 0 }]), 'enum DemoMode value idle: name must be UPPER_SNAKE_CASE'],
    ['an enum value named like a flag', withEnum([{ name: 'DEMO_FLAG_LATE', value: 0 }]), 'enum DemoMode value DEMO_FLAG_LATE: defined twice'],
    ['a constant named like an enum value', withConstant('DEMO_MODE_HOLD', 1), 'constant DEMO_MODE_HOLD: defined twice'],
    ['a constant name not in UPPER_SNAKE_CASE', withConstant('capacity', 1), 'constant capacity: name must be UPPER_SNAKE_CASE'],
    ['a fractional constant', withConstant('DEMO_CAPACITY', 1.5), 'constant DEMO_CAPACITY: value must be a whole number in [0, 2^32)'],
    ['a negative constant', withConstant('DEMO_CAPACITY', -1), 'constant DEMO_CAPACITY: value must be a whole number in [0, 2^32)'],
    ['a constant past u32', withConstant('DEMO_CAPACITY', 2 ** 32), 'constant DEMO_CAPACITY: value must be a whole number in [0, 2^32)'],
    ['a struct named like an enum', { ...named, structs: [{ name: 'DemoMode', fields: [{ name: 'x', type: 'f32' }] }] }, 'struct DemoMode: defined twice'],
  ])('rejects %s', (_, bad, message) => {
    expect(() => layout(bad)).toThrow(message);
    expect(() => generateFiles(bad)).toThrow(message);
  });
});

describe('generateFiles', () => {
  it('writes the C header, the C layout table and the TS module, each marked as generated', () => {
    const files = generateFiles(schema);
    expect(files.map((f) => f.path)).toEqual([C_HEADER_PATH, C_LAYOUT_PATH, TS_PATH]);
    for (const file of files) expect(file.contents).toContain(`Generated by \`pnpm codegen\` from ${SCHEMA_PATH}. Do not edit.`);
  });

  it('declares C structs with snake_case fields and flags as bits, docs as comments', () => {
    const header = generated(C_HEADER_PATH);
    expect(header).toContain('/* Came after its tick. */\n#define DEMO_FLAG_LATE (1u << 3)\n');
    expect(header).toContain(
      ['/* One reading. */', 'typedef struct {', '    uint32_t tick_count;', '    /* World NED. */', '    Vec2 pos;', '    uint32_t flags;', '} Sample;'].join('\n'),
    );
    expect(header).toContain('typedef struct {\n    float x_m;\n    float y_m;\n} Vec2;');
    expect(header.indexOf('} Vec2;')).toBeLessThan(header.indexOf('} Sample;'));
  });

  it('lists each struct size and every scalar offset, nested ones depth first, in C and in TS alike', () => {
    const entries = /#define CONTRACT_LAYOUT \\\n([\s\S]*?)\n\n/.exec(generated(C_LAYOUT_PATH))?.[1]?.split(', \\\n').map((e) => e.trim());
    expect(entries).toEqual([
      'sizeof(Vec2)',
      'offsetof(Vec2, x_m)',
      'offsetof(Vec2, y_m)',
      'sizeof(Sample)',
      'offsetof(Sample, tick_count)',
      'offsetof(Sample, pos.x_m)',
      'offsetof(Sample, pos.y_m)',
      'offsetof(Sample, flags)',
    ]);
    expect(generated(TS_PATH)).toContain('  return [\n    // Vec2\n    8, 0, 4,\n    // Sample\n    16, 0, 4, 8, 12,\n  ];');
  });

  it('declares TS interfaces with camelCase fields', () => {
    const ts = generated(TS_PATH);
    expect(ts).toContain('// Came after its tick.\nexport const DEMO_FLAG_LATE = 2 ** 3;');
    expect(ts).toContain(
      ['// One reading.', 'export interface Sample {', '  tickCount: number;', '  // World NED.', '  pos: Vec2;', '  flags: number;', '}'].join('\n'),
    );
  });

  it('writes and reads each field at its offset, through the nested struct for nested fields', () => {
    const ts = generated(TS_PATH);
    expect(ts).toContain(
      [
        'export function writeSample(view: DataView, ptr: number, value: Sample): void {',
        '  view.setUint32(ptr, value.tickCount, true);',
        '  writeVec2(view, ptr + 4, value.pos);',
        '  view.setUint32(ptr + 12, value.flags, true);',
        '}',
      ].join('\n'),
    );
    expect(ts).toContain(
      [
        'export function readSample(view: DataView, ptr: number): Sample {',
        '  return {',
        '    tickCount: view.getUint32(ptr, true),',
        '    pos: readVec2(view, ptr + 4),',
        '    flags: view.getUint32(ptr + 12, true),',
        '  };',
        '}',
      ].join('\n'),
    );
    expect(ts).toContain('  view.setFloat32(ptr + 4, value.yM, true);');
  });
});

describe('generateFiles with enums, constants and i32', () => {
  it('declares an enum as a u32 typedef with its values, constants as unsigned, and i32 as int32_t', () => {
    const header = generatedNamed(C_HEADER_PATH);
    expect(header).toContain(
      ['/* What the demo flies. */', 'typedef uint32_t DemoMode;', '#define DEMO_MODE_IDLE 0u', '/* Stays put. */', '#define DEMO_MODE_HOLD 2u', ''].join('\n'),
    );
    expect(header).toContain('/* Items it holds. */\n#define DEMO_CAPACITY 32u\n');
    expect(header).toContain('typedef struct {\n    int32_t latitude_bam;\n    DemoMode mode;\n} Fix;');
    expect(header.indexOf('typedef uint32_t DemoMode;')).toBeLessThan(header.indexOf('} Fix;'));
  });

  it('declares an enum in TS as constants and the union of their types', () => {
    const ts = generatedNamed(TS_PATH);
    expect(ts).toContain(
      [
        '// What the demo flies.',
        'export const DEMO_MODE_IDLE = 0;',
        '// Stays put.',
        'export const DEMO_MODE_HOLD = 2;',
        'export type DemoMode = typeof DEMO_MODE_IDLE | typeof DEMO_MODE_HOLD;',
      ].join('\n'),
    );
    expect(ts).toContain('// Items it holds.\nexport const DEMO_CAPACITY = 32;');
    expect(ts).toContain('export interface Fix {\n  latitudeBam: number;\n  mode: DemoMode;\n}');
  });

  it('writes and reads an i32 signed and an enum as a u32', () => {
    const ts = generatedNamed(TS_PATH);
    expect(ts).toContain('  view.setInt32(ptr, value.latitudeBam, true);\n  view.setUint32(ptr + 4, value.mode, true);');
    expect(ts).toContain('    latitudeBam: view.getInt32(ptr, true),\n    mode: view.getUint32(ptr + 4, true) as DemoMode,');
  });

  it('gives each struct size for arrays of one', () => {
    expect(generatedNamed(TS_PATH)).toContain('export const STRUCT_SIZE = {\n  Vec2: 8,\n  Fix: 8,\n} as const;');
  });

  it('lists every flag, enum value and constant in C and in TS alike', () => {
    const entries = /#define CONTRACT_VALUES \\\n([\s\S]*?)\n\n/.exec(generatedNamed(C_LAYOUT_PATH))?.[1]?.split(', \\\n').map((e) => e.trim());
    const order = ['DEMO_FLAG_LATE', 'DEMO_FRESH_GPS', 'DEMO_MODE_IDLE', 'DEMO_MODE_HOLD', 'DEMO_CAPACITY'];
    expect(entries).toEqual(order);
    expect(generatedNamed(TS_PATH)).toContain(`export function valuesTable(): number[] {\n  return [\n${order.map((n) => `    ${n},\n`).join('')}  ];\n}`);
  });
});

it('gives a flag on bit 31 the unsigned value a u32 field decodes to', () => {
  const top: Schema = { flags: [{ name: 'DEMO_FLAG_TOP', bit: 31 }], structs: [vec2] };
  const ts = generateFiles(top).find((f) => f.path === TS_PATH)?.contents ?? '';
  const expression = /export const DEMO_FLAG_TOP = (.+);/.exec(ts)?.[1] ?? '';
  expect(new Function(`return ${expression}`)()).toBe(0x80000000);
});

describe('camelCase', () => {
  it('turns snake_case into camelCase, digits included', () => {
    expect(['roll_rate_rad_s', 'i_limit', 'p', 'motor_2_pwm'].map(camelCase)).toEqual(['rollRateRadS', 'iLimit', 'p', 'motor2Pwm']);
  });
});
