import { readFileSync } from 'node:fs';
import { join } from 'node:path';
import { fileURLToPath } from 'node:url';

import { describe, expect, it } from 'vitest';

import {
  C_HEADER_PATH,
  C_LAYOUT_PATH,
  C_SCHEMA_PATH,
  camelCase,
  describeContract,
  generateFiles,
  layout,
  SCHEMA_PATH,
  TS_PATH,
  UNITLESS_FIELDS,
  type ContractDescription,
  type FlagSpec,
  type MessageSpec,
  type Schema,
  type StructSpec,
} from '../codegen/generate';
import { fnv1a32 } from '../src/hash';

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
    { name: 'flags', type: 'u32', set: 'DemoFlags' },
  ],
};
const schema: Schema = { flags: [{ name: 'DEMO_FLAG_LATE', bit: 3, set: 'DemoFlags', doc: 'Came after its tick.' }], structs: [vec2, sample] };

const generated = (path: string) => generateFiles(schema).find((f) => f.path === path)?.contents ?? '';

const fix: StructSpec = {
  name: 'Fix',
  fields: [
    { name: 'latitude_bam', type: 'i32' },
    { name: 'mode', type: 'DemoMode' },
  ],
};
const status: StructSpec = {
  name: 'Status',
  fields: [
    { name: 'flags', type: 'u32', set: 'DemoFlags' },
    { name: 'fresh', type: 'u32', set: 'DemoFresh' },
  ],
};
const named: Schema = {
  flags: [
    { name: 'DEMO_FLAG_LATE', bit: 3, set: 'DemoFlags' },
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
  structs: [vec2, fix, status],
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
  const withFlag = (name: string, bit: number, set = 'DemoSet'): Schema => ({
    flags: [
      { name: 'DEMO_FLAG_A', bit: 0, set: 'DemoSet' },
      { name, bit, set },
    ],
    structs: [vec2, { name: 'Holder', fields: [{ name: 'flags', type: 'u32', set: 'DemoSet' }] }],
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
    ['a flag bit taken twice in one set', withFlag('DEMO_FLAG_B', 0), 'flag DEMO_FLAG_B: bit 0 is taken in DemoSet'],
    [
      'a flag without a set',
      { flags: [{ name: 'DEMO_FLAG_B', bit: 0 } as unknown as FlagSpec], structs: [vec2] },
      'flag DEMO_FLAG_B: needs a set',
    ],
    ['a flag set not in PascalCase', withFlag('DEMO_FLAG_B', 1, 'demo_set'), 'flag DEMO_FLAG_B: set demo_set must be PascalCase'],
    ['a flag set named like an enum', { ...named, flags: [{ name: 'DEMO_FLAG_B', bit: 0, set: 'DemoMode' }] }, 'flag DEMO_FLAG_B: set DemoMode is named like an enum'],
    [
      'a struct named like a flag set',
      { ...named, structs: [...named.structs, { name: 'DemoFresh', fields: [{ name: 'x_m', type: 'f32' }] }] },
      'struct DemoFresh: defined twice',
    ],
    ['a flag set no field holds', { ...named, structs: [vec2, fix] }, 'flag set DemoFlags: no field holds it'],
    [
      'a field holding a set no flag is in',
      { ...named, structs: [...named.structs, { name: 'Odd', fields: [{ name: 'bits', type: 'u32', set: 'DemoNope' }] }] },
      'Odd.bits: holds flag set DemoNope, which no flag is in',
    ],
    [
      'a flag set held by a field that is not a u32',
      { ...named, structs: [...named.structs, { name: 'Odd', fields: [{ name: 'bits', type: 'i32', set: 'DemoFlags' }] }] },
      'Odd.bits: only a u32 holds a flag set',
    ],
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
  it('writes the C header, the C layout table, the C description and the TS module, each marked as generated', () => {
    const files = generateFiles(schema);
    expect(files.map((f) => f.path)).toEqual([C_HEADER_PATH, C_LAYOUT_PATH, C_SCHEMA_PATH, TS_PATH]);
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

  it('asserts each C struct has the contract size, so a target that lays one out otherwise cannot build', () => {
    const header = generated(C_HEADER_PATH);
    expect(header).toContain('} Vec2;\n_Static_assert(sizeof(Vec2) == 8u, "Vec2 is not the contract\'s 8 bytes");\n');
    expect(header).toContain('} Sample;\n_Static_assert(sizeof(Sample) == 16u, "Sample is not the contract\'s 16 bytes");\n');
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
    expect(generatedNamed(TS_PATH)).toContain('export const STRUCT_SIZE = {\n  Vec2: 8,\n  Fix: 8,\n  Status: 8,\n} as const;');
  });

  it('lists every flag, enum value and constant in C and in TS alike', () => {
    const entries = /#define CONTRACT_VALUES \\\n([\s\S]*?)\n\n/.exec(generatedNamed(C_LAYOUT_PATH))?.[1]?.split(', \\\n').map((e) => e.trim());
    const order = ['DEMO_FLAG_LATE', 'DEMO_FRESH_GPS', 'DEMO_MODE_IDLE', 'DEMO_MODE_HOLD', 'DEMO_CAPACITY'];
    expect(entries).toEqual(order);
    expect(generatedNamed(TS_PATH)).toContain(`export function valuesTable(): number[] {\n  return [\n${order.map((n) => `    ${n},\n`).join('')}  ];\n}`);
  });
});

it('gives a flag on bit 31 the unsigned value a u32 field decodes to', () => {
  const top: Schema = {
    flags: [{ name: 'DEMO_FLAG_TOP', bit: 31, set: 'DemoFlags' }],
    structs: [{ name: 'Holder', fields: [{ name: 'flags', type: 'u32', set: 'DemoFlags' }] }],
  };
  const ts = generateFiles(top).find((f) => f.path === TS_PATH)?.contents ?? '';
  const expression = /export const DEMO_FLAG_TOP = (.+);/.exec(ts)?.[1] ?? '';
  expect(new Function(`return ${expression}`)()).toBe(0x80000000);
});

describe('camelCase', () => {
  it('turns snake_case into camelCase, digits included', () => {
    expect(['roll_rate_rad_s', 'i_limit', 'p', 'motor_2_pwm'].map(camelCase)).toEqual(['rollRateRadS', 'iLimit', 'p', 'motor2Pwm']);
  });
});

const head: StructSpec = { name: 'Head', fields: [{ name: 'count', type: 'u32' }] };
const framed: Schema = {
  flags: [],
  enums: [
    {
      name: 'MessageType',
      values: [
        { name: 'MESSAGE_TYPE_PING', value: 1 },
        { name: 'MESSAGE_TYPE_BLOB', value: 2 },
        { name: 'MESSAGE_TYPE_TEXT', value: 3 },
        { name: 'MESSAGE_TYPE_ARM', value: 255 },
      ],
    },
  ],
  constants: [
    { name: 'FRAME_MAX_PAYLOAD', value: 64 },
    { name: 'DEMO_ITEMS', value: 7 },
    { name: 'DEMO_TEXT_MAX', value: 60 },
  ],
  structs: [vec2, head],
  messages: [
    { type: 'MESSAGE_TYPE_PING', payload: 'Vec2' },
    { type: 'MESSAGE_TYPE_BLOB', payload: 'Head', items: { type: 'Vec2', max: 'DEMO_ITEMS' } },
    { type: 'MESSAGE_TYPE_TEXT', payload: 'Head', items: { type: 'u8', max: 'DEMO_TEXT_MAX' } },
    { type: 'MESSAGE_TYPE_ARM', reserved: true },
  ],
};
const generatedFramed = (path: string) => generateFiles(framed).find((f) => f.path === path)?.contents ?? '';

describe('the message table', () => {
  const withMessages = (messages: MessageSpec[], rest: Partial<Schema> = {}): Schema => ({ ...framed, messages, ...rest });
  const [ping, blob, text, arm] = framed.messages ?? [];
  const types = (values: { name: string; value: number }[]) => [{ name: 'MessageType', values }];

  it('accepts a payload with up to its maximum of struct or byte items, up to FRAME_MAX_PAYLOAD', () => {
    expect(() => layout(framed)).not.toThrow();
  });

  it.each<[string, Schema, string]>([
    ['a type that is no MessageType value', withMessages([{ type: 'MESSAGE_TYPE_NOPE' }]), 'message MESSAGE_TYPE_NOPE: not a MessageType value'],
    ['a type listed twice, so its id twice', withMessages([ping!, ping!]), 'message MESSAGE_TYPE_PING: listed twice'],
    [
      'id 0',
      withMessages([{ type: 'MESSAGE_TYPE_NONE' }], { enums: types([{ name: 'MESSAGE_TYPE_NONE', value: 0 }]) }),
      'message MESSAGE_TYPE_NONE: id 0 is never a message',
    ],
    [
      'an id over 255',
      withMessages([{ type: 'MESSAGE_TYPE_WIDE' }], { enums: types([{ name: 'MESSAGE_TYPE_WIDE', value: 256 }]) }),
      'message MESSAGE_TYPE_WIDE: id 256 does not fit the type byte',
    ],
    ['a type left out of the table', withMessages([ping!, blob!, text!]), 'MessageType value MESSAGE_TYPE_ARM: not in the message table'],
    ['an unknown payload struct', withMessages([{ type: 'MESSAGE_TYPE_PING', payload: 'Nope' }]), 'message MESSAGE_TYPE_PING: unknown struct Nope'],
    [
      'an unknown item type',
      withMessages([{ type: 'MESSAGE_TYPE_BLOB', payload: 'Head', items: { type: 'u16', max: 'DEMO_ITEMS' } }]),
      'message MESSAGE_TYPE_BLOB: unknown item type u16',
    ],
    [
      'an item maximum that is not a constant',
      withMessages([{ type: 'MESSAGE_TYPE_BLOB', payload: 'Head', items: { type: 'Vec2', max: '7' } }]),
      'message MESSAGE_TYPE_BLOB: item maximum 7 is not a constant',
    ],
    [
      'items over the maximum',
      withMessages([ping!, blob!, text!, arm!], { constants: [{ name: 'FRAME_MAX_PAYLOAD', value: 64 }, { name: 'DEMO_ITEMS', value: 8 }, { name: 'DEMO_TEXT_MAX', value: 60 }] }),
      'message MESSAGE_TYPE_BLOB: up to 68 bytes, over FRAME_MAX_PAYLOAD (64)',
    ],
    [
      'byte items over the maximum',
      withMessages([ping!, blob!, text!, arm!], { constants: [{ name: 'FRAME_MAX_PAYLOAD', value: 64 }, { name: 'DEMO_ITEMS', value: 7 }, { name: 'DEMO_TEXT_MAX', value: 61 }] }),
      'message MESSAGE_TYPE_TEXT: up to 65 bytes, over FRAME_MAX_PAYLOAD (64)',
    ],
    [
      'a payload over the maximum',
      withMessages([ping!], { constants: [{ name: 'FRAME_MAX_PAYLOAD', value: 7 }] }),
      'message MESSAGE_TYPE_PING: up to 8 bytes, over FRAME_MAX_PAYLOAD (7)',
    ],
    ['a reserved message with a payload', withMessages([{ type: 'MESSAGE_TYPE_ARM', reserved: true, payload: 'Vec2' }]), 'message MESSAGE_TYPE_ARM: a reserved message has no payload'],
    [
      'a reserved message with items',
      withMessages([{ type: 'MESSAGE_TYPE_ARM', reserved: true, items: { type: 'u8', max: 'DEMO_ITEMS' } }]),
      'message MESSAGE_TYPE_ARM: a reserved message has no payload',
    ],
    ['messages without the MessageType enum', withMessages([ping!], { enums: [] }), 'messages: need the MessageType enum'],
    [
      'a table of reserved messages only',
      withMessages([arm!], { enums: types([{ name: 'MESSAGE_TYPE_ARM', value: 255 }]) }),
      'messages: every one is reserved, so none encodes',
    ],
    ['messages without FRAME_MAX_PAYLOAD', withMessages([ping!], { constants: [] }), 'messages: need the constant FRAME_MAX_PAYLOAD'],
  ])('rejects %s', (_, bad, message) => {
    expect(() => layout(bad)).toThrow(message);
    expect(() => generateFiles(bad)).toThrow(message);
  });

  it('emits the table as a C X-macro, sizes by sizeof and the item maximum by its constant', () => {
    expect(generatedFramed(C_HEADER_PATH)).toContain(
      [
        '#define CONTRACT_MESSAGES(X) \\',
        '    X(MESSAGE_TYPE_PING, sizeof(Vec2), 0u, 0u, 0u) \\',
        '    X(MESSAGE_TYPE_BLOB, sizeof(Head), sizeof(Vec2), DEMO_ITEMS, 0u) \\',
        '    X(MESSAGE_TYPE_TEXT, sizeof(Head), 1u, DEMO_TEXT_MAX, 0u) \\',
        '    X(MESSAGE_TYPE_ARM, 0u, 0u, 0u, 1u)\n',
      ].join('\n'),
    );
  });

  it('emits the table as TS data, and the message union encodeMessage takes', () => {
    const ts = generatedFramed(TS_PATH);
    expect(ts).toContain(
      [
        'export const MESSAGES: readonly MessageLayout[] = [',
        "  { type: MESSAGE_TYPE_PING, name: 'MESSAGE_TYPE_PING', payload: 'Vec2', size: 8, item: null, itemSize: 0, maxItems: 0, reserved: false },",
        "  { type: MESSAGE_TYPE_BLOB, name: 'MESSAGE_TYPE_BLOB', payload: 'Head', size: 4, item: 'Vec2', itemSize: 8, maxItems: 7, reserved: false },",
        "  { type: MESSAGE_TYPE_TEXT, name: 'MESSAGE_TYPE_TEXT', payload: 'Head', size: 4, item: 'u8', itemSize: 1, maxItems: 60, reserved: false },",
        "  { type: MESSAGE_TYPE_ARM, name: 'MESSAGE_TYPE_ARM', payload: null, size: 0, item: null, itemSize: 0, maxItems: 0, reserved: true },",
        '];',
      ].join('\n'),
    );
    expect(ts).toContain(
      [
        'export type Message =',
        '  | { type: typeof MESSAGE_TYPE_PING; payload: Vec2 }',
        '  | { type: typeof MESSAGE_TYPE_BLOB; payload: Head; items: Vec2[] }',
        '  | { type: typeof MESSAGE_TYPE_TEXT; payload: Head; items: Uint8Array };',
      ].join('\n'),
    );
    expect(ts).toContain('export const STRUCT_CODECS = {\n  Vec2: { write: writeVec2, read: readVec2 },\n  Head: { write: writeHead, read: readHead },\n};');
  });

  it('emits no message table for a schema without one', () => {
    expect(generated(C_HEADER_PATH)).not.toContain('CONTRACT_MESSAGES');
    expect(generated(TS_PATH)).not.toContain('MESSAGES');
  });
});

describe('the description', () => {
  it('holds every constant, enum, flag set, struct with its fields and message, by name, without doc strings', () => {
    const both: Schema = {
      ...framed,
      flags: named.flags,
      enums: [...(named.enums ?? []), ...(framed.enums ?? [])],
      constants: [...(named.constants ?? []), ...(framed.constants ?? [])],
      structs: [...named.structs, head],
    };
    const description = JSON.parse(describeContract(both)) as ContractDescription;
    expect(description).toEqual({
      constants: { DEMO_CAPACITY: 32, FRAME_MAX_PAYLOAD: 64, DEMO_ITEMS: 7, DEMO_TEXT_MAX: 60 },
      enums: {
        DemoMode: { DEMO_MODE_IDLE: 0, DEMO_MODE_HOLD: 2 },
        MessageType: { MESSAGE_TYPE_PING: 1, MESSAGE_TYPE_BLOB: 2, MESSAGE_TYPE_TEXT: 3, MESSAGE_TYPE_ARM: 255 },
      },
      flagSets: { DemoFlags: { DEMO_FLAG_LATE: 3 }, DemoFresh: { DEMO_FRESH_GPS: 3 } },
      structs: {
        Vec2: { size: 8, fields: [['x_m', 'f32', 0], ['y_m', 'f32', 4]] },
        Fix: { size: 8, fields: [['latitude_bam', 'i32', 0], ['mode', 'u32', 4, 'DemoMode']] },
        Status: { size: 8, fields: [['flags', 'u32', 0, 'DemoFlags'], ['fresh', 'u32', 4, 'DemoFresh']] },
        Head: { size: 4, fields: [['count', 'u32', 0]] },
      },
      messages: {
        MESSAGE_TYPE_PING: { id: 1, payload: 'Vec2', size: 8 },
        MESSAGE_TYPE_BLOB: { id: 2, payload: 'Head', size: 4, item: 'Vec2', itemSize: 8, maxItems: 7 },
        MESSAGE_TYPE_TEXT: { id: 3, payload: 'Head', size: 4, item: 'u8', itemSize: 1, maxItems: 60 },
        MESSAGE_TYPE_ARM: { id: 255, reserved: true },
      },
    });
  });

  it('names an enum field by its enum', () => {
    const description = JSON.parse(describeContract(named)) as ContractDescription;
    expect(description.enums).toEqual({ DemoMode: { DEMO_MODE_IDLE: 0, DEMO_MODE_HOLD: 2 } });
    expect(description.structs.Fix?.fields[1]).toEqual(['mode', 'u32', 4, 'DemoMode']);
    expect(describeContract(named)).not.toContain('What the demo flies.');
  });

  it('is in the TS module as CONTRACT_SCHEMA with its FNV-1a 32 as CONTRACT_HASH, and in C as bytes and the hash', () => {
    const description = describeContract(framed);
    const hash = `0x${fnv1a32(new TextEncoder().encode(description)).toString(16).padStart(8, '0')}`;
    const ts = generatedFramed(TS_PATH);
    expect(ts).toContain(`export const CONTRACT_SCHEMA = ${JSON.stringify(description)};`);
    expect(ts).toContain(`export const CONTRACT_HASH = ${hash};`);
    expect(generatedFramed(C_HEADER_PATH)).toContain(`#define CONTRACT_HASH ${hash}u\n`);

    const macro = /#define CONTRACT_SCHEMA_BYTES \\\n([\s\S]*?)\n\n/.exec(generatedFramed(C_SCHEMA_PATH))?.[1] ?? '';
    const bytes = macro.split(/,\s*(?:\\\n)?/).map((b) => Number.parseInt(b.trim(), 16));
    expect(new TextDecoder().decode(Uint8Array.from(bytes))).toBe(description);
  });

  it('changes its hash with any name, kind or offset, and not with a doc string', () => {
    const hashOf = (s: Schema) => fnv1a32(new TextEncoder().encode(describeContract(s)));
    const base = hashOf(named);
    expect(hashOf({ ...named, structs: [vec2, { ...fix, fields: [{ name: 'latitude_bam', type: 'i32' }, { name: 'mode2', type: 'DemoMode' }] }, status] })).not.toBe(base);
    expect(hashOf({ ...named, structs: [vec2, { ...fix, doc: 'Another doc.' }, status] })).toBe(base);
  });
});

describe('unit suffixes', () => {
  const vec3: StructSpec = { name: 'Vec3', fields: ['x', 'y', 'z'].map((name) => ({ name, type: 'f32' })) };
  const quat: StructSpec = { name: 'Quat', fields: ['w', 'x', 'y', 'z'].map((name) => ({ name, type: 'f32' })) };
  const withFields = (fields: StructSpec['fields'], name = 'Probe'): Schema => ({ flags: [], structs: [vec3, quat, { name, fields }] });

  it.each(['s', 'hz', 'm', 'm_s', 'm_s2', 'rad', 'rad_s', 'ut', 'pa', 'n', 'c'])('takes an f32, Vec3 or Quat field ending in _%s', (unit) => {
    expect(() => layout(withFields([{ name: `value_${unit}`, type: 'f32' }]))).not.toThrow();
    expect(() => layout(withFields([{ name: `value_${unit}`, type: 'Vec3' }]))).not.toThrow();
    expect(() => layout(withFields([{ name: `value_${unit}`, type: 'Quat' }]))).not.toThrow();
  });

  it.each(['f32', 'Vec3', 'Quat'])('rejects a %s field without one that is not on the unit-less list', (type) => {
    expect(() => layout(withFields([{ name: 'value', type }]))).toThrow(
      'Probe.value: needs a unit suffix (_s, _hz, _m, _m_s, _m_s2, _rad, _rad_s, _ut, _pa, _n, _c) or a place on the unit-less list',
    );
    expect(() => layout(withFields([{ name: 'values', type }]))).toThrow('Probe.values: needs a unit suffix');
  });

  it('lets a Vec3 and a Quat hold bare components, and a listed field go without a suffix', () => {
    expect(() => layout(withFields([{ name: 'p', type: 'f32' }], 'PidOutput'))).not.toThrow();
    expect(() => layout(withFields([{ name: 'attitude', type: 'Quat' }], 'SimTruth'))).not.toThrow();
    expect(() => layout(withFields([{ name: 'p', type: 'f32' }], 'Other'))).toThrow('Other.p: needs a unit suffix');
  });

  it('leaves u32, i32 and the fields of other structs alone', () => {
    const fields = [
      { name: 'count', type: 'u32' },
      { name: 'turn', type: 'i32' },
      { name: 'pos', type: 'Vec2' },
    ];
    expect(() => layout({ flags: [], structs: [vec2, { name: 'Probe', fields }] })).not.toThrow();
  });

  it('lists only fields the committed schema has, each an f32, Vec3 or Quat without a suffix', () => {
    const flight = JSON.parse(readFileSync(join(root, SCHEMA_PATH), 'utf8')) as Schema;
    const fields = new Map<string, string>(flight.structs.flatMap((s) => s.fields.map((f) => [`${s.name}.${f.name}`, f.type])));
    for (const entry of UNITLESS_FIELDS) expect(['f32', 'Vec3', 'Quat'], entry).toContain(fields.get(entry));
  });
});
