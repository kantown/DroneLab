import { readdir, readFile } from 'node:fs/promises';
import { describe, expect, it } from 'vitest';

import { fileScopeData } from './file-scope';

const CORE = new URL('../../../firmware/flight-core/', import.meta.url);

async function filesUnder(dir: string): Promise<string[]> {
  const entries = await readdir(new URL(dir, CORE), { withFileTypes: true });
  const nested = await Promise.all(entries.map((e) => (e.isDirectory() ? filesUnder(`${dir}${e.name}/`) : [`${dir}${e.name}`])));
  return nested.flat();
}

const library = [...(await filesUnder('include/')), ...(await filesUnder('src/'))];

describe('flight-core library code', () => {
  it('is every file in include/ and src/, the generated contract and the frame codec among them', () => {
    expect(library).toEqual(expect.arrayContaining(['include/flight_core/contract.h', 'include/flight_core/frame.h', 'src/frame.c', 'src/flight.c']));
  });

  it.each(library)('%s holds no data outside a function frame (CLAUDE.md MUST 1)', async (path) => {
    expect(fileScopeData(await readFile(new URL(path, CORE), 'utf8'))).toEqual([]);
  });
});

describe('fileScopeData', () => {
  it.each([
    ['a table, const or not', 'static const uint32_t crc_table[256] = {0, 0x77073096u};', 'an initialised variable'],
    ['an initialised scalar', 'float gain = 1.0f;', 'an initialised variable'],
    ['a variable', 'uint32_t calls;', 'a variable'],
    ['an extern variable', 'extern FlightState state;', 'a variable'],
    ['an array', 'static Vec3 history[8];', 'a variable'],
    ['a function pointer', 'void (*hook)(void);', 'a variable'],
    ['an array sized by a parenthesis', 'static uint8_t scratch[sizeof(Vec3)];', 'a variable'],
    ['a compound literal', 'Vec3 origin = (Vec3){0};', 'an initialised variable'],
    ['a variable of a type defined in place', 'struct { int a; } pair;', 'a variable of a type defined in place'],
    ['a variable after an apostrophe in a directive', "#error don't build this\nint x;", 'a variable'],
    ['a variable a directive continues onto', '#define DECLARE \\\n    static int y;\nint x;', 'a variable'],
    ['a variable before a comment that ends the file', 'int x; // the end', 'a variable'],
  ])('finds %s', (_, source, what) => {
    const at = source.split('\n').length + 3;
    expect(fileScopeData(`#include <stdint.h>\n/* two\n   lines */\n${source}`)).toEqual([{ line: at, what }]);
  });

  it('finds a static inside a function, on its line', () => {
    const source = ['uint32_t count(void) {', '    if (1) {', '        static uint32_t calls;', '        return ++calls;', '    }', '}'].join('\n');
    expect(fileScopeData(source)).toEqual([{ line: 3, what: 'a static inside a function' }]);
  });

  it.each([
    ['a function', 'static float twice(float x) {\n    float y[2] = {x, x};\n    return y[0] + y[1];\n}'],
    ['a prototype', 'bool frame_parser_next(FrameParser *parser, FrameResult *result);'],
    ['a typedef of a struct', 'typedef struct {\n    struct { int a; } inner;\n    float b;\n} Outer;'],
    ['a named struct', 'struct Pair { int a; int b; };'],
    ['a forward declaration', 'struct Pair;'],
    ['an enum', 'typedef enum { A, B, } Letter;\nenum { C, D };'],
    ['a typedef of a function pointer', 'typedef void (*Hook)(void);'],
    ['a _Static_assert at file scope', '_Static_assert(sizeof(Vec3) == 12u, "Vec3 is 12 bytes");'],
    ['the preprocessor', '#define TABLE \\\n    {1, 2, 3}\n#if defined(X)\n#endif'],
    ['comments and strings', '/* static int a = 1; */\n// int b;\nvoid f(void) {\n    puts("say \\"static int c;\\" {");\n    char d = \'{\';\n}'],
    ['a _Static_assert inside a function', 'void f(void) {\n    _Static_assert(1, "one");\n}'],
    ['a function returning a pointer, its name in parentheses', 'int *(make)(void);'],
    ['an X-macro expanded inside a function', 'int f(uint32_t type) {\n#define ROW(id) if (type == (id)) return 1;\n    ROWS(ROW)\n#undef ROW\n    return 0;\n}'],
  ])('allows %s', (_, source) => {
    expect(fileScopeData(source)).toEqual([]);
  });
});
