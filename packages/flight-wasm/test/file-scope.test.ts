import { cp, mkdir, mkdtemp, readFile, rm, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { pathToFileURL } from 'node:url';
import { describe, expect, it } from 'vitest';

import { fileScopeData } from './file-scope';
import { librarySources } from './library-sources';

const CORE = new URL('../../../firmware/flight-core/', import.meta.url);
const library = await librarySources(CORE);
const STM32 = new URL('../../../firmware/stm32/', import.meta.url);
const diag = await librarySources(new URL('diag/', STM32));
const safety = await librarySources(new URL('safety/', STM32));
const hil = await librarySources(new URL('hil/', STM32));

describe('flight-core library code', () => {
  it('is every file in include/ and src/, the generated contract and the frame codec among them', () => {
    expect(library).toEqual(expect.arrayContaining(['include/flight_core/contract.h', 'include/flight_core/frame.h', 'src/frame.c', 'src/flight.c']));
  });

  it.each(library)('%s holds no data outside a function frame (CLAUDE.md MUST 1)', async (path) => {
    expect(fileScopeData(await readFile(new URL(path, CORE), 'utf8'))).toEqual([]);
  });

  it('leaves out what editors and Finder put beside the sources, as the build does', async () => {
    const copy = await mkdtemp(join(tmpdir(), 'flight-core-'));
    try {
      const root = pathToFileURL(`${copy}/`);
      await Promise.all(['include', 'src'].map((dir) => cp(new URL(dir, CORE), new URL(dir, root), { recursive: true })));
      await mkdir(new URL('src/.cache/', root));
      const data = 'static int leftover;\n';
      await Promise.all(['src/.frame.c.swp', 'src/a.c~', 'src/.DS_Store', 'include/.DS_Store', 'src/.cache/frame.c', 'src/.hidden.c'].map((path) => writeFile(new URL(path, root), data)));
      const listed = await librarySources(root);
      expect(listed).toEqual(library);
      for (const path of listed) expect(fileScopeData(await readFile(new URL(path, root), 'utf8')), path).toEqual([]);
    } finally {
      await rm(copy, { recursive: true, force: true });
    }
  });
});

describe.each([
  ['diagnostics core', 'diag/', diag, ['include/diag/diag.h', 'include/diag/safety.h', 'src/diag.c', 'src/safety.c']],
  ['safety gate', 'safety/', safety, ['include/safety/safety.h', 'src/safety.c']],
  ['HIL core', 'hil/', hil, ['include/hil/hil.h', 'src/hil.c']],
])('the STM32 %s', (_name, dir, sources, expected) => {
  it('is every file in include/ and src/', () => {
    expect(sources).toEqual(expect.arrayContaining(expected));
  });

  it.each(sources)('%s holds no data outside a function frame (CLAUDE.md MUST 1)', async (path) => {
    expect(fileScopeData(await readFile(new URL(path, new URL(dir, STM32)), 'utf8'))).toEqual([]);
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
    ['a variable with an attribute', 'static int x __attribute__((unused));', 'a variable'],
    ['an aligned array', '_Alignas(4) static uint8_t buf[16];', 'a variable'],
    ['a variable declared beside a prototype', 'int f(void), counter;', 'a variable'],
    ['a variable whose name is in parentheses', 'static int (counter);', 'a variable'],
    ['a pointer to a function returning a pointer', 'static int *(*make)(void);', 'a variable'],
    ['an extern variable of a type defined in place', 'extern struct { int a; } shared;', 'a variable of a type defined in place'],
  ])('finds %s', (_, source, what) => {
    const at = source.split('\n').length + 3;
    expect(fileScopeData(`#include <stdint.h>\n/* two\n   lines */\n${source}`)).toEqual([{ line: at, what }]);
  });

  it('finds variables inside and after the extern "C" block of a header, on their lines', () => {
    const source = ['#ifdef __cplusplus', 'extern "C" {', '#endif', '', 'uint32_t frames_seen;', 'bool frame_parser_next(FrameParser *parser, FrameResult *result);', '#ifdef __cplusplus', '}', '#endif', 'uint32_t frames_lost;'].join('\n');
    expect(fileScopeData(source)).toEqual([
      { line: 5, what: 'a variable' },
      { line: 10, what: 'a variable' },
    ]);
  });

  it.each([
    ['', 'uint32_t count(void) {'],
    [' after an attribute', '__attribute__((noinline)) static uint32_t count(void) {'],
  ])('finds a static inside a function%s, on its line', (_, head) => {
    const source = [head, '    if (1) {', '        static uint32_t calls;', '        return ++calls;', '    }', '}'].join('\n');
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
    ['a prototype of several type words', 'static inline unsigned const long int count(const unsigned char *bytes, size_t length);'],
    ['a prototype returning a const pointer', 'const char *const describe(int code);'],
    ['a prototype after an attribute', '__attribute__((const)) int twice(int x);'],
    ['a prototype returning a pointer to a struct', 'struct Pair *make_pair(void);'],
    ['a prototype after an extern "C" block', 'extern "C" {\nint f(void);\n}\nint g(void);'],
    ['a prototype with an attribute', 'int f(void) __attribute__((const));'],
    ['a function with attributes', '__attribute__((unused)) static inline int f(void) {\n    return 1;\n}'],
    ['a function its name in parentheses', 'static int (twice)(int x) {\n    return 2 * x;\n}'],
    ['a function returning a struct defined in place', 'struct { int a; } make(void);'],
    ['types, prototypes and a function inside extern "C"', '#ifdef __cplusplus\nextern "C" {\n#endif\ntypedef struct { int a; } A;\nint f(A *a);\nint g(void) {\n    return 0;\n}\n#ifdef __cplusplus\n}\n#endif'],
    ['an X-macro expanded inside a function', 'int f(uint32_t type) {\n#define ROW(id) if (type == (id)) return 1;\n    ROWS(ROW)\n#undef ROW\n    return 0;\n}'],
  ])('allows %s', (_, source) => {
    expect(fileScopeData(source)).toEqual([]);
  });
});
