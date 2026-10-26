// CLAUDE.md MUST 1 for flight-core's library code: no data outside a function's frame, not even
// const. Read from the source, since `nm` cannot tell the compiler's own data (Apple clang's ltmp
// labels, constant pools, switch tables, GCC's CSWTCH) from the code's, and so needs no toolchain.

export interface Finding {
  line: number;
  what: string;
}

// Comments and string and character literals become spaces, keeping the line breaks.
function blankCommentsAndLiterals(source: string): string {
  let out = '';
  let i = 0;
  const blank = (text: string) => text.replace(/[^\n]/g, ' ');
  while (i < source.length) {
    const rest = source.slice(i, i + 2);
    let end: number;
    if (rest === '/*') {
      end = source.indexOf('*/', i + 2);
      end = end < 0 ? source.length : end + 2;
    } else if (rest === '//') {
      end = source.indexOf('\n', i);
      if (end < 0) end = source.length;
    } else if (source[i] === '"' || source[i] === "'") {
      const quote = source[i];
      end = i + 1;
      while (end < source.length && source[end] !== quote && source[end] !== '\n') end += source[end] === '\\' ? 2 : 1;
      end = Math.min(end + 1, source.length);
    } else {
      out += source[i];
      i++;
      continue;
    }
    out += blank(source.slice(i, end));
    i = end;
  }
  return out;
}

// Preprocessor lines, their continuations included, become blank lines.
function blankPreprocessor(text: string): string {
  const lines = text.split('\n');
  let continued = false;
  return lines
    .map((line) => {
      const directive = continued || /^\s*#/.test(line);
      continued = directive && /\\\s*$/.test(line);
      return directive ? '' : line;
    })
    .join('\n');
}

const TOKEN = /[A-Za-z_]\w*|\S/g;
const NAME = /^[A-Za-z_]/;
// Storage classes, qualifiers and function specifiers, which may stand anywhere among the specifiers.
const QUALIFIERS = new Set(['static', 'extern', 'inline', '__inline', '__inline__', 'const', 'volatile', 'restrict', 'register', '_Noreturn', '_Thread_local', '_Atomic']);
const BUILTIN_TYPES = new Set(['void', 'char', 'short', 'int', 'long', 'float', 'double', 'signed', 'unsigned', '_Bool', 'bool', '_Complex']);

// The index just past the parenthesis that closes the one at `open`.
function pastGroup(tokens: string[], open: number): number {
  let depth = 0;
  for (let i = open; i < tokens.length; i++) {
    if (tokens[i] === '(') depth++;
    else if (tokens[i] === ')' && --depth === 0) return i + 1;
  }
  return tokens.length;
}

// `__attribute__((...))` says nothing of what is declared. `_Alignas` needs no reading past: it
// only ever stands in a declaration of data.
function tokenize(text: string): string[] {
  const tokens: string[] = text.match(TOKEN) ?? [];
  const kept: string[] = [];
  for (let i = 0; i < tokens.length; i++) {
    const token = tokens[i] ?? '';
    if (token === '__attribute__') i = pastGroup(tokens, i + 1) - 1;
    else kept.push(token);
  }
  return kept;
}

// Whether the tokens declare one function and nothing else. Read outward from the name, the
// declarator's first suffix is the parameter list; `(*name)` makes a pointer, `[` an array, and a
// comma outside the parentheses a second declarator.
function declaresOneFunction(tokens: string[]): boolean {
  let i = 0;
  const at = () => tokens[i] ?? '';
  while (QUALIFIERS.has(at())) i++;
  if (BUILTIN_TYPES.has(at())) {
    while (BUILTIN_TYPES.has(at()) || QUALIFIERS.has(at())) i++;
  } else if (at() === 'struct' || at() === 'union' || at() === 'enum') {
    i++;
    if (NAME.test(at())) i++;
    if (at() === '{' && tokens[i + 1] === '}') i += 2;
  } else {
    i++;
  }
  // Whether each parenthesis opened before the name holds a pointer; the name ends the loop.
  const pointers = [false];
  for (; at() === '*' || at() === '(' || QUALIFIERS.has(at()); i++) {
    if (at() === '(') pointers.push(false);
    else if (at() === '*') pointers[pointers.length - 1] = true;
  }
  for (i++; at() !== '('; i++) {
    if (at() !== ')' || pointers.pop() === true) return false;
  }
  let depth = 0;
  for (const token of tokens) {
    if (token === '(') depth++;
    else if (token === ')') depth--;
    else if (token === ',' && depth === 0) return false;
  }
  return true;
}

// A declaration ended by ';' at file scope. `{}` stands for a type's body, already skipped.
function declares(text: string): string | null {
  const tokens = tokenize(text);
  if (tokens.length === 0) return null;
  const [first] = tokens;
  if (first === 'typedef' || first === '_Static_assert' || first === 'static_assert') return null;
  if (tokens.includes('=')) return 'an initialised variable';
  const body = tokens.lastIndexOf('}');
  if (body === tokens.length - 1 || declaresOneFunction(tokens)) return null;
  if (body >= 0) return 'a variable of a type defined in place';
  if (tokens.length === 2 && (first === 'struct' || first === 'union' || first === 'enum')) return null;
  return 'a variable';
}

// Every declaration of data at file scope, and every static inside a function. Allowed at file
// scope: functions, prototypes, typedefs, type definitions, _Static_assert and the preprocessor.
// Attributes are read past, and an `extern "C"` block is read as file scope.
export function fileScopeData(source: string): Finding[] {
  const text = blankPreprocessor(blankCommentsAndLiterals(source));
  const findings: Finding[] = [];
  const lineAt = (i: number) => text.slice(0, i).split('\n').length;
  // The line a declaration starting at `from`, after any blank space, begins on.
  const lineFrom = (from: number) => lineAt(from + Math.max(0, text.slice(from).search(/\S/)));
  // The index just past the brace that closes the one at `open`.
  const close = (open: number) => {
    let depth = 0;
    for (let i = open; i < text.length; i++) {
      if (text[i] === '{') depth++;
      else if (text[i] === '}' && --depth === 0) return i + 1;
    }
    return text.length;
  };
  let declaration = '';
  let start = 0;
  // Open `extern "C" {` blocks, whose declarations are at file scope.
  let linkage = 0;
  for (let i = 0; i < text.length; i++) {
    const c = text[i];
    if (c === ';') {
      const what = declares(declaration);
      if (what !== null) findings.push({ line: lineFrom(start), what });
      declaration = '';
      start = i + 1;
    } else if (c === '{') {
      const head = tokenize(declaration);
      if (head.length === 1 && head[0] === 'extern') {
        linkage++;
        declaration = '';
        start = i + 1;
        continue;
      }
      const end = close(i);
      // A function's body; anything else, a type's body or an initialiser, is classified at its ';'.
      if (declaresOneFunction(head)) {
        const body = text.slice(i, end);
        for (const match of body.matchAll(/\bstatic\b/g)) findings.push({ line: lineAt(i + match.index), what: 'a static inside a function' });
        declaration = '';
        start = end;
      } else {
        declaration += '{}';
      }
      i = end - 1;
    } else if (c === '}' && linkage > 0) {
      linkage--;
      start = i + 1;
    } else {
      declaration += c;
    }
  }
  return findings;
}
