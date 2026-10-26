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

// A declaration ended by ';' at file scope. `{}` stands for a type's body, already skipped.
function declares(text: string): string | null {
  const tokens: string[] = text.match(TOKEN) ?? [];
  if (tokens.length === 0) return null;
  const [first] = tokens;
  if (first === 'typedef' || first === '_Static_assert' || first === 'static_assert') return null;
  if (tokens.includes('=')) return 'an initialised variable';
  const body = tokens.lastIndexOf('}');
  if (body >= 0) return body === tokens.length - 1 ? null : 'a variable of a type defined in place';
  if (tokens.length === 2 && (first === 'struct' || first === 'union' || first === 'enum')) return null;
  // A function's declarator is its name and then its parameters; `(*` is a pointer to one, and an
  // array's size may hold a parenthesis of its own.
  const open = tokens.findIndex((t) => t === '(' || t === '[');
  if (tokens[open] === '(' && tokens[open + 1] !== '*') return null;
  return 'a variable';
}

// Every declaration of data at file scope, and every static inside a function. Allowed at file
// scope: functions, prototypes, typedefs, type definitions, _Static_assert and the preprocessor.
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
  for (let i = 0; i < text.length; i++) {
    const c = text[i];
    if (c === ';') {
      const what = declares(declaration);
      if (what !== null) findings.push({ line: lineFrom(start), what });
      declaration = '';
      start = i + 1;
    } else if (c === '{') {
      const end = close(i);
      const head = declaration.trim();
      // A function's body; anything else, a type's body or an initialiser, is classified at its ';'.
      if (head.endsWith(')') && !head.includes('=')) {
        const body = text.slice(i, end);
        for (const match of body.matchAll(/\bstatic\b/g)) findings.push({ line: lineAt(i + match.index), what: 'a static inside a function' });
        declaration = '';
        start = end;
      } else {
        declaration += '{}';
      }
      i = end - 1;
    } else {
      declaration += c;
    }
  }
  return findings;
}
