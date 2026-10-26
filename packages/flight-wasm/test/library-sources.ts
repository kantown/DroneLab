import { readdir } from 'node:fs/promises';

// flight-core's library code, the way firmware/flight-core/CMakeLists.txt globs it: each .c and .h
// under include/ and src/, sorted, with nothing through a name starting with a dot, as editors and
// Finder leave beside the sources.
export async function librarySources(core: URL): Promise<string[]> {
  const under = async (dir: string): Promise<string[]> => {
    const entries = (await readdir(new URL(dir, core), { withFileTypes: true })).filter((e) => !e.name.startsWith('.'));
    const nested = await Promise.all(entries.map((e) => (e.isDirectory() ? under(`${dir}${e.name}/`) : /\.[ch]$/.test(e.name) ? [`${dir}${e.name}`] : [])));
    return nested.flat();
  };
  return [...(await under('include/')), ...(await under('src/'))].sort();
}
