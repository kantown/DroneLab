export interface Rng {
  // Whole number in [0, 2^32).
  uint32(): number;
  // In [0, 1), in steps of 2^-32.
  uniform(): number;
  // Standard normal from exactly two uint32 draws, so how far the stream has advanced never depends
  // on the values drawn. Math.log and Math.cos are implementation-approximated, so the values are
  // fixed per JS engine, not across engines.
  normal(): number;
}

const TWO_POW_32 = 2 ** 32;

export function createRng(seed: number): Rng {
  if (!(Number.isInteger(seed) && seed >= 0 && seed < TWO_POW_32)) {
    throw new Error(`seed must be a whole number in [0, ${TWO_POW_32 - 1}], got ${seed}`);
  }

  // sfc32, Chris Doty-Humphrey's Small Fast Counting generator (PractRand), on int32 words. The
  // seed goes in b with a = c = 0 and the counter at 1; the first 12 outputs are dropped so that
  // nearby seeds have diverged.
  let a = 0;
  let b = seed | 0;
  let c = 0;
  let counter = 1;
  const uint32 = () => {
    const t = (a + b + counter) | 0;
    counter = (counter + 1) | 0;
    a = b ^ (b >>> 9);
    b = (c + (c << 3)) | 0;
    c = (((c << 21) | (c >>> 11)) + t) | 0;
    return t >>> 0;
  };
  for (let i = 0; i < 12; i++) uint32();

  const uniform = () => uint32() / TWO_POW_32;

  return {
    uint32,
    uniform,
    // Box–Muller, cosine half only: the sine half is dropped, not kept for the next call, so every
    // call draws twice. 1 - uniform() is in (0, 1], so the log is finite.
    normal: () => Math.sqrt(-2 * Math.log(1 - uniform())) * Math.cos(2 * Math.PI * uniform()),
  };
}
