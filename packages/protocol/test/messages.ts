import { camelCase, type ContractDescription } from '../codegen/generate';
import { CONTRACT_SCHEMA, MESSAGES, type Message } from '../src/index';

export const description = JSON.parse(CONTRACT_SCHEMA) as ContractDescription;

// A value of every field of `struct`, f32s that do not survive float32, and what writeX keeps of it.
export function sample(struct: string, seed: number): { value: Record<string, unknown>; kept: Record<string, unknown> } {
  const value: Record<string, unknown> = {};
  const kept: Record<string, unknown> = {};
  (description.structs[struct]?.fields ?? []).forEach(([name, kind, , holds], i) => {
    const key = camelCase(name);
    const values = Object.values(description.enums[holds ?? ''] ?? {});
    if (kind === 'f32') [value[key], kept[key]] = [seed * 0.1 + i * 0.37 - 3, Math.fround(seed * 0.1 + i * 0.37 - 3)];
    else if (kind === 'i32') value[key] = kept[key] = -(seed * 1000 + i);
    else if (kind === 'u32') value[key] = kept[key] = values.length > 0 ? values[(seed + i) % values.length] : seed * 7 + i;
    else [value[key], kept[key]] = [sample(kind, seed + i).value, sample(kind, seed + i).kept];
  });
  return { value, kept };
}

// Every message the contract encodes, with three items where it takes any, and what decoding gives.
export function sampleMessages(seed = 1): { message: Message; decoded: Message }[] {
  return MESSAGES.filter((row) => !row.reserved).map((row) => {
    const message: Record<string, unknown> = { type: row.type };
    const decoded: Record<string, unknown> = { type: row.type };
    if (row.payload !== null) [message.payload, decoded.payload] = [sample(row.payload, seed).value, sample(row.payload, seed).kept];
    if (row.item === 'u8') message.items = decoded.items = Uint8Array.of(0, 0x7b, 0xff, seed, 0xc1);
    else if (row.item !== null) {
      const items = [0, 1, 2].map((i) => sample(row.item ?? '', seed + 10 * i));
      [message.items, decoded.items] = [items.map((i) => i.value), items.map((i) => i.kept)];
    }
    return { message: message as Message, decoded: decoded as Message };
  });
}

// One tick as the sim writes it: SENSOR_FRAME, FLIGHT_OUTPUT, SIM_TRUTH.
export function tickMessages(n: number): Message[] {
  return (['TickInput', 'TickOutput', 'SimTruth'] as const).map((struct, i) => {
    const row = MESSAGES.find((r) => r.payload === struct);
    return { type: row?.type, payload: { ...sample(struct, n * 3 + i).value, tick: n } } as Message;
  });
}
