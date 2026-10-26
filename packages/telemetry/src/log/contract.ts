import {
  CONTRACT_HASH,
  CONTRACT_MESSAGE_TABLE,
  CONTRACT_SCHEMA,
  MESSAGES,
  MESSAGE_TYPE_FLIGHT_OUTPUT,
  MESSAGE_TYPE_LOG_START,
  MESSAGE_TYPE_SCHEMA,
  MESSAGE_TYPE_SENSOR_FRAME,
  MESSAGE_TYPE_SIM_TRUTH,
  decodeMessage,
  fnv1a32,
  messageTable,
  type Message,
  type MessageLayout,
  type MessageTable,
} from '@dronelab/protocol';

import { OWN_DESCRIPTION, camelCase, isScalar, leaves, parseDescription, type ContractDescription, type DescribedField, type Leaf } from './description';

// Every field optional, at every depth: a log under another contract may lack any of them.
export type Fields<T> = T extends Uint8Array ? T : T extends readonly (infer I)[] ? Fields<I>[] : T extends object ? { [K in keyof T]?: Fields<T[K]> } : T;

type Loose<M> = M extends unknown ? { [K in keyof M]: K extends 'type' ? M[K] : Fields<M[K]> } : never;

// A message as a log under any contract gives it: of this reader's type, with every field optional.
export type LogMessage = Loose<Message>;

export interface ContractReport {
  // Under another contract, by struct and field name, each once: this reader's fields the log
  // lacks, which are absent; the log's fields this reader does not know, which are ignored; and
  // fields whose kind changed, both ignored and absent.
  missingFields: string[];
  unknownFields: string[];
  changedFields: string[];
  // Frames skipped, by message name: of messages this reader does not know, or reads otherwise.
  unreadMessages: Record<string, number>;
  // Values this reader does not know, each making its field absent: `FlightMode.FLIGHT_MODE_ACRO`,
  // or `FlightMode.7` for one the log does not name either.
  unknownValues: Record<string, number>;
  // Flag bits dropped: `FlightFlags.FLIGHT_FLAG_ICING`, or `FlightFlags.bit 7`.
  unknownBits: Record<string, number>;
}

export type FieldDifferences = Pick<ContractReport, 'missingFields' | 'unknownFields' | 'changedFields'>;

export function emptyContractReport(): ContractReport {
  return { missingFields: [], unknownFields: [], changedFields: [], unreadMessages: {}, unknownValues: {}, unknownBits: {} };
}

// What the stream does with a message's frames: decode them, pass them up undecoded, or skip them.
export type Handling = 'read' | 'reserved' | 'unread';

export interface ContractRow {
  name: string;
  // This reader's type for the message, by name; undefined when it does not know it.
  ownType: number | undefined;
  handling: Handling;
  // A tick frame's tick, a u32.
  tickAt?: number;
}

type Read = (view: DataView, at: number) => unknown;

interface Check {
  offset: number;
  check(raw: number, report: ContractReport): void;
}

interface Row extends ContractRow {
  layout: MessageLayout;
  // Under another contract, but for the frozen messages: the generated readers read the rest.
  byName: boolean;
  payload?: Read;
  item?: Read;
  // Of the payload: no item struct holds an enum or flag set.
  checks: Check[];
}

// LOG_START and SCHEMA never change, so they check and decode before any description has come.
const FROZEN = [MESSAGE_TYPE_LOG_START, MESSAGE_TYPE_SCHEMA].map((type) => CONTRACT_MESSAGE_TABLE.get(type)!);
const TICK_MESSAGES = new Set<number>([MESSAGE_TYPE_SENSOR_FRAME, MESSAGE_TYPE_FLIGHT_OUTPUT, MESSAGE_TYPE_SIM_TRUTH]);
const OWN_ROWS = new Map(MESSAGES.map((row) => [row.name, row]));
const own = OWN_DESCRIPTION;

const count = (counts: Record<string, number>, key: string) => {
  counts[key] = (counts[key] ?? 0) + 1;
};

// This reader's contract against a log's: structs by name, fields by name, enum values and flag
// bits by name.
class Pairing {
  private readonly readers = new Map<string, Read>();
  private readonly maps = new Map<string, (raw: number) => number | undefined>();

  constructor(private readonly log: ContractDescription) {}

  // The log's field of this reader's `field` in `struct`, when it reads as this reader's: the same
  // kind, holding the same set.
  field(struct: string, [name, kind, , holds]: DescribedField): DescribedField | undefined {
    const theirs = this.log.structs[struct]?.fields.find(([other]) => other === name);
    if (theirs === undefined || theirs[1] !== kind || theirs[3] !== holds) return undefined;
    if (holds !== undefined && (own.enums[holds] !== undefined ? this.log.enums[holds] : this.log.flagSets[holds]) === undefined) return undefined;
    return theirs;
  }

  differences(): FieldDifferences {
    const out: FieldDifferences = { missingFields: [], unknownFields: [], changedFields: [] };
    for (const [struct, mine] of Object.entries(own.structs)) {
      const theirs = this.log.structs[struct];
      if (theirs === undefined) continue;
      for (const field of mine.fields) {
        if (!theirs.fields.some(([name]) => name === field[0])) out.missingFields.push(`${struct}.${field[0]}`);
        else if (this.field(struct, field) === undefined) out.changedFields.push(`${struct}.${field[0]}`);
      }
      for (const [name] of theirs.fields) if (!mine.fields.some(([field]) => field === name)) out.unknownFields.push(`${struct}.${name}`);
    }
    return out;
  }

  // This reader's struct, of the fields the log has, from the log's bytes.
  reader(struct: string): Read {
    const cached = this.readers.get(struct);
    if (cached) return cached;
    const parts: { key: string; offset: number; read: Read }[] = [];
    for (const field of own.structs[struct]!.fields) {
      const theirs = this.field(struct, field);
      if (theirs !== undefined) parts.push({ key: camelCase(field[0]), offset: theirs[2], read: this.scalar(field) ?? this.reader(field[1]) });
    }
    const read: Read = (view, at) => {
      const out: Record<string, unknown> = {};
      for (const part of parts) {
        const value = part.read(view, at + part.offset);
        if (value !== undefined) out[part.key] = value;
      }
      return out;
    };
    this.readers.set(struct, read);
    return read;
  }

  // The scalars of this reader's struct the log has, at their offsets in the log.
  leaves(struct: string, prefix = '', base = 0): Leaf[] {
    return own.structs[struct]!.fields.flatMap((field): Leaf[] => {
      const theirs = this.field(struct, field);
      if (theirs === undefined) return [];
      const [name, kind, , holds] = field;
      const path = prefix + name;
      const offset = base + theirs[2];
      if (!isScalar(kind)) return this.leaves(kind, `${path}.`, offset);
      if (holds === undefined) return [{ path, kind, offset }];
      const set = own.flagSets[holds];
      const known = this.log.flagSets[holds];
      const flags = set && Object.entries(set).flatMap(([flag, bit]) => (known![flag] === undefined ? [] : [{ name: flag, mask: 2 ** bit }]));
      return [{ path, kind, offset, map: this.values(holds), ...(flags && { flags }) }];
    });
  }

  // The checks for values and bits this reader does not know, of the enum and flag fields it reads.
  checks(struct: string, base = 0): Check[] {
    return own.structs[struct]!.fields.flatMap((field): Check[] => {
      const theirs = this.field(struct, field);
      if (theirs === undefined) return [];
      const [, kind, , holds] = field;
      if (!isScalar(kind)) return this.checks(kind, base + theirs[2]);
      return holds === undefined ? [] : [{ offset: base + theirs[2], check: this.check(holds) }];
    });
  }

  private scalar([, kind, , holds]: DescribedField): Read | undefined {
    if (kind === 'f32') return (view, at) => view.getFloat32(at, true);
    if (kind === 'i32') return (view, at) => view.getInt32(at, true);
    if (kind !== 'u32') return undefined;
    if (holds === undefined) return (view, at) => view.getUint32(at, true);
    const map = this.values(holds);
    return (view, at) => map(view.getUint32(at, true));
  }

  // The log's value as this reader numbers it: undefined for an enum value it does not know, and
  // without the flag bits it does not know.
  private values(set: string): (raw: number) => number | undefined {
    let map = this.maps.get(set);
    if (map) return map;
    const mine = own.enums[set];
    if (mine !== undefined) {
      const values = new Map(Object.entries(this.log.enums[set]!).flatMap(([name, value]) => (mine[name] === undefined ? [] : [[value, mine[name]] as const])));
      map = (raw) => values.get(raw);
    } else {
      const bits = own.flagSets[set]!;
      const pairs = Object.entries(this.log.flagSets[set]!).flatMap(([name, bit]) => (bits[name] === undefined ? [] : [[2 ** bit, 2 ** bits[name]] as const]));
      map = (raw) => pairs.reduce((out, [theirs, mask]) => (raw & theirs ? out | mask : out), 0) >>> 0;
    }
    this.maps.set(set, map);
    return map;
  }

  private check(set: string): Check['check'] {
    const named = (values: Record<string, number>) => new Map(Object.entries(values).map(([name, value]) => [value, name]));
    if (own.enums[set] !== undefined) {
      const names = named(this.log.enums[set]!);
      const map = this.values(set);
      return (raw, report) => {
        if (map(raw) === undefined) count(report.unknownValues, `${set}.${names.get(raw) ?? raw}`);
      };
    }
    const names = named(this.log.flagSets[set]!);
    const known = [...names].reduce((mask, [bit, name]) => (own.flagSets[set]![name] === undefined ? mask : mask | (2 ** bit)), 0);
    return (raw, report) => {
      for (let unknown = raw & ~known, bit = 0; unknown !== 0; unknown >>>= 1, bit++) {
        if (unknown & 1) count(report.unknownBits, `${set}.${names.get(bit) ?? `bit ${bit}`}`);
      }
    };
  }
}

// The message layer's table of a log: its own messages, but for the frozen ones.
function layouts(description: ContractDescription): MessageLayout[] {
  const rows = Object.entries(description.messages).flatMap(([name, message]): MessageLayout[] =>
    FROZEN.some((row) => row.type === message.id || row.name === name)
      ? []
      : [
          {
            type: message.id,
            name,
            payload: message.payload ?? null,
            size: message.size ?? 0,
            item: message.item ?? null,
            itemSize: message.itemSize ?? 0,
            maxItems: message.maxItems ?? 0,
            reserved: message.reserved === true,
          },
        ],
  );
  return [...FROZEN, ...rows];
}

// The contract a log was written under, from the description its header carries. Under this
// reader's own contract the generated table and readers read it; under another, the log's table and
// the decoders by name.
export class LogContract {
  static readonly OWN = new LogContract(CONTRACT_SCHEMA);

  readonly hash: number;
  // Of the description's bytes.
  readonly byteLength: number;
  readonly own: boolean;
  readonly description: ContractDescription;
  readonly table: MessageTable;
  // Whether this reader reads the log's SENSOR_FRAMEs.
  readonly readsInputs: boolean;
  private readonly fieldDifferences: FieldDifferences;
  private readonly rows = new Map<number, Row>();
  private readonly pairing: Pairing;

  // Throws for a description it cannot read.
  constructor(readonly text: string) {
    const bytes = new TextEncoder().encode(text);
    this.hash = fnv1a32(bytes);
    this.byteLength = bytes.length;
    this.own = this.hash === CONTRACT_HASH;
    this.description = this.own ? OWN_DESCRIPTION : parseDescription(text);
    const rows = this.own ? MESSAGES : layouts(this.description);
    this.table = messageTable(rows);
    this.pairing = new Pairing(this.description);
    this.fieldDifferences = this.own ? { missingFields: [], unknownFields: [], changedFields: [] } : this.pairing.differences();
    for (const layout of rows) this.rows.set(layout.type, this.build(layout));
    this.readsInputs = [...this.rows.values()].some((row) => row.ownType === MESSAGE_TYPE_SENSOR_FRAME && row.handling === 'read');
  }

  differences(): FieldDifferences {
    const { missingFields, unknownFields, changedFields } = this.fieldDifferences;
    return { missingFields: [...missingFields], unknownFields: [...unknownFields], changedFields: [...changedFields] };
  }

  // A type the table has.
  row(type: number): ContractRow | undefined {
    return this.rows.get(type);
  }

  // A frame of a message this reader reads, of the length the message layer checked.
  decode(type: number, payload: Uint8Array): LogMessage {
    const row = this.rows.get(type)!;
    if (!row.byName) return decodeMessage(type, payload);
    const view = new DataView(payload.buffer, payload.byteOffset, payload.byteLength);
    const { size, itemSize } = row.layout;
    const message: Record<string, unknown> = { type: row.ownType };
    if (row.payload) message.payload = row.payload(view, 0);
    if (row.item) message.items = Array.from({ length: (payload.length - size) / itemSize }, (_, i) => row.item!(view, size + i * itemSize));
    return message as LogMessage;
  }

  // Counts the enum values and flag bits in a frame this reader reads that it does not know.
  audit(type: number, payload: Uint8Array, report: ContractReport): void {
    const row = this.rows.get(type)!;
    if (row.checks.length === 0) return;
    const view = new DataView(payload.buffer, payload.byteOffset, payload.byteLength);
    for (const { offset, check } of row.checks) check(view.getUint32(offset, true), report);
  }

  // The scalars of this reader's `struct` that the log has, where the log has them.
  leaves(struct: string, prefix = ''): Leaf[] {
    return this.own ? leaves(own, struct, prefix) : this.pairing.leaves(struct, prefix);
  }

  private build(layout: MessageLayout): Row {
    const mine = OWN_ROWS.get(layout.name);
    const row: Row = { name: layout.name, ownType: mine?.type, handling: 'unread', layout, byName: false, checks: [] };
    if (mine === undefined) return row;
    if (mine.reserved || layout.reserved) return { ...row, handling: 'reserved' };
    if (mine.payload !== layout.payload || mine.item !== layout.item) return row;
    if (TICK_MESSAGES.has(mine.type)) {
      const tick = this.pairing.field(mine.payload!, own.structs[mine.payload!]!.fields.find(([name]) => name === 'tick')!);
      if (tick === undefined) return row;
      row.tickAt = tick[2];
    }
    row.handling = 'read';
    if (this.own || FROZEN.includes(mine)) return row;
    row.byName = true;
    if (mine.payload !== null) {
      row.payload = this.pairing.reader(mine.payload);
      row.checks = this.pairing.checks(mine.payload);
    }
    if (mine.item !== null) row.item = this.pairing.reader(mine.item);
    return row;
  }
}
