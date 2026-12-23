import { CORE_PLATFORM_NATIVE, CORE_PLATFORM_STM32, CORE_PLATFORM_UNKNOWN, CORE_PLATFORM_WASM, type CorePlatform, type FlightCore, type LogSource } from '@dronelab/flight-wasm';
import type { QuadLogInput, QuadRecording, QuadScenario } from '@dronelab/scenarios';

import { recordingFileHash } from './logFile';
import { SIM_ID } from './simId';
import type { LiveQuadSim } from './useQuadSim';

// A board's core runs the sim in the loop, and its log says so: LOG_SOURCE_HIL.
export type RunCore = Pick<FlightCore, 'coreId' | 'sourceId' | 'platform'> & { source?: LogSource };

const PLATFORMS = [CORE_PLATFORM_NATIVE, CORE_PLATFORM_WASM, CORE_PLATFORM_STM32] as const;
const corePlatform = (platform: number): CorePlatform => PLATFORMS.find((known) => known === platform) ?? CORE_PLATFORM_UNKNOWN;

// A replay's log is its recording's, the session the hash of the file it was read from, until an event
// is added: that flies another run, logged as a live one. The live run's names the core that runs it.
export function runLogInput(
  scenario: QuadScenario,
  live: Pick<LiveQuadSim, 'events' | 'samples'>,
  recording: QuadRecording | null,
  core: RunCore | null | undefined,
): QuadLogInput | undefined {
  if (recording && live.events.length <= recording.events.length) {
    const recordingHash = recordingFileHash(recording);
    return recordingHash === undefined ? undefined : { ...recording, fromRecording: true, recordingHash };
  }
  if (!core) return undefined;
  const { coreId, sourceId, platform, source } = core;
  return { scenario, events: live.events, samples: live.samples, coreId, sourceId, platform: corePlatform(platform), simId: SIM_ID, ...(source !== undefined && { source }) };
}
