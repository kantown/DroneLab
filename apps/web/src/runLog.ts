import { CORE_PLATFORM_NATIVE, CORE_PLATFORM_STM32, CORE_PLATFORM_UNKNOWN, CORE_PLATFORM_WASM, type CorePlatform, type FlightCore } from '@dronelab/flight-wasm';
import type { QuadLogInput, QuadRecording, QuadScenario } from '@dronelab/scenarios';

import { recordingFileHash } from './logFile';
import { SIM_ID } from './simId';
import type { LiveQuadSim } from './useQuadSim';

export type RunCore = Pick<FlightCore, 'coreId' | 'sourceId' | 'platform'>;

const PLATFORMS = [CORE_PLATFORM_NATIVE, CORE_PLATFORM_WASM, CORE_PLATFORM_STM32] as const;
const corePlatform = (platform: number): CorePlatform => PLATFORMS.find((known) => known === platform) ?? CORE_PLATFORM_UNKNOWN;

// A replay's log is its recording's, the session the hash of the file it was read from; the live
// run's names the core that runs it.
export function runLogInput(
  scenario: QuadScenario,
  live: Pick<LiveQuadSim, 'events' | 'samples'>,
  recording: QuadRecording | null,
  core: RunCore | null | undefined,
): QuadLogInput | undefined {
  if (recording) {
    const recordingHash = recordingFileHash(recording);
    return recordingHash === undefined ? undefined : { ...recording, fromRecording: true, recordingHash };
  }
  return core ? { scenario, events: live.events, samples: live.samples, coreId: core.coreId, sourceId: core.sourceId, platform: corePlatform(core.platform), simId: SIM_ID } : undefined;
}
