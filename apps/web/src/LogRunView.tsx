import { CORE_PLATFORM_NATIVE, CORE_PLATFORM_STM32, CORE_PLATFORM_WASM, LOG_SOURCE_FLIGHT, LOG_SOURCE_HIL, LOG_SOURCE_SIM } from '@dronelab/flight-wasm';
import type { QuadParams } from '@dronelab/physics';
import type { Tracks } from '@dronelab/telemetry';
import { idealImuParams } from '@dronelab/sim-sensors';
import { lazy, Suspense, useMemo, useState } from 'react';

import type { LogRun } from './logRun';
import { QuadCharts, type ChartCompare } from './QuadCharts';
import { Tabs } from './Tabs';
import type { LogPlayback } from './useLogPlayback';
import { ViewBoundary } from './ViewBoundary';

const QuadView = lazy(() => import('./QuadView').then((module) => ({ default: module.QuadView })));
const MapView = lazy(() => import('./MapView').then((module) => ({ default: module.MapView })));

type View = 'map' | '3d';

const PLATFORMS: Record<number, string> = { [CORE_PLATFORM_NATIVE]: 'native', [CORE_PLATFORM_WASM]: 'WASM', [CORE_PLATFORM_STM32]: 'STM32' };
const SOURCES: Record<number, string> = { [LOG_SOURCE_SIM]: 'the sim', [LOG_SOURCE_HIL]: 'hardware in the loop', [LOG_SOURCE_FLIGHT]: 'a flight' };

export const hex32 = (id: number) => id.toString(16).padStart(8, '0');

// What the header says of the run, beside the views as a live run's controls are.
function LogFacts({ run }: { run: LogRun }) {
  const { start } = run.model;
  const id = (value: number) => (value === 0 ? 'unknown' : hex32(value));
  const facts: [string, string][] = [
    ['File', run.fileName],
    ['From', SOURCES[start.source] ?? `source ${start.source}`],
    ['Core', `${id(start.coreId)} on ${PLATFORMS[start.platform] ?? 'an unknown platform'}`],
    ['Core sources', id(start.sourceId)],
    ['Session', hex32(start.sessionId)],
    ['Scenario', start.scenarioHash === 0 ? 'none' : hex32(start.scenarioHash)],
    ['Length', `${run.durationS.toFixed(3)} s, ${run.model.tickCount} ticks of ${Number((run.controlDtS * 1000).toFixed(3))} ms`],
    ['Truth', run.truth ? 'yes' : 'none: the views show the estimate'],
  ];
  return (
    <aside className="card controls log-facts" aria-label="Log">
      <h3>Log</h3>
      <dl>
        {facts.map(([term, value]) => (
          <div key={term}>
            <dt>{term}</dt>
            <dd>{value}</dd>
          </div>
        ))}
      </dl>
    </aside>
  );
}

export interface LogRunViewProps {
  playback: LogPlayback;
  // For the 3D model's size: a log does not hold the vehicle.
  vehicle: QuadParams;
  hoverS: number | null;
  onHover(tS: number | null): void;
  compare?: ChartCompare;
  mapCompare?: { tracks: Tracks; name: string };
}

// A log's run as the live run is shown, its views and charts drawn from the playback's TickViews.
export function LogRunView({ playback, vehicle, hoverS, onHover, compare, mapCompare }: LogRunViewProps) {
  const { run, samples } = playback;
  const { origin, initial, target, mission, events, controlDtS, clock } = run;
  const [view, setView] = useState<View | null>(null);
  const lacks = useMemo(() => ({ truth: !run.truth, imuParams: true }), [run.truth]);
  const place = useMemo(() => origin && { origin, startAltitudeM: -initial.positionM.z, mission }, [origin, initial, mission]);
  const navigation = useMemo(() => origin && { events, origin, target, mission, clock }, [events, origin, target, mission, clock]);
  const log = useMemo(() => ({ clock, ...(run.releaseTick !== undefined && { releaseTick: run.releaseTick }) }), [clock, run.releaseTick]);

  return (
    <div className="run">
      <div className="workspace">
        <section className="card views" aria-label="Views">
          <Tabs<View>
            label="Views"
            tabs={[
              {
                id: 'map',
                label: 'Map',
                keep: true,
                panel: origin ? (
                  <ViewBoundary name="map" retry={samples.scene}>
                    <Suspense fallback={<p className="subtitle">Loading the map…</p>}>
                      <MapView
                        samples={samples.scene}
                        events={events}
                        hoverS={hoverS}
                        controlDtS={controlDtS}
                        origin={origin}
                        initial={initial}
                        target={target}
                        mission={mission}
                        track={run.truth ? 'truth' : 'estimate'}
                        tools={false}
                        clock={clock}
                        compare={mapCompare}
                      />
                    </Suspense>
                  </ViewBoundary>
                ) : (
                  <div className="no-map">
                    <p className="subtitle">This log has no location, so there is no map: its header sets no origin.</p>
                  </div>
                ),
              },
              {
                id: '3d',
                label: '3D',
                keep: true,
                panel: (
                  <ViewBoundary name="3D view" retry={samples.scene}>
                    <Suspense fallback={<p className="subtitle">Loading the 3D view…</p>}>
                      <QuadView samples={samples.scene} hoverS={hoverS} controlDtS={controlDtS} vehicle={vehicle} initial={initial} navigation={navigation} />
                    </Suspense>
                  </ViewBoundary>
                ),
              },
            ]}
            selected={view ?? (origin ? 'map' : '3d')}
            onSelect={setView}
          />
        </section>
        <LogFacts run={run} />
      </div>
      <section className="card charts">
        <QuadCharts
          samples={samples.chart}
          events={events}
          imu={idealImuParams}
          place={place}
          durationS={run.durationS}
          controlDtS={controlDtS}
          lacks={lacks}
          log={log}
          compare={compare}
          hoverS={hoverS}
          onHover={onHover}
        />
      </section>
    </div>
  );
}
