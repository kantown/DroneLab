import { Link, ReplayTransport, TelemetryModel, type TickView } from '@dronelab/telemetry';
import { useCallback, useEffect, useRef, useState } from 'react';

import { MAX_FRAME_S } from './clock';
import { LogSamples, type LogRun, type LogSampleLists } from './logRun';
import type { TimelineControls } from './useTimeline';

interface Player {
  run: LogRun;
  transport: ReplayTransport;
  telemetry: TelemetryModel;
  samples: LogSamples;
}

interface Snapshot {
  player: Player;
  // From the log's start.
  timeS: number;
  // Every chunk delivered: the playhead is at the end.
  done: boolean;
  samples: LogSampleLists;
  // Of the last TickView delivered.
  lastTick: number | undefined;
}

export interface LogPlayback extends TimelineControls {
  run: LogRun;
  timeS: number;
  done: boolean;
  samples: LogSampleLists;
  // The scrubber's, in whole ticks from the log's first; the last is the log's end, which can hold
  // frames after its last tick.
  position: number;
  lastPosition: number;
  seekPosition(position: number): void;
  // What the telemetry model holds now, which the samples are drawn from.
  ticks(): TickView[];
}

// Plays a log through ReplayTransport, Link and TelemetryModel, so the views see what any link would
// deliver. The page's frames move the transport's playhead, which has no clock of its own; a new log
// plays from its start.
export function useLogPlayback(run: LogRun | null): LogPlayback | null {
  const player = useRef<Player | null>(null);
  const [snapshot, setSnapshot] = useState<Snapshot | null>(null);
  const [wantPlay, setWantPlay] = useState(true);
  const [speed, setSpeed] = useState(1);

  const publish = useCallback(() => {
    const p = player.current;
    setSnapshot(
      p && {
        player: p,
        timeS: (p.transport.timeUs - p.transport.startUs) / 1e6,
        done: p.transport.ended,
        samples: p.samples.update(p.telemetry.ticks),
        lastTick: p.telemetry.ticks.at(-1)?.tick,
      },
    );
  }, []);

  useEffect(() => {
    if (!run) return;
    const transport = new ReplayTransport(run.chunks);
    const link = new Link(transport, { log: run.model });
    const telemetry = new TelemetryModel(link);
    // What the log holds at its start: its header, and the first tick.
    transport.seek(transport.startUs);
    player.current = { run, transport, telemetry, samples: new LogSamples(run) };
    setWantPlay(true);
    publish();
    return () => {
      telemetry.close();
      link.close();
      player.current = null;
      publish();
    };
  }, [run, publish]);

  const done = snapshot?.done ?? false;
  const playing = wantPlay && snapshot !== null && !done;

  useEffect(() => {
    if (done) setWantPlay(false);
  }, [done]);

  const playingPlayer = playing ? snapshot.player : null;
  useEffect(() => {
    if (!playingPlayer) return;
    const { transport } = playingPlayer;
    transport.speed = speed;
    transport.play();
    let last: number | undefined;
    let id = 0;
    const frame = (now: number) => {
      transport.advance(last === undefined ? 0 : Math.min(Math.max((now - last) / 1000, 0), MAX_FRAME_S));
      last = now;
      publish();
      id = requestAnimationFrame(frame);
    };
    id = requestAnimationFrame(frame);
    return () => {
      cancelAnimationFrame(id);
      transport.pause();
    };
  }, [playingPlayer, speed, publish]);

  if (!snapshot) return null;
  const { transport, telemetry } = snapshot.player;
  const seekUs = (timeUs: number) => {
    transport.seek(timeUs);
    publish();
  };
  const { clock } = snapshot.player.run;
  const { lastTick } = snapshot;
  const lastPosition = Math.max(1, clock.tickSpan);
  const position = done ? lastPosition : lastTick === undefined ? 0 : Math.min(lastPosition - 1, lastTick - clock.firstTick);
  return {
    run: snapshot.player.run,
    timeS: snapshot.timeS,
    done,
    samples: snapshot.samples,
    playing,
    speed,
    setSpeed,
    togglePlay() {
      if (!done) setWantPlay(!playing);
    },
    play() {
      if (!done) setWantPlay(true);
    },
    step() {
      setWantPlay(false);
      transport.step();
      publish();
    },
    reset() {
      setWantPlay(false);
      seekUs(transport.startUs);
    },
    runToEnd() {
      seekUs(transport.endUs);
    },
    position,
    lastPosition,
    seekPosition: (to) => seekUs(to >= lastPosition ? transport.endUs : transport.startUs + clock.seekUs(clock.firstTick + to)),
    ticks: () => telemetry.ticks.slice(),
  };
}
