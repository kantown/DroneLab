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
}

export interface LogPlayback extends TimelineControls {
  run: LogRun;
  timeS: number;
  done: boolean;
  samples: LogSampleLists;
  seek(timeS: number): void;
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
      setWantPlay(true);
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
      setWantPlay(false);
      seekUs(transport.endUs);
    },
    seek: (timeS) => seekUs(transport.startUs + timeS * 1e6),
    ticks: () => telemetry.ticks.slice(),
  };
}
