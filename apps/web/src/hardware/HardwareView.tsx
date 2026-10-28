import {
  DEVICE_CAPABILITY_BUTTON,
  DEVICE_CAPABILITY_HIL,
  DEVICE_CAPABILITY_I2C_SCAN,
  DEVICE_CAPABILITY_IMU,
  DEVICE_CAPABILITY_LED,
  DEVICE_CAPABILITY_SERVO,
  DIAG_FLAG_BUTTON_DOWN,
  DIAG_FLAG_HEARTBEAT_FRESH,
  DIAG_FLAG_IMU_ANSWERING,
  DIAG_FLAG_LED_ON,
  HIL_FLAG_HEARTBEAT_FRESH,
  HIL_FLAG_SEQUENCE_GAP,
  HIL_STATE_LOCKSTEP,
  HIL_STATE_REAL_TIME,
  IMU_SAMPLE_FLAG_READ_FAILED,
  IMU_SAMPLE_FLAG_SATURATED,
  LED_MODE_BLINK,
  LED_MODE_OFF,
  LED_MODE_ON,
  type LedMode,
} from '@dronelab/flight-wasm';
import { LINK_LOST_MS, type DeviceClock, type DeviceSession, type LinkState, type TimedImuSample } from '@dronelab/telemetry';
import { memo, useMemo, useState, type ReactNode } from 'react';

import { disarmedBy } from '../hil';
import { downloadBytes, logFileName } from '../recordingFile';
import { TimeChartView, useWidth, type Marker, type TimeSeries } from '../TimeChart';
import {
  accelG,
  AXES,
  boardName,
  clampPulse,
  DISARM_REASONS,
  formatDegS,
  formatG,
  gyroDegS,
  hexByte,
  mcuName,
  PULSE_CENTRE_US,
  PULSE_MAX_US,
  PULSE_MIN_US,
  RESET_CAUSES,
  scannedAddresses,
} from './readouts';
import { useSessionView, type Device, type Schedule } from './useDevice';
import './hardware.css';

const hex32 = (value: number) => value.toString(16).padStart(8, '0');
const idOf = (value: number | undefined) => (value === undefined || value === 0 ? 'unknown' : hex32(value));
const count = (value: number | undefined) => (value === undefined ? '—' : String(value));
const us = (ns: number) => `${(ns / 1000).toFixed(1)} µs`;

const LINK_STATES: Record<LinkState, string> = {
  waiting: 'waiting for the board',
  live: 'live',
  lost: `lost: no frame for ${LINK_LOST_MS / 1000} s or more`,
  closed: 'closed',
};

const CAPABILITIES: readonly [number, string][] = [
  [DEVICE_CAPABILITY_LED, 'LED'],
  [DEVICE_CAPABILITY_BUTTON, 'Button'],
  [DEVICE_CAPABILITY_SERVO, 'Servo PWM'],
  [DEVICE_CAPABILITY_IMU, 'IMU'],
  [DEVICE_CAPABILITY_I2C_SCAN, 'I²C scan'],
];

// The HIL firmware drives no PWM and reads no IMU (MUST 8): what it lacks is by design, not missing.
const HIL_CAPABILITIES: readonly [number, string][] = [
  [DEVICE_CAPABILITY_BUTTON, 'Button'],
  [DEVICE_CAPABILITY_HIL, 'HIL'],
];

const LED_MODES: readonly [LedMode, string][] = [
  [LED_MODE_OFF, 'Off'],
  [LED_MODE_ON, 'On'],
  [LED_MODE_BLINK, 'Blink'],
];

const IMU_RATES_HZ = [0, 50, 100, 250, 500];
const MPU6050 = 0x68;
const WHO_AM_I_NONE = 0xffffffff;
const PULSE_STEP_US = 10;
// The firmware's, m6.md Decisions, Safety.
const HEARTBEAT_TIMEOUT_MS = 500;
const CHART_S = 5;
const NO_MARKERS: readonly Marker[] = [];

// Its axes and temperature are 0, not a reading: shown as a dash, and a gap in the chart.
const readFailed = (sample: TimedImuSample['sample']) => ((sample.flags ?? 0) & IMU_SAMPLE_FLAG_READ_FAILED) !== 0;

export interface HardwareViewProps {
  device: Device;
  // Batches the session's changes into renders; a test renders each at once.
  schedule?: Schedule;
}

// Memoised: the sim around it renders every frame while it plays.
export const HardwareView = memo(function HardwareView({ device, schedule }: HardwareViewProps) {
  if (device.unavailable !== undefined) {
    return <Empty title="This browser cannot reach a board" text={device.unavailable} />;
  }
  if (!device.session) {
    return <Empty title="No board connected" text="Connect opens the port picker: pick the board's ST-Link port. Connecting never arms the board." error={device.error} />;
  }
  return <BoardView key={device.connection} session={device.session} clock={device.clock} schedule={schedule} error={device.error} />;
});

function Empty({ title, text, error }: { title: string; text: string; error?: string }) {
  return (
    <section className="card hardware-empty">
      <h2>{title}</h2>
      <p className="subtitle">{text}</p>
      {error && <p className="hardware-note">{error}</p>}
    </section>
  );
}

function Facts({ title, facts, className = '', children }: { title: string; facts: readonly [string, ReactNode][]; className?: string; children?: ReactNode }) {
  return (
    <section className={`card hardware-card log-facts ${className}`} aria-label={title}>
      <h3>{title}</h3>
      <dl>
        {facts.map(([term, value]) => (
          <div key={term}>
            <dt>{term}</dt>
            <dd>{value}</dd>
          </div>
        ))}
      </dl>
      {children}
    </section>
  );
}

interface CardProps {
  session: DeviceSession;
  // Why the board's controls are off; undefined while they are on.
  blocked: string | undefined;
}

function BoardView({ session, clock, schedule, error }: { session: DeviceSession; clock: DeviceClock; schedule?: Schedule; error?: string }) {
  const view = useSessionView(session, clock, schedule);
  const link = session.linkState;
  const blocked = link === 'closed' ? 'the port is closed' : (session.readOnly ?? (link === 'lost' ? 'the link is lost' : undefined));
  const { info, header } = session;
  const hil = session.firmware === 'hil';
  // Both firmwares report the loop and the link under the same names.
  const status = session.status ?? session.hilStatus;
  const report = session.report;
  const lastRestart = session.restarts.at(-1);
  const nominalNs = info?.loopRateHz ? 1e9 / info.loopRateHz : undefined;
  const heard = session.status ? (session.status.flags ?? 0) & DIAG_FLAG_HEARTBEAT_FRESH : (session.hilStatus?.flags ?? 0) & HIL_FLAG_HEARTBEAT_FRESH;
  const capabilities = info?.capabilities;

  return (
    <div className="hardware">
      <header className="run-head hardware-head">
        <div>
          <h2>{boardName(info?.board)}</h2>
          <p className="subtitle">
            The link is {LINK_STATES[link]}.{link === 'closed' && ' Connect again to go on; the session can still be saved.'}
          </p>
        </div>
        <SaveSession session={session} />
      </header>
      {session.contract === 'mismatch' && (
        <p className="hardware-note" role="status">
          Read-only: {session.readOnly}. Only STOP ALL is sent to it.
        </p>
      )}
      {error && <p className="hardware-note">{error}</p>}

      <div className="hardware-cards">
        <Facts
          title="Device"
          className="hardware-device"
          facts={[
            ['MCU', info?.mcuIdCode === undefined ? '—' : mcuName(info.mcuIdCode)],
            ['Unique id', info ? [info.uniqueId0, info.uniqueId1, info.uniqueId2].map((word) => hex32(word ?? 0)).join(' ') : '—'],
            ['Clock', info?.clockHz ? `${info.clockHz / 1e6} MHz` : '—'],
            ['Flash', info?.flashSizeKb ? `${info.flashSizeKb} KB` : '—'],
            ['Firmware', idOf(info?.firmwareId)],
            ['Core', idOf(header?.coreId)],
            ['Contract', session.contract === 'match' ? 'matches this page' : session.contract === 'mismatch' ? 'another one: read-only' : 'not known yet'],
            ['Reset cause', info?.resetCause === undefined ? '—' : `${RESET_CAUSES[info.resetCause] ?? info.resetCause}, boot ${count(info.bootCount)}`],
            ['Baud rate', count(info?.baudRate)],
          ]}
        >
          {capabilities !== undefined && (
            <ul className="capabilities" aria-label="Capabilities">
              {(hil ? HIL_CAPABILITIES : CAPABILITIES).map(([bit, label]) => {
                const has = (capabilities & bit) !== 0;
                return (
                  <li key={label} className={has ? 'has' : 'lacks'}>
                    <span aria-hidden="true">{has ? '✓' : '✗'}</span> {label}
                    {!has && ': missing'}
                  </li>
                );
              })}
              <li className="has">Control loop: {count(info?.loopRateHz)} Hz</li>
            </ul>
          )}
        </Facts>

        <Facts
          title="Link"
          className="hardware-link"
          facts={[
            ['State', LINK_STATES[link]],
            ['Last frame', view.lastFrameAgeMs === undefined ? 'none yet' : `${Math.round(view.lastFrameAgeMs)} ms ago`],
            ['Heartbeat', status ? (heard ? 'heard by the board' : 'not heard by the board') : '—'],
            ['Frames', view.rates ? `${view.rates.inHz.toFixed(0)}/s in, ${view.rates.outHz.toFixed(0)}/s out` : `${session.framesReceived} in, ${session.framesSent} out`],
            ['Host saw', `${report.badCrc} bad CRC, ${report.lostFrames} lost, ${report.skippedBytes} bytes skipped`],
            ['Board saw', status ? `${count(status.badCrc)} bad CRC, ${count(status.sequenceGaps)} gaps, ${count(status.uartOverruns)} overruns, ${count(status.framesDropped)} dropped` : '—'],
            ['Restarts', lastRestart ? `${session.restarts.length}, the last by ${lastRestart.resetCause === undefined ? 'an unknown cause' : (RESET_CAUSES[lastRestart.resetCause] ?? lastRestart.resetCause)}` : 'none'],
          ]}
        />

        <Facts
          title="Loop"
          className="hardware-loop"
          facts={[
            ['Rate', status?.periodMeanNs ? `${(1e9 / status.periodMeanNs).toFixed(1)} Hz${info?.loopRateHz ? ` of ${info.loopRateHz} Hz` : ''}` : '—'],
            ['Period', status?.periodMinNs !== undefined && status.periodMaxNs !== undefined ? `${us(status.periodMinNs)} to ${us(status.periodMaxNs)}` : '—'],
            [
              'Jitter',
              nominalNs !== undefined && status?.periodMinNs !== undefined && status.periodMaxNs !== undefined
                ? `±${us(Math.max(Math.abs(status.periodMaxNs - nominalNs), Math.abs(status.periodMinNs - nominalNs)))}`
                : '—',
            ],
            ['Busy', nominalNs !== undefined && status?.busyMaxNs !== undefined ? `${((status.busyMaxNs / nominalNs) * 100).toFixed(1)} % at most` : '—'],
            ['Overruns', count(status?.overruns)],
            ['Uptime', status?.uptimeMs !== undefined ? `${(status.uptimeMs / 1000).toFixed(1)} s, ${count(status.loopSteps)} steps` : '—'],
          ]}
        />

        {hil ? (
          <HilCard session={session} />
        ) : (
          <>
            {/* A board that restarts boots disarmed with its LED blinking, so what the controls last sent no longer holds. */}
            <ServoCard key={`servo-${session.restarts.length}`} session={session} blocked={blocked} />
            <GpioCard key={`gpio-${session.restarts.length}`} session={session} blocked={blocked} />
            <ImuCard session={session} blocked={blocked} />
          </>
        )}
      </div>
    </div>
  );
}

// The flight-core on the board, from HIL_STATUS (docs/milestones/m7.md, Web). Arm HIL is in the
// Simulation view, with the run it is for.
function HilCard({ session }: { session: DeviceSession }) {
  const status = session.hilStatus;
  const state = status?.state;
  const { computeMinNs: min, computeMeanNs: mean, computeMaxNs: max } = status ?? {};
  return (
    <Facts
      title="HIL"
      className="hardware-hil"
      facts={[
        [
          'State',
          status === undefined
            ? '—'
            : state === HIL_STATE_LOCKSTEP
              ? 'armed, lockstep'
              : state === HIL_STATE_REAL_TIME
                ? 'armed, real-time'
                : `disarmed, ${disarmedBy(status.disarmReason)}`,
        ],
        ['Sequence', status ? ((status.flags ?? 0) & HIL_FLAG_SEQUENCE_GAP ? 'a gap, refused until a RESET in sequence' : 'in order') : '—'],
        ['Updates', status ? `${count(status.updates)}, the last tick ${count(status.lastTick)}` : '—'],
        ['flight_update', status?.updates && min !== undefined && mean !== undefined && max !== undefined ? `${us(min)} to ${us(max)}, ${us(mean)} mean` : '—'],
        [
          'Real-time',
          state === HIL_STATE_REAL_TIME
            ? `${count(status?.staleTicks)} stale ticks, ${count(status?.skippedInputs)} skipped inputs, input age ${count(status?.inputAgeMeanUs)} µs mean, ${count(status?.inputAgeMaxUs)} µs longest`
            : '—',
        ],
        ['Button', `${count(status?.buttonPresses)} presses`],
      ]}
    />
  );
}

function SaveSession({ session }: { session: DeviceSession }) {
  // What sessions() would return, without copying their bytes on every render.
  const current = session.header !== undefined;
  const previous = session.restarts.length > 0;
  const save = (which: 'current' | 'previous') => {
    const saved = session.sessions();
    const file = which === 'previous' ? saved[0] : saved.at(-1);
    if (!file) return;
    const board = boardName(session.info?.board);
    downloadBytes(file.bytes, logFileName(which === 'previous' ? `${board} previous` : board, new Date()));
  };
  return (
    <div className="hardware-actions">
      <button type="button" disabled={!current} onClick={() => save('current')}>
        Save session
      </button>
      {previous && (
        <button type="button" onClick={() => save('previous')}>
          Save previous session
        </button>
      )}
    </div>
  );
}

function ServoCard({ session, blocked }: CardProps) {
  // From the pulse the board holds, when the card mounts again on a board already set.
  const [pulse, setPulse] = useState(() => (session.armed && session.status?.servoPulseUs ? clampPulse(session.status.servoPulseUs) : PULSE_CENTRE_US));
  const armed = session.armed;
  const off = blocked ?? (armed ? undefined : 'disarmed');
  const set = (pulseUs: number) => {
    const clamped = clampPulse(pulseUs);
    setPulse(clamped);
    session.servo(clamped);
  };
  const outputUs = session.status?.servoPulseUs;
  const reason = session.status?.disarmReason;

  return (
    <section className="card hardware-card hardware-servo" aria-label="Servo">
      <h3>Servo</h3>
      <p className={`bench-state${armed ? ' armed' : ''}`}>{armed ? 'BENCH: armed' : `DISARMED${reason === undefined ? '' : `, ${DISARM_REASONS[reason] ?? `reason ${reason}`}`}`}</p>
      <div className="hardware-actions">
        <button type="button" disabled={blocked !== undefined || armed} onClick={() => session.arm()}>
          Arm (bench)
        </button>
        <button type="button" disabled={session.linkState === 'closed' || !armed} onClick={() => session.disarm()}>
          Disarm
        </button>
      </div>
      <label className="pulse">
        <span>Pulse</span>
        <input
          type="range"
          min={PULSE_MIN_US}
          max={PULSE_MAX_US}
          step={PULSE_STEP_US}
          value={pulse}
          disabled={off !== undefined}
          aria-valuetext={`${pulse} µs`}
          onChange={(e) => set(Number(e.target.value))}
        />
        <output>{pulse} µs</output>
      </label>
      <div className="hardware-actions">
        <button type="button" disabled={off !== undefined} onClick={() => set(PULSE_CENTRE_US)}>
          Centre
        </button>
      </div>
      <p className="tool-hint">
        {blocked !== undefined
          ? `The page's control is off: ${blocked}.${armed ? ` The board disarms itself once it has heard no heartbeat for ${HEARTBEAT_TIMEOUT_MS} ms.` : ''}`
          : armed
            ? `Output: ${outputUs ? `${outputUs} µs` : 'off until a pulse is set'}.`
            : 'The servo is off while the bench is disarmed: arm it to move the servo.'}
      </p>
    </section>
  );
}

function GpioCard({ session, blocked }: CardProps) {
  // The mode last sent: the status says only whether the LED is lit.
  const [led, setLed] = useState<LedMode>();
  const flags = session.status?.flags ?? 0;
  const status = session.status;

  return (
    <Facts
      title="GPIO"
      className="hardware-gpio"
      facts={[
        ['LED (LD2)', status ? (flags & DIAG_FLAG_LED_ON ? 'lit' : 'dark') : '—'],
        ['Button (B1)', status ? `${flags & DIAG_FLAG_BUTTON_DOWN ? 'held' : 'released'}, ${count(status.buttonPresses)} presses` : '—'],
      ]}
    >
      <div className="segmented" role="group" aria-label="LED">
        {LED_MODES.map(([mode, label]) => (
          <button key={mode} type="button" aria-pressed={led === mode} disabled={blocked !== undefined} onClick={() => session.led(mode) && setLed(mode)}>
            {label}
          </button>
        ))}
      </div>
      <p className="tool-hint">B1 disarms the bench, as a kill switch.</p>
    </Facts>
  );
}

function ImuCard({ session, blocked }: CardProps) {
  const samples = session.imu();
  const last = samples.at(-1)?.sample;
  const status = session.status;
  const scan = session.scanResult;
  const found = scan && scannedAddresses([scan.answered0 ?? 0, scan.answered1 ?? 0, scan.answered2 ?? 0, scan.answered3 ?? 0]);
  const read = last && !readFailed(last) ? last : undefined;
  const gyro = gyroDegS(read?.gyroRadS);
  const accel = accelG(read?.accelMS2);
  const sampleFlags = last?.flags ?? 0;

  return (
    <section className="card hardware-card hardware-imu log-facts" aria-label="IMU">
      <h3>IMU</h3>
      <div className="hardware-actions">
        <button type="button" disabled={blocked !== undefined} onClick={() => session.scan()}>
          Scan I²C
        </button>
        <label className="imu-rate">
          Stream
          <select value={status?.imuRateHz ?? 0} disabled={blocked !== undefined} onChange={(e) => session.imuRate(Number(e.target.value))}>
            {IMU_RATES_HZ.map((rateHz) => (
              <option key={rateHz} value={rateHz}>
                {rateHz === 0 ? 'off' : `${rateHz} Hz`}
              </option>
            ))}
          </select>
        </label>
      </div>
      <div className="imu-columns">
        <div>
          <dl>
            <div>
              <dt>Found</dt>
              <dd>{found === undefined ? 'not scanned' : found.length === 0 ? 'nothing' : found.map(hexByte).join(', ')}</dd>
            </div>
            <div>
              <dt>WHO_AM_I</dt>
              <dd>
                {scan?.whoAmI === undefined
                  ? 'not scanned'
                  : scan.whoAmI === WHO_AM_I_NONE
                    ? `no answer at ${hexByte(MPU6050)}`
                    : `${hexByte(scan.whoAmI)}${scan.whoAmI === MPU6050 ? ', an MPU6050' : ''}`}
              </dd>
            </div>
            <div>
              <dt>Chip</dt>
              <dd>{status ? ((status.flags ?? 0) & DIAG_FLAG_IMU_ANSWERING ? 'answering' : `not answering, ${count(status.i2cErrors)} I²C errors`) : '—'}</dd>
            </div>
          </dl>
          <table className="imu-readout" aria-label="Last sample">
            <tbody>
              {AXES.map((axis) => (
                <tr key={`gyro-${axis}`}>
                  <th scope="row">gyro {axis.toUpperCase()}</th>
                  <td>{formatDegS(gyro[axis])}</td>
                </tr>
              ))}
              {AXES.map((axis) => (
                <tr key={`acc-${axis}`} className={axis === 'x' ? 'group-start' : undefined}>
                  <th scope="row">acc {axis.toUpperCase()}</th>
                  <td>{formatG(accel[axis])}</td>
                </tr>
              ))}
              <tr className="group-start">
                <th scope="row">temperature</th>
                <td>{read?.temperatureC === undefined ? '—' : `${read.temperatureC.toFixed(1)} °C`}</td>
              </tr>
            </tbody>
          </table>
          <p className="tool-hint">
            {!last
              ? 'No samples: pick a stream rate.'
              : sampleFlags & IMU_SAMPLE_FLAG_READ_FAILED
                ? 'The last read failed.'
                : sampleFlags & IMU_SAMPLE_FLAG_SATURATED
                  ? 'An axis is at the end of its range.'
                  : "The chip's axes, as printed on the GY-521."}
          </p>
        </div>
        <ImuPlot samples={samples} />
      </div>
    </section>
  );
}

interface GyroPoint {
  tS: number;
  x: number;
  y: number;
  z: number;
}

const GYRO_SERIES: readonly TimeSeries<GyroPoint>[] = AXES.map((axis) => ({ key: `axis-${axis}`, label: `Gyro ${axis.toUpperCase()}`, value: (p) => p[axis] }));

// The last CHART_S seconds, the newest sample at the right edge.
function ImuPlot({ samples }: { samples: readonly TimedImuSample[] }) {
  const { width, measure } = useWidth();
  const [hoverS, setHoverS] = useState<number | null>(null);
  const points = useMemo(() => {
    const endUs = samples.at(-1)?.timeUs ?? 0;
    const fromUs = endUs - CHART_S * 1e6;
    return samples.filter((s) => s.timeUs >= fromUs).map((s) => ({ tS: (s.timeUs - fromUs) / 1e6, ...gyroDegS(readFailed(s.sample) ? undefined : s.sample.gyroRadS) }));
  }, [samples]);

  return (
    <div className="imu-chart">
      <ul className="legend pid-legend">
        {GYRO_SERIES.map((line) => (
          <li key={line.key}>
            <span className={`key series-${line.key}`} />
            {line.label}
          </li>
        ))}
      </ul>
      <div ref={measure} className="plot hardware-plot">
        {width > 0 && (
          <TimeChartView
            samples={points}
            series={GYRO_SERIES}
            markers={NO_MARKERS}
            durationS={CHART_S}
            controlDtS={0.01}
            width={width}
            height={200}
            label={`Gyro x, y and z over the last ${CHART_S} s, in degrees per second. Arrow keys move the readout.`}
            format={(v) => formatDegS(v)}
            hoverS={hoverS}
            onHover={setHoverS}
          />
        )}
      </div>
    </div>
  );
}
