import {
  BENCH_STATE_BENCH,
  BENCH_STATE_DISARMED,
  CONTRACT_HASH,
  CORE_PLATFORM_STM32,
  DISARM_REASON_HEARTBEAT_LOST,
  ERROR_CONTRACT,
  ERROR_NO_HEARTBEAT,
  ERROR_OUT_OF_RANGE,
  FrameParser,
  IMU_SAMPLE_FLAG_READ_FAILED,
  LOG_SOURCE_BENCH,
  MESSAGE_TYPE_ARM,
  MESSAGE_TYPE_DIAG_STATUS,
  MESSAGE_TYPE_HEARTBEAT,
  type DeviceInfo,
  type DiagStatus,
  type ImuSample,
} from '@dronelab/protocol';
import { DeviceSession, type DeviceClock, type Transport } from '@dronelab/telemetry';

const G = 9.80665;
const MPU6050 = 0x68;
const NO_ANSWER = 0xffffffff;
const STATUS_HZ = 10;
const IMU_RATE_HZ = 500;
const ANSWER_MS = 3000;
const POLL_MS = 20;
// On the host's clock (m6.md, Safety): the 500 ms timeout, up to one status period, a step and the
// link's latency.
const DISARM_LIMIT_MS = 650;
// Longer than the limit, so a late disarm is measured rather than missed.
const DISARM_WAIT_MS = 1500;
const ACCEL_TOLERANCE_G = 0.15;
const GYRO_OFFSET_LIMIT_DEG_S = 25;
const SERVO_SWEEP_US = [1500, 1000, 1250, 1500, 1750, 2000, 1500];
// Three statuses, so the last one read is from after the command.
const SERVO_STEP_MS = 300;
const ARM_REFUSALS: Record<number, string> = {
  [ERROR_CONTRACT]: "the board's contract is not this host's",
  [ERROR_NO_HEARTBEAT]: 'no heartbeat in the last 500 ms',
  [ERROR_OUT_OF_RANGE]: 'not a mode it takes',
};

export interface SmokeOptions {
  clock: DeviceClock;
  // Resolves once `ms` have passed on `clock`.
  wait(ms: number): Promise<void>;
  // The last build's; without it the board's is shown, not compared.
  firmwareId?: number;
  // Sweeps the servo while armed: only with someone watching it.
  servo?: boolean;
  // What is under way, for the steps that take seconds.
  progress?(step: string): void;
  // How long the link and the loop are measured; 10 s unless given.
  windowMs?: number;
  // Gets the session as soon as it exists, so that its bytes can be saved once the run ends.
  onSession?(session: DeviceSession): void;
}

export interface SmokeCheck {
  name: string;
  ok: boolean;
  detail: string;
}

// Calls `run` with the type of each frame in the bytes.
function frameTypes(run: (type: number) => void) {
  const parser = new FrameParser();
  return (bytes: Uint8Array) => {
    parser.push(bytes);
    for (let result = parser.next(); result; result = parser.next()) if (result.kind === 'frame') run(result.frame.type);
  };
}

const within = (value: number, wanted: number, fraction: number) => Math.abs(value - wanted) <= wanted * fraction;
const mean = (values: number[]) => values.reduce((sum, value) => sum + value, 0) / values.length;
const hex = (value: number) => `0x${value.toString(16).padStart(8, '0')}`;
const short = (value: number) => `0x${value.toString(16)}`;

// The bench board's checks (m6.md, Tools), on a session over `transport`, which it closes at the
// end. A check that leaves the rest meaningless ends the run.
export async function smoke(transport: Transport, options: SmokeOptions): Promise<SmokeCheck[]> {
  const { clock, wait, windowMs = 10_000 } = options;
  const progress = options.progress ?? (() => {});
  const checks: SmokeCheck[] = [];
  const check = (name: string, ok: boolean, detail: string) => {
    checks.push({ name, ok, detail });
    return ok;
  };
  const until = async (done: () => boolean, ms: number) => {
    const endMs = clock.now() + ms;
    while (!done()) {
      if (clock.now() >= endMs) return false;
      await wait(POLL_MS);
    }
    return true;
  };

  // Stopping the heartbeat silences the host whole, as a host that hangs does.
  let muted = false;
  let heartbeatMs = clock.now();
  const sent = frameTypes((type) => {
    if (type === MESSAGE_TYPE_HEARTBEAT) heartbeatMs = clock.now();
  });
  const gated: Transport = {
    listen: (listener) => transport.listen(listener),
    send: (bytes) => {
      if (muted) return;
      sent(bytes);
      transport.send(bytes);
    },
    close: () => transport.close(),
  };
  // Counted from the frames: a subscriber hears once for bytes that may hold two statuses.
  let statusAtMs: number[] = [];
  const stopTap = transport.listen({
    onBytes: frameTypes((type) => {
      if (type === MESSAGE_TYPE_DIAG_STATUS) statusAtMs.push(clock.now());
    }),
  });
  const session = new DeviceSession(gated, { clock });
  options.onSession?.(session);
  // Every field is there under this host's contract, the one the checks after identity run under.
  const status = () => session.status as DiagStatus | undefined;
  let statuses: DiagStatus[] = [];
  let armedAtMs: number | undefined;
  let disarmedAtMs: number | undefined;
  session.subscribe(() => {
    const now = status();
    if (now === undefined || now === statuses.at(-1)) return;
    statuses.push(now);
    if (disarmedAtMs !== undefined) return;
    if (now.state === BENCH_STATE_BENCH) armedAtMs = clock.now();
    else if (muted && now.state === BENCH_STATE_DISARMED) disarmedAtMs = clock.now();
  });

  try {
    session.start();
    progress('waiting for the board');
    if (!(await until(() => session.info !== undefined && session.status !== undefined, ANSWER_MS))) {
      check('link', false, `no header and status in ${ANSWER_MS / 1000} s (${session.framesReceived} frames): is the firmware flashed, and is this its port?`);
      return checks;
    }

    const header = session.header!;
    const firmwareId = session.info!.firmwareId ?? 0;
    const faults = [
      header.platform !== CORE_PLATFORM_STM32 && `platform ${header.platform}, not STM32`,
      header.source !== LOG_SOURCE_BENCH && `source ${header.source}, not bench`,
      header.contractHash !== CONTRACT_HASH && `contract ${hex(header.contractHash)}, not this host's ${hex(CONTRACT_HASH)}: flash the last build`,
      options.firmwareId !== undefined && firmwareId !== options.firmwareId && `firmware ${hex(firmwareId)}, not the last build's ${hex(options.firmwareId)}: flash it`,
    ].filter((fault) => fault !== false);
    const build = options.firmwareId === undefined ? 'no build to compare' : "the last build's";
    check('identity', faults.length === 0, faults.join('; ') || `STM32 on bench, contract ${hex(header.contractHash)}, firmware ${hex(firmwareId)} (${build})`);
    if (session.contract !== 'match') return checks;
    const info = session.info as DeviceInfo;

    session.scan();
    session.imuRate(IMU_RATE_HZ);
    progress(`measuring for ${windowMs / 1000} s`);
    statusAtMs = [];
    statuses = [];
    const crcBefore = { host: session.report.badCrc, board: status()!.badCrc };
    const restartsBefore = session.restarts.length;
    await wait(windowMs);

    const restarts = session.restarts.length - restartsBefore;
    const crc = { host: session.report.badCrc - crcBefore.host, board: (status()?.badCrc ?? 0) - crcBefore.board };
    check(
      'link',
      restarts === 0 && crc.host === 0 && crc.board === 0,
      restarts > 0 ? `the board restarted, reset cause ${session.restarts.at(-1)!.resetCause ?? 'unknown'}` : `CRC errors in ${windowMs / 1000} s: ${crc.host} read here, ${crc.board} on the board`,
    );

    const statusHz = statusAtMs.length < 2 ? 0 : ((statusAtMs.length - 1) * 1000) / (statusAtMs.at(-1)! - statusAtMs[0]!);
    check('status rate', within(statusHz, STATUS_HZ, 0.02), `${statusHz.toFixed(2)} Hz by this host's clock (${STATUS_HZ} Hz ± 2 %)`);

    if (statuses.length === 0) check('loop rate', false, 'no status in the window');
    else {
      const loopHz = 1e9 / mean(statuses.map(({ periodMeanNs }) => periodMeanNs));
      const minUs = Math.min(...statuses.map(({ periodMinNs }) => periodMinNs)) / 1000;
      const maxUs = Math.max(...statuses.map(({ periodMaxNs }) => periodMaxNs)) / 1000;
      const busyUs = Math.max(...statuses.map(({ busyMaxNs }) => busyMaxNs)) / 1000;
      const overruns = statuses.at(-1)!.overruns - statuses[0]!.overruns;
      check(
        'loop rate',
        overruns === 0 && within(loopHz, info.loopRateHz, 0.001),
        `${loopHz.toFixed(2)} Hz by the board's clock (${info.loopRateHz} Hz ± 0.1 %), period ${minUs.toFixed(1)} to ${maxUs.toFixed(1)} µs, busy up to ${busyUs.toFixed(0)} µs, ${overruns} overruns`,
      );
    }

    const scan = session.scanResult;
    const whoAmI = scan?.whoAmI;
    check(
      'IMU WHO_AM_I',
      whoAmI === MPU6050,
      whoAmI === undefined ? 'no scan result'
      : whoAmI === MPU6050 ? `${short(MPU6050)}, an MPU6050`
      : whoAmI === NO_ANSWER ? `nothing answered at ${short(MPU6050)}: check the IMU's wiring and power`
      : `${short(whoAmI)}, not ${short(MPU6050)}: not an MPU6050, or a clone`,
    );

    const samples = session.imu() as { timeUs: number; sample: ImuSample }[];
    const imuHz = samples.length < 2 ? 0 : ((samples.length - 1) * 1e6) / (samples.at(-1)!.timeUs - samples[0]!.timeUs);
    check('IMU rate', within(imuHz, IMU_RATE_HZ, 0.02), `${imuHz.toFixed(1)} Hz by the board's clock (${IMU_RATE_HZ} Hz asked, ± 2 %)`);

    const read = samples.filter(({ sample }) => !(sample.flags & IMU_SAMPLE_FLAG_READ_FAILED)).map(({ sample }) => sample);
    const failed = samples.length - read.length;
    // The samples kept are the last few seconds; the board counts its failed reads over the whole window.
    const i2cErrors = statuses.length === 0 ? 0 : Math.max(...statuses.map((s) => s.i2cErrors)) - statuses[0]!.i2cErrors;
    if (read.length === 0) check('IMU at rest', false, samples.length === 0 ? 'no samples' : `all ${failed} samples failed to read`);
    else {
      const accelG = mean(read.map(({ accelMS2: { x, y, z } }) => Math.hypot(x, y, z))) / G;
      const gyroDegS = (['x', 'y', 'z'] as const).map((axis) => (mean(read.map(({ gyroRadS }) => gyroRadS[axis])) * 180) / Math.PI);
      const gyro = gyroDegS.map((value) => value.toFixed(2)).join(', ');
      check(
        'IMU at rest',
        failed === 0 && i2cErrors === 0 && Math.abs(accelG - 1) <= ACCEL_TOLERANCE_G && gyroDegS.every((value) => Math.abs(value) < GYRO_OFFSET_LIMIT_DEG_S),
        `|accel| ${accelG.toFixed(3)} g (1 ± ${ACCEL_TOLERANCE_G} g), gyro offsets ${gyro} °/s (under ${GYRO_OFFSET_LIMIT_DEG_S})` + (failed > 0 ? `, ${failed} of the last ${samples.length} samples failed to read` : '') +
          (i2cErrors > 0 ? `, ${i2cErrors} I²C errors in ${windowMs / 1000} s` : ''),
      );
    }

    progress('arming');
    const errorsBefore = session.errors.length;
    session.arm();
    if (!(await until(() => session.armed, ANSWER_MS))) {
      const refusal = session.errors.slice(errorsBefore).find(({ command }) => command?.type === MESSAGE_TYPE_ARM);
      check('arming', false, refusal ? `refused: ${ARM_REFUSALS[refusal.code ?? 0] ?? `error ${refusal.code}`}` : `still disarmed ${ANSWER_MS / 1000} s after ARM`);
      return checks;
    }
    check('arming', true, 'armed on ARM');

    if (options.servo) {
      progress('sweeping the servo');
      const missed: number[] = [];
      for (const pulseUs of SERVO_SWEEP_US) {
        session.servo(pulseUs);
        await wait(SERVO_STEP_MS);
        if (status()?.servoPulseUs !== pulseUs) missed.push(pulseUs);
      }
      const range = `${Math.min(...SERVO_SWEEP_US)} to ${Math.max(...SERVO_SWEEP_US)} µs`;
      check('servo', missed.length === 0, missed.length === 0 ? `swept ${range}` : `the board did not take ${missed.join(', ')} µs`);
    }

    progress('stopping the heartbeat');
    muted = true;
    const stoppedMs = heartbeatMs;
    await until(() => disarmedAtMs !== undefined, DISARM_WAIT_MS);
    muted = false;
    if (disarmedAtMs === undefined) {
      session.disarm();
      const obeys = await until(() => !session.armed, ANSWER_MS);
      check(
        'disarm on heartbeat loss',
        false,
        `still armed ${DISARM_WAIT_MS} ms after the heartbeat stopped` + (obeys ? '; DISARM disarmed it' : ', and after DISARM too: power the board off'),
      );
    } else {
      // The board disarmed between its last armed status and its first disarmed one.
      const afterMs = disarmedAtMs - stoppedMs;
      const armedMs = armedAtMs === undefined ? 'none' : `${(armedAtMs - stoppedMs).toFixed(0)} ms`;
      const reason = status()!.disarmReason;
      check(
        'disarm on heartbeat loss',
        afterMs <= DISARM_LIMIT_MS && reason === DISARM_REASON_HEARTBEAT_LOST,
        `seen ${afterMs.toFixed(0)} ms after the last heartbeat (${DISARM_LIMIT_MS} ms or less), the last armed status at ${armedMs}` +
          (reason === DISARM_REASON_HEARTBEAT_LOST ? '' : `, but for reason ${reason}`),
      );
    }
    return checks;
  } finally {
    session.disarm();
    session.imuRate(0);
    stopTap();
    session.close();
  }
}
