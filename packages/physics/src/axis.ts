// Spec §4 v0: one roll axis on a frictionless pivot through the centre of mass, no gravity torque.

export interface AxisState {
  rollRad: number;
  rollRateRadS: number;
}

// Commands in [0, 1]; same field names as AxisFlightOutput so its result can be passed straight in.
export interface AxisMotors {
  motorLeft: number;
  motorRight: number;
}

export interface AxisParams {
  maxThrustN: number;
  armM: number;
  inertiaKgM2: number;
}

export function stepAxis(state: AxisState, motors: AxisMotors, params: AxisParams, dtS: number): AxisState {
  const thrustN = (command: number) => Math.min(Math.max(command, 0), 1) * params.maxThrustN;

  // Left thrust lifts the left side, which is positive roll in body FRD.
  const torqueNm = (thrustN(motors.motorLeft) - thrustN(motors.motorRight)) * params.armM;
  const rollRateRadS = state.rollRateRadS + (torqueNm / params.inertiaKgM2) * dtS;

  // Semi-implicit Euler: the angle advances with the new rate, so an oscillation does not gain energy.
  return { rollRad: state.rollRad + rollRateRadS * dtS, rollRateRadS };
}
