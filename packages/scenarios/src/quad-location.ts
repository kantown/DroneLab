import { FLIGHT_MODE_POSITION } from '@dronelab/flight-wasm';
import { checkOrigin, geodeticFromNed, nedFromGeodetic, type Geodetic } from '@dronelab/physics';
import { dipoleField } from '@dronelab/sim-sensors';

import type { QuadScenario } from './quad';

export interface Place {
  latitudeRad: number;
  longitudeRad: number;
}

// The same run elsewhere, at the origin's altitude above sea level. The waypoints and a POSITION
// target keep their offsets north and east of the origin and their altitudes; the sensors read the
// new place, and the core is told its declination, as every scenario is told its own.
export function relocateQuadScenario(scenario: QuadScenario, place: Place): QuadScenario {
  const from = scenario.origin;
  if (!from) throw new Error('scenario.origin must be given to move the scenario, got nothing');
  const origin: Geodetic = { latitudeRad: place.latitudeRad, longitudeRad: place.longitudeRad, altitudeM: from.altitudeM };
  checkOrigin(origin, 'place');
  const move = <P extends Place>(point: P): P => {
    const { latitudeRad, longitudeRad } = geodeticFromNed(origin, nedFromGeodetic(from, { ...point, altitudeM: from.altitudeM }));
    return { ...point, latitudeRad, longitudeRad };
  };
  const { flight, target, mission } = scenario;
  return {
    ...scenario,
    origin,
    // Unread in the other modes, and nowhere near the origin.
    target: target.mode === FLIGHT_MODE_POSITION ? move(target) : target,
    ...(mission && { mission: mission.map(move) }),
    flight: { ...flight, attitude: { ...flight.attitude, declinationRad: dipoleField(origin.latitudeRad, origin.longitudeRad).declinationRad } },
  };
}
