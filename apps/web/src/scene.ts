import type { Quat, Vec3 } from '@dronelab/physics';
import {
  BoxGeometry,
  BufferAttribute,
  BufferGeometry,
  ConeGeometry,
  CylinderGeometry,
  DirectionalLight,
  Group,
  HemisphereLight,
  Line,
  LineBasicMaterial,
  LineDashedMaterial,
  LineSegments,
  Mesh,
  MeshLambertMaterial,
  PerspectiveCamera,
  Quaternion,
  Scene,
  SphereGeometry,
  TorusGeometry,
  Vector3,
  type Material,
} from 'three';

// NED to the renderer's y-up frame: north on x, up on y, east on z. A proper rotation, so a
// quaternion maps by its vector part alone, and the model is built in body FRD mapped the same way.
export const sceneVector = (v: Vec3) => new Vector3(v.x, -v.z, v.y);
export const sceneQuaternion = (q: Quat) => new Quaternion(q.x, -q.z, q.y, q.w);

export interface Pose {
  positionM: Vec3;
  attitude: Quat;
}

export type Preset = 'behind' | 'above' | 'side';

export interface SceneColors {
  clockwise: string;
  counterClockwise: string;
  nose: string;
  hub: string;
  track: string;
  grid: string;
  // The waypoints and the line between them.
  route: string;
  target: string;
}

export interface SceneNavigation {
  // World NED from the origin.
  waypoints: readonly Vec3[];
  // Where POSITION or MISSION flies; null in the other modes.
  target: Vec3 | null;
}

// Quad X: front-left and rear-right spin clockwise seen from above, front-right and rear-left
// counter-clockwise; body FRD unit directions to each motor.
export const MOTORS = [
  { name: 'front-left', x: 1, y: -1, clockwise: true },
  { name: 'front-right', x: 1, y: 1, clockwise: false },
  { name: 'rear-right', x: -1, y: 1, clockwise: true },
  { name: 'rear-left', x: -1, y: -1, clockwise: false },
] as const;

// 1 m cells over 20 m, so a drift of a few metres stays over the grid and reads in whole metres.
const GRID_CELL_M = 1;
const GRID_HALF_CELLS = 10;
const GRID_REACH_M = GRID_CELL_M * GRID_HALF_CELLS * Math.SQRT2;
const ABOVE_TILT_RAD = 0.01;
const BEHIND_ELEVATION_RAD = (25 * Math.PI) / 180;
const FRAME_MARGIN = 1.15;
const MIN_REACH_ARMS = 5;
// The least share of the view's height a waypoint spans however far off the camera is, as the map's
// markers keep their size at any zoom; the target's ring twice that.
const MARKER_MIN_VIEW = 0.03;

export interface QuadScene {
  scene: Scene;
  quad: Group;
  track: Line;
  grid: LineSegments;
  waypoints: Group;
  route: Line;
  target: Mesh;
  // The model to the pose, and the grid under it, at the ground's altitude or the start's.
  show(pose: Pose): void;
  setTrack(positions: readonly Vec3[]): void;
  setNavigation(navigation: SceneNavigation): void;
  // Points the camera at the model from the preset's side, far enough back to frame it and its track,
  // and returns the point it looks at.
  frame(camera: PerspectiveCamera, preset: Preset): Vector3;
  // Near and far planes around the model, its track and the grid, from wherever the camera now is,
  // and the waypoints and target sized to stay in sight from there.
  clip(camera: PerspectiveCamera, target: Vector3): void;
  recolor(colors: SceneColors): void;
  dispose(): void;
}

function gridGeometry() {
  const points: number[] = [];
  const reach = GRID_CELL_M * GRID_HALF_CELLS;
  for (let i = -GRID_HALF_CELLS; i <= GRID_HALF_CELLS; i++) {
    const at = i * GRID_CELL_M;
    points.push(at, 0, -reach, at, 0, reach, -reach, 0, at, reach, 0, at);
  }
  return new BufferGeometry().setAttribute('position', new BufferAttribute(new Float32Array(points), 3));
}

export function createQuadScene(armM: number, gridAltitudeM: number, colors: SceneColors): QuadScene {
  const scene = new Scene();
  const materials = {
    clockwise: new MeshLambertMaterial(),
    counterClockwise: new MeshLambertMaterial(),
    nose: new MeshLambertMaterial(),
    hub: new MeshLambertMaterial(),
    track: new LineBasicMaterial(),
    grid: new LineBasicMaterial({ transparent: true, opacity: 0.8 }),
    // Dashed, as on the map, apart from the track in the same colour.
    route: new LineDashedMaterial({ dashSize: 0.5, gapSize: 0.3 }),
    target: new MeshLambertMaterial(),
  } satisfies Record<keyof SceneColors, Material & { color: { set(color: string): void } }>;
  const waypointMaterial = new MeshLambertMaterial();

  const quad = new Group();
  quad.name = 'quad';
  const hubSize = armM * 0.5;
  quad.add(new Mesh(new BoxGeometry(hubSize, hubSize * 0.3, hubSize), materials.hub));
  for (const motor of MOTORS) {
    const direction = sceneVector({ x: motor.x, y: motor.y, z: 0 }).normalize();
    const material = motor.clockwise ? materials.clockwise : materials.counterClockwise;
    const arm = new Mesh(new BoxGeometry(armM, armM * 0.08, armM * 0.08), material);
    arm.name = `arm-${motor.name}`;
    arm.position.copy(direction.clone().multiplyScalar(armM / 2));
    arm.quaternion.setFromUnitVectors(new Vector3(1, 0, 0), direction);
    const prop = new Mesh(new CylinderGeometry(armM * 0.35, armM * 0.35, armM * 0.03, 24), material);
    prop.name = `motor-${motor.name}`;
    prop.position.copy(direction.clone().multiplyScalar(armM)).setY(armM * 0.06);
    quad.add(arm, prop);
  }
  const nose = new Mesh(new ConeGeometry(armM * 0.12, armM * 0.4, 16), materials.nose);
  nose.name = 'nose';
  // The cone points along +y; turned to body forward, just past the hub.
  nose.rotation.z = -Math.PI / 2;
  nose.position.set(hubSize / 2 + armM * 0.2, 0, 0);
  quad.add(nose);

  let trackPoints: Vector3[] = [];
  const track = new Line(new BufferGeometry(), materials.track);
  track.name = 'track';
  // Moves with every new sample, so its bounds are never current enough to cull by.
  track.frustumCulled = false;

  const grid = new LineSegments(gridGeometry(), materials.grid);
  grid.name = 'grid';
  grid.position.y = gridAltitudeM;

  // As drawn close to; from afar, clip scales it up to MARKER_MIN_VIEW.
  const waypointRadiusM = armM * 0.6;
  const waypointGeometry = new SphereGeometry(waypointRadiusM, 16, 12);
  let navigationPoints: Vector3[] = [];
  const waypoints = new Group();
  waypoints.name = 'waypoints';
  const route = new Line(new BufferGeometry(), materials.route);
  route.name = 'route';
  route.frustumCulled = false;
  const target = new Mesh(new TorusGeometry(2 * waypointRadiusM, armM * 0.12, 8, 32), materials.target);
  target.name = 'target';
  // Flat, around the point flown to.
  target.rotation.x = Math.PI / 2;
  target.visible = false;

  const sky = new HemisphereLight(0xffffff, 0x777777, 2.2);
  const sun = new DirectionalLight(0xffffff, 1.6);
  sun.position.set(-3, 6, 2);
  scene.add(quad, track, grid, waypoints, route, target, sky, sun);

  const recolor = (next: SceneColors) => {
    for (const key of Object.keys(materials) as (keyof SceneColors)[]) materials[key].color.set(next[key]);
    waypointMaterial.color.set(next.route);
  };
  recolor(colors);

  // Out to the farthest point of the model, its track, the waypoints or the target, from the model's
  // centre; at least a few arm lengths, so the grid shows around a model that has not moved yet.
  const reach = () => {
    let r = armM * MIN_REACH_ARMS;
    for (const p of [...trackPoints, ...navigationPoints]) r = Math.max(r, p.distanceTo(quad.position));
    return r;
  };

  const clip = (camera: PerspectiveCamera, focus: Vector3) => {
    const distance = camera.position.distanceTo(focus);
    const r = reach();
    camera.near = Math.max(0.01, Math.min(distance / 100, (distance - r) / 2));
    camera.far = distance + Math.max(r, GRID_REACH_M + focus.distanceTo(grid.position)) + 1;
    camera.updateProjectionMatrix();
    const tanHalf = Math.tan((camera.fov * Math.PI) / 360);
    for (const marker of [...waypoints.children, target]) {
      const leastM = camera.position.distanceTo(marker.position) * tanHalf * MARKER_MIN_VIEW;
      marker.scale.setScalar(Math.max(1, leastM / waypointRadiusM));
    }
  };

  return {
    scene,
    quad,
    track,
    grid,
    waypoints,
    route,
    target,
    show(pose) {
      quad.position.copy(sceneVector(pose.positionM));
      quad.quaternion.copy(sceneQuaternion(pose.attitude));
      // Snapped to whole cells, so the lines stay put in the world as the quad moves over them.
      grid.position.x = Math.round(quad.position.x / GRID_CELL_M) * GRID_CELL_M;
      grid.position.z = Math.round(quad.position.z / GRID_CELL_M) * GRID_CELL_M;
    },
    setTrack(positions) {
      trackPoints = positions.map(sceneVector);
      track.geometry.dispose();
      track.geometry = new BufferGeometry().setFromPoints(trackPoints);
    },
    setNavigation(navigation) {
      const points = navigation.waypoints.map(sceneVector);
      waypoints.clear();
      points.forEach((p, i) => {
        const marker = new Mesh(waypointGeometry, waypointMaterial);
        marker.name = `waypoint-${i + 1}`;
        marker.position.copy(p);
        waypoints.add(marker);
      });
      route.geometry.dispose();
      route.geometry = new BufferGeometry().setFromPoints(points);
      route.computeLineDistances();
      target.visible = navigation.target !== null;
      if (navigation.target) target.position.copy(sceneVector(navigation.target));
      navigationPoints = navigation.target ? [...points, target.position.clone()] : points;
    },
    frame(camera, preset) {
      const target = quad.position.clone();
      const nose = new Vector3(1, 0, 0).applyQuaternion(quad.quaternion).setY(0);
      // Nose straight up or down: no heading to go by, so north stands in.
      const ahead = nose.lengthSq() > 1e-9 ? nose.normalize() : new Vector3(1, 0, 0);
      const right = new Vector3(0, 1, 0).cross(ahead).negate();
      const up = new Vector3(0, 1, 0);
      const from =
        preset === 'behind'
          ? ahead.clone().multiplyScalar(-Math.cos(BEHIND_ELEVATION_RAD)).addScaledVector(up, Math.sin(BEHIND_ELEVATION_RAD))
          : preset === 'above'
            ? // Just off vertical, so the view keeps a heading: the nose points up the screen.
              up.clone().multiplyScalar(Math.cos(ABOVE_TILT_RAD)).addScaledVector(ahead, -Math.sin(ABOVE_TILT_RAD))
            : right;
      const halfFovRad = (camera.fov * Math.PI) / 360;
      const narrowestHalfRad = Math.min(halfFovRad, Math.atan(Math.tan(halfFovRad) * camera.aspect));
      const distance = (FRAME_MARGIN * reach()) / Math.sin(narrowestHalfRad);
      camera.position.copy(target).addScaledVector(from, distance);
      camera.up.set(0, 1, 0);
      camera.lookAt(target);
      clip(camera, target);
      return target;
    },
    clip,
    recolor,
    dispose() {
      // The waypoints share one.
      const geometries = new Set([waypointGeometry]);
      scene.traverse((object) => {
        if (object instanceof Mesh || object instanceof Line) geometries.add(object.geometry);
      });
      for (const geometry of geometries) geometry.dispose();
      for (const material of [...Object.values(materials), waypointMaterial]) material.dispose();
      sun.dispose();
    },
  };
}
