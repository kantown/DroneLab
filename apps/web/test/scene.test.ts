import { multiply, normalize, rotate, type Vec3 } from '@dronelab/physics';
import {
  Box3,
  BufferGeometry,
  DirectionalLight,
  HemisphereLight,
  Light,
  LineBasicMaterial,
  LineDashedMaterial,
  Material,
  Mesh,
  MeshBasicMaterial,
  PerspectiveCamera,
  Vector3,
  type Object3D,
  type SphereGeometry,
  type TorusGeometry,
} from 'three';
import { describe, expect, it, vi } from 'vitest';

import { createQuadScene, MOTORS, sceneQuaternion, sceneVector, type Pose, type Preset, type SceneColors } from '../src/scene';
import { about } from './quad-samples';

const ARM_M = 0.2;
const COLORS: SceneColors = {
  clockwise: '#2a78d6',
  counterClockwise: '#eb6834',
  nose: '#0b0b0b',
  hub: '#898781',
  track: '#52514e',
  grid: '#c3c2b7',
  route: '#6b6a65',
  target: '#d95926',
};
const level: Pose = { positionM: { x: 0, y: 0, z: 0 }, attitude: { w: 1, x: 0, y: 0, z: 0 } };

const worldOf = (scene: ReturnType<typeof createQuadScene>, name: string) => {
  scene.scene.updateMatrixWorld(true);
  const object = scene.quad.getObjectByName(name);
  if (!object) throw new Error(`no ${name}`);
  return object.getWorldPosition(new Vector3());
};

// Relative to the model's centre, in the renderer's frame: north x, up y, east z.
const offset = (scene: ReturnType<typeof createQuadScene>, name: string) => worldOf(scene, name).sub(scene.quad.position);

describe('the frame', () => {
  it('maps NED to y-up with north on x and east on z', () => {
    expect(sceneVector({ x: 1, y: 2, z: 3 }).toArray()).toEqual([1, -3, 2]);
  });

  it('rotates a vector as the body→world attitude does, for any attitude', () => {
    const q = normalize({ w: 0.3, x: -0.5, y: 0.7, z: 0.4 });
    const v: Vec3 = { x: 0.2, y: -1.1, z: 0.6 };
    const viaScene = sceneVector(v).applyQuaternion(sceneQuaternion(q));
    const viaNed = sceneVector(rotate(q, v));
    expect(viaScene.distanceTo(viaNed)).toBeLessThan(1e-12);
  });
});

describe('the model', () => {
  it('puts the arms on an X, the nose ahead and the motors an arm from the centre', () => {
    const scene = createQuadScene(ARM_M, 0, COLORS);
    scene.show(level);
    const d = ARM_M / Math.SQRT2;
    for (const motor of MOTORS) {
      const at = offset(scene, `motor-${motor.name}`);
      expect([at.x, at.z]).toEqual([expect.closeTo(motor.x * d, 9), expect.closeTo(motor.y * d, 9)]);
      // The arm runs from the centre out to its motor.
      const arm = offset(scene, `arm-${motor.name}`);
      expect([arm.x, arm.z]).toEqual([expect.closeTo((motor.x * d) / 2, 9), expect.closeTo((motor.y * d) / 2, 9)]);
    }
    expect(offset(scene, 'nose').x).toBeGreaterThan(0);
    // The cone's tip, at +y in its own frame, points forward.
    const nose = scene.quad.getObjectByName('nose') as Mesh;
    const tip = nose.localToWorld(new Vector3(0, 1, 0)).sub(nose.localToWorld(new Vector3(0, -1, 0)));
    expect(tip.normalize().x).toBeCloseTo(1, 9);
  });

  it('colours each prop and arm by its spin direction, the nose apart', () => {
    const scene = createQuadScene(ARM_M, 0, COLORS);
    const colour = (name: string) => ((scene.quad.getObjectByName(name) as Mesh).material as MeshBasicMaterial).color.getHexString();
    for (const motor of MOTORS) {
      const expected = (motor.clockwise ? COLORS.clockwise : COLORS.counterClockwise).slice(1);
      expect([colour(`arm-${motor.name}`), colour(`motor-${motor.name}`)]).toEqual([expected, expected]);
    }
    expect(colour('nose')).toBe('0b0b0b');
    scene.recolor({ ...COLORS, clockwise: '#3987e5', nose: '#f0efec' });
    expect([colour('motor-front-left'), colour('nose')]).toEqual(['3987e5', 'f0efec']);
  });

  it('lowers the right arm on a roll right', () => {
    const scene = createQuadScene(ARM_M, 0, COLORS);
    scene.show({ ...level, attitude: about('x', 30) });
    for (const motor of MOTORS) expect(Math.sign(offset(scene, `motor-${motor.name}`).y)).toBe(-Math.sign(motor.y));
  });

  it('raises the nose on a pitch up', () => {
    const scene = createQuadScene(ARM_M, 0, COLORS);
    scene.show({ ...level, attitude: about('y', 20) });
    expect(offset(scene, 'nose').y).toBeGreaterThan(0);
    expect(offset(scene, 'motor-rear-left').y).toBeLessThan(0);
  });

  it('turns the nose right, to the east, on a yaw right', () => {
    const scene = createQuadScene(ARM_M, 0, COLORS);
    scene.show({ ...level, attitude: about('z', 30) });
    const nose = offset(scene, 'nose');
    expect(nose.z).toBeGreaterThan(0);
    expect(Math.atan2(nose.z, nose.x)).toBeCloseTo(Math.PI / 6, 9);
  });

  it('raises the model on a climb and moves it with its NED position', () => {
    const scene = createQuadScene(ARM_M, 0, COLORS);
    scene.show({ ...level, positionM: { x: 3, y: -4, z: -2 } });
    expect(scene.quad.position.toArray()).toEqual([3, 2, -4]);
  });

  it('keeps the grid at the start altitude, under the model to the nearest metre', () => {
    const scene = createQuadScene(ARM_M, 1.5, COLORS);
    scene.show({ ...level, positionM: { x: 2.6, y: -1.2, z: 4 } });
    expect(scene.grid.position.toArray()).toEqual([3, 1.5, -1]);
  });
});

describe('the track', () => {
  it('follows the run, a point per sample', () => {
    const scene = createQuadScene(ARM_M, 0, COLORS);
    const run = [0, 1, 2].map((k) => ({ x: k, y: 2 * k, z: -k }));
    scene.setTrack(run);
    const positions = scene.track.geometry.getAttribute('position');
    expect(positions.count).toBe(3);
    expect([positions.getX(2), positions.getY(2), positions.getZ(2)]).toEqual([2, 2, 4]);
    scene.setTrack([]);
    expect(scene.track.geometry.getAttribute('position').count).toBe(0);
  });
});

describe('the navigation', () => {
  const waypoints: Vec3[] = [
    { x: 20, y: 0, z: -5 },
    { x: 20, y: 20, z: -6 },
  ];
  const colour = (object: Object3D | undefined) => ((object as Mesh).material as MeshBasicMaterial).color.getHexString();

  it('puts a sphere at each waypoint and the route through them, in the route’s colour', () => {
    const scene = createQuadScene(ARM_M, 0, COLORS);
    scene.setNavigation({ waypoints, target: null });
    expect(scene.waypoints.children.map((w) => [w.name, w.position.toArray()])).toEqual([
      ['waypoint-1', [20, 5, 0]],
      ['waypoint-2', [20, 6, 20]],
    ]);
    const route = scene.route.geometry.getAttribute('position');
    expect([route.count, route.getX(1), route.getY(1), route.getZ(1)]).toEqual([2, 20, 6, 20]);
    expect(scene.route.material).toBeInstanceOf(LineDashedMaterial);
    expect(scene.route.geometry.getAttribute('lineDistance').getX(1)).toBeCloseTo(Math.hypot(20, 1), 6);
    expect([colour(scene.waypoints.children[0]), colour(scene.route), colour(scene.target)]).toEqual(['6b6a65', '6b6a65', 'd95926']);
    scene.recolor({ ...COLORS, route: '#111111', target: '#222222' });
    expect([colour(scene.waypoints.children[1]), colour(scene.route), colour(scene.target)]).toEqual(['111111', '111111', '222222']);
  });

  it('rings the target, and hides it in a mode without one', () => {
    const scene = createQuadScene(ARM_M, 0, COLORS);
    expect(scene.target.visible).toBe(false);
    scene.setNavigation({ waypoints, target: { x: -3, y: 4, z: -2 } });
    expect([scene.target.visible, scene.target.position.toArray()]).toEqual([true, [-3, 2, 4]]);
    // Flat around the point.
    expect(new Vector3(0, 0, 1).applyEuler(scene.target.rotation).y).toBeCloseTo(-1, 12);
    scene.setNavigation({ waypoints: [], target: null });
    expect([scene.target.visible, scene.waypoints.children.length, scene.route.geometry.getAttribute('position').count]).toEqual([false, 0, 0]);
  });

  it('frames the waypoints and the target with the model, inside the near and far planes', () => {
    for (const target of [null, { x: -120, y: -40, z: -10 }]) {
      const scene = createQuadScene(ARM_M, 0, COLORS);
      scene.show(level);
      scene.setNavigation({ waypoints, target });
      const camera = new PerspectiveCamera(50, 16 / 9);
      scene.frame(camera, 'behind');
      camera.updateMatrixWorld();
      for (const p of [...waypoints, ...(target ? [target] : [])]) {
        const { x, y, z } = sceneVector(p).project(camera);
        expect(Math.max(Math.abs(x), Math.abs(y), Math.abs(z))).toBeLessThanOrEqual(1);
      }
    }
  });

  it('keeps the waypoints a share of the view high from afar, the target’s ring twice that, and at their size close to', () => {
    const scene = createQuadScene(ARM_M, 0, COLORS);
    scene.setNavigation({ waypoints, target: { x: -3, y: 4, z: -2 } });
    const camera = new PerspectiveCamera(50, 16 / 9);
    const radiusM = (marker: Object3D) => ((marker as Mesh).geometry as SphereGeometry | TorusGeometry).parameters.radius * marker.scale.x;
    const span = (marker: Object3D) => radiusM(marker) / (camera.position.distanceTo(marker.position) * Math.tan((25 * Math.PI) / 180));
    camera.position.set(0, 500, 0);
    scene.clip(camera, new Vector3());
    expect([...scene.waypoints.children, scene.target].map(span)).toEqual([expect.closeTo(0.03, 9), expect.closeTo(0.03, 9), expect.closeTo(0.06, 9)]);

    const first = scene.waypoints.children[0]!;
    camera.position.copy(first.position).add(new Vector3(0, 1, 0));
    scene.clip(camera, first.position);
    expect(first.scale.toArray()).toEqual([1, 1, 1]);
    expect(radiusM(first)).toBeCloseTo(ARM_M * 0.6, 12);
  });

  it('disposes the waypoints’ geometry with the scene, though none is left to draw it', () => {
    const scene = createQuadScene(ARM_M, 0, COLORS);
    scene.setNavigation({ waypoints, target: null });
    const shared = vi.spyOn((scene.waypoints.children[0] as Mesh).geometry, 'dispose');
    scene.setNavigation({ waypoints: [], target: null });
    scene.dispose();
    expect(shared).toHaveBeenCalledOnce();
  });

  it('disposes the old route when the navigation is replaced', () => {
    const scene = createQuadScene(ARM_M, 0, COLORS);
    const old = vi.spyOn(scene.route.geometry, 'dispose');
    scene.setNavigation({ waypoints, target: null });
    expect(old).toHaveBeenCalledOnce();
  });
});

describe('the camera presets', () => {
  // A climbing spiral of 3 m, the quad at its end yawed 40 degrees and rolled 10.
  const run = Array.from({ length: 50 }, (_, k): Vec3 => ({ x: 3 * Math.cos(k / 8), y: 3 * Math.sin(k / 8), z: -k / 10 }));
  const pose: Pose = { positionM: run.at(-1)!, attitude: multiply(about('z', 40), about('x', 10)) };

  function framed(preset: Preset, aspect: number) {
    const scene = createQuadScene(ARM_M, 0, COLORS);
    scene.show(pose);
    scene.setTrack(run);
    const camera = new PerspectiveCamera(50, aspect);
    const target = scene.frame(camera, preset);
    camera.updateMatrixWorld();
    scene.scene.updateMatrixWorld(true);
    return { scene, camera, target };
  }

  const ndc = (camera: PerspectiveCamera, p: Vector3) => p.clone().project(camera);
  const inside = (camera: PerspectiveCamera, p: Vector3) => {
    const { x, y, z } = ndc(camera, p);
    return Math.abs(x) <= 1 && Math.abs(y) <= 1 && Math.abs(z) <= 1;
  };

  it.each<[Preset, number]>([
    ['behind', 16 / 9],
    ['above', 16 / 9],
    ['side', 16 / 9],
    ['behind', 0.6],
    ['side', 0.6],
  ])('frames the model and its track %s at aspect %d, inside the near and far planes', (preset, aspect) => {
    const { scene, camera, target } = framed(preset, aspect);
    expect(target.toArray()).toEqual(scene.quad.position.toArray());
    for (const p of run) expect(inside(camera, sceneVector(p))).toBe(true);
    const box = new Box3().setFromObject(scene.quad);
    for (const corner of [box.min, box.max]) expect(inside(camera, corner)).toBe(true);
  });

  it('looks from behind the nose and above it, from over the model, and from its right', () => {
    const nose = new Vector3(1, 0, 0).applyQuaternion(sceneQuaternion(pose.attitude)).setY(0).normalize();
    const right = new Vector3(-nose.z, 0, nose.x);

    const behind = framed('behind', 16 / 9);
    const back = behind.camera.position.clone().sub(behind.target).normalize();
    expect(back.dot(nose)).toBeLessThan(-0.8);
    expect(back.y).toBeGreaterThan(0.3);

    const above = framed('above', 16 / 9);
    expect(above.camera.position.clone().sub(above.target).normalize().y).toBeGreaterThan(0.99);
    // The nose points up the screen.
    const ahead = ndc(above.camera, above.target.clone().add(nose));
    expect(ahead.y).toBeGreaterThan(0);
    expect(Math.abs(ahead.x)).toBeLessThan(1e-6);

    const side = framed('side', 16 / 9);
    const from = side.camera.position.clone().sub(side.target).normalize();
    expect(from.dot(right)).toBeCloseTo(1, 9);
    // The nose points right on the screen.
    expect(ndc(side.camera, side.target.clone().add(nose)).x).toBeGreaterThan(0);
  });

  it('keeps the grid inside the far plane and moves the near plane in as the camera closes in', () => {
    const { scene, camera, target } = framed('behind', 16 / 9);
    const reach = Math.SQRT2 * 10;
    expect(camera.far).toBeGreaterThan(camera.position.distanceTo(scene.grid.position) + reach);
    camera.position.copy(target).add(new Vector3(0.05, 0.05, 0));
    scene.clip(camera, target);
    expect(camera.near).toBe(0.01);
    expect(camera.projectionMatrix.elements).toEqual(new PerspectiveCamera(50, 16 / 9, 0.01, camera.far).projectionMatrix.elements);
  });

  it('frames a nose that points straight down from north, as it would a level one', () => {
    const noseDown: Pose = { ...level, attitude: { w: 0.5, x: -0.5, y: -0.5, z: -0.5 } };
    const nose = rotate(noseDown.attitude, { x: 1, y: 0, z: 0 });
    expect([nose.x, nose.y, nose.z]).toEqual([expect.closeTo(0, 12), expect.closeTo(0, 12), expect.closeTo(1, 12)]);
    for (const preset of ['behind', 'above', 'side'] as const) {
      const at = (pose: Pose) => {
        const scene = createQuadScene(ARM_M, 0, COLORS);
        scene.show(pose);
        const camera = new PerspectiveCamera(50, 16 / 9);
        scene.frame(camera, preset);
        return camera.position;
      };
      expect(at(noseDown).distanceTo(at(level))).toBeLessThan(1e-9);
    }
  });

  it('keeps the nearest track point inside the near plane with the camera just past it', () => {
    const { scene, camera, target } = framed('behind', 16 / 9);
    const reach = Math.max(...run.map((p) => sceneVector(p).distanceTo(target)));
    const direction = camera.position.clone().sub(target).normalize();
    camera.position.copy(target).addScaledVector(direction, reach * 1.005);
    scene.clip(camera, target);
    expect(camera.near).toBeLessThan(reach * 0.005);
    expect(camera.near).toBeGreaterThan(0);
  });

  it('starts a model that has not moved from a few arm lengths back, so the grid shows around it', () => {
    const scene = createQuadScene(ARM_M, 0, COLORS);
    scene.show(level);
    const camera = new PerspectiveCamera(50, 16 / 9);
    scene.frame(camera, 'behind');
    expect(camera.position.length()).toBeGreaterThan((5 * ARM_M) / Math.sin((25 * Math.PI) / 180));
  });
});

describe('the scene', () => {
  it('has the lights its lit materials need', () => {
    const { scene } = createQuadScene(ARM_M, 0, COLORS);
    const lit: Material[] = [];
    const lights: Light[] = [];
    scene.traverse((object) => {
      if (object instanceof Light) lights.push(object);
      if (object instanceof Mesh && !(object.material instanceof MeshBasicMaterial)) lit.push(object.material as Material);
    });
    expect(lit.length).toBeGreaterThan(0);
    // Light from every side, so no face goes black, and from one side, so the faces read apart.
    expect(lights.some((l) => l instanceof HemisphereLight && l.intensity > 0)).toBe(true);
    expect(lights.some((l) => l instanceof DirectionalLight && l.intensity > 0)).toBe(true);
  });

  it('disposes every geometry and material it made, the waypoints’ shared one once', () => {
    const scene = createQuadScene(ARM_M, 0, COLORS);
    scene.setTrack([{ x: 0, y: 0, z: 0 }]);
    scene.setNavigation({ waypoints: [{ x: 1, y: 0, z: 0 }, { x: 2, y: 0, z: 0 }], target: { x: 0, y: 1, z: 0 } });
    const geometries = new Set<BufferGeometry>();
    const materials = new Set<Material>();
    scene.scene.traverse((object) => {
      if ('geometry' in object && object.geometry instanceof BufferGeometry) geometries.add(object.geometry);
      if ('material' in object && object.material instanceof Material) materials.add(object.material);
    });
    const disposed = [...geometries, ...materials].map((item) => vi.spyOn(item, 'dispose'));
    // The light's shadow map, should one ever be drawn.
    scene.scene.traverse((object) => object instanceof DirectionalLight && disposed.push(vi.spyOn(object, 'dispose')));
    expect(materials).toContainEqual(expect.any(LineBasicMaterial));

    scene.dispose();
    for (const spy of disposed) expect(spy).toHaveBeenCalledOnce();
  });

  it('disposes the old track geometry when the track is replaced', () => {
    const scene = createQuadScene(ARM_M, 0, COLORS);
    const old = vi.spyOn(scene.track.geometry, 'dispose');
    scene.setTrack([{ x: 1, y: 0, z: 0 }]);
    expect(old).toHaveBeenCalledOnce();
  });
});
