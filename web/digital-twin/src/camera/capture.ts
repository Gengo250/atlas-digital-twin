// Synthetic onboard-camera capture: RGB images of the twin as seen from an AMR's camera, plus an
// instance-ID image of the same frame for automatic ground truth.
//
// It reuses the twin's own renderer, scene and drawing code (InstancedRenderer + ATLAS shaders,
// buildStatic, LiveScene and the ATLAS rigs) and the URDF camera mount (cameraPoses.onboardPose,
// REP 103 optical frame): no second scene implementation. Only physical things are drawn: no
// safety fields, routes, selection highlight, placement preview, labels or HUD; the capturing robot
// itself is not drawn (its lens sits inside its own body).
import {
  GLSL3, InstancedBufferAttribute, Mesh, NearestFilter, RawShaderMaterial, RGBAFormat, UnsignedByteType,
  WebGLRenderTarget,
} from 'three';
import { DynamicBatch, InstancedRenderer, SHAPES, VERTEX, type Shape } from '../atlas/render/InstancedRenderer';
import { buildStatic, type CampusScene } from '../atlas/scene';
import { industrialPose, onboardOptics, onboardPose, VIEW_FAR, type MountedCamera, type Pose } from '../atlas/cameraPoses';
import { LiveScene } from '../atlas/live/LiveScene';
import type { RenderedEntity } from '../atlas/live/LiveWorld';
import { boxDyn, drawLooseObject } from '../atlas/rig/atlasRig.js';
import { rosToGl } from '../atlas/coords';
import type { WorldEntity, WorldObstacle } from '../core/types/world-state';
import { staticInstances, type LabelledInstance } from './annotation';

/** Kinds reported for labelled pixels; the dataset maps them to class ids (vision/configs/dataset.yaml). */
export type ObjectKind = 'person' | 'forklift' | 'amr' | 'pallet' | 'box' | 'cone';
export interface CaptureState { entities: WorldEntity[]; obstacles: WorldObstacle[]; sim_time: number }
export interface CaptureOptions { width: number; height: number; night: boolean; ids: boolean; dt?: number }
export interface InstanceInfo { code: number; id: string; kind: ObjectKind }
/** Pinhole model of the rendered frame, derived from the projection actually used (square pixels):
 * fy = (h/2)/tan(vfov/2), fx = fy, principal point at the image centre, no distortion. ``position_world``
 * and ``optical_axes_world`` (REP 103 optical x right, y down, z forward) are in the ROS world frame. */
export interface CameraHeader {
  kind: 'onboard' | 'fixed'; id: string; position: number[]; quaternion: number[]; fov_vertical_deg: number; horizontal_fov_rad: number;
  near: number; far: number; intrinsics: { fx: number; fy: number; cx: number; cy: number; width: number; height: number; distortion: number[] };
  position_world: number[]; optical_axes_world: number[][];
}
export interface Capture {
  width: number; height: number;
  /** RGBA, rows bottom-up (WebGL order). */
  rgb: Uint8Array;
  /** RGBA instance codes (r | g << 8 | b << 16; 0 = background), rows bottom-up; null without ids. */
  ids: Uint8Array | null;
  instances: InstanceInfo[];
  camera: CameraHeader;
  /** Capturing robot's base pose (onboard cameras); null for a fixed industrial camera. */
  base: { x: number; y: number; z: number; yaw: number } | null;
  render_ms: number;
}

const ID_FRAGMENT = `precision highp float;
flat in vec3 vId; out vec4 fragColor;
void main(){fragColor=vec4(vId,1.);}`;
// The twin's instance vertex shader plus one flat per-instance code (exact 8-bit channels).
const ID_VERTEX = VERTEX.replace('out vec3 vNormal;', 'in vec3 iIdColor; flat out vec3 vId; out vec3 vNormal;')
  .replace('void main(){', 'void main(){vId=iIdColor;');
const SKY_DAY = [.075, .129, .185], SKY_NIGHT = [.034, .065, .108];   // as the twin (main.ts)
const code = (n: number) => [(n & 255) / 255, ((n >> 8) & 255) / 255, ((n >> 16) & 255) / 255];

export class CaptureRenderer {
  readonly instanced: InstancedRenderer;
  private readonly batch = new DynamicBatch();
  private readonly live: LiveScene;
  private readonly idMaterial: RawShaderMaterial;
  private readonly idRecessed: RawShaderMaterial;
  private readonly targets = new Map<string, WebGLRenderTarget>();
  private readonly dynamicIds: Record<Shape, Float32Array> = { cube: new Float32Array(0), cylinder: new Float32Array(0), sphere: new Float32Array(0) };
  private readonly staticLabels: LabelledInstance[];
  readonly staticInstanceCount: number;

  constructor(canvas: HTMLCanvasElement, readonly scene: CampusScene, readonly mount: MountedCamera) {
    this.instanced = new InstancedRenderer(canvas);
    this.instanced.resize(canvas.width, canvas.height, 1);
    this.staticInstanceCount = buildStatic(this.instanced, scene);
    // Every wall and the roof are physical: drawn closed, as a camera inside the hall sees them.
    for (const layer of this.instanced.layers.keys()) this.instanced.setLayerVisible(layer, true);
    this.live = new LiveScene(scene);
    const uniforms = { uProjectionView: this.instanced.material.uniforms.uProjectionView! };
    this.idMaterial = new RawShaderMaterial({ vertexShader: ID_VERTEX, fragmentShader: ID_FRAGMENT, glslVersion: GLSL3, side: this.instanced.material.side, uniforms });
    this.idRecessed = this.idMaterial.clone();
    this.idRecessed.uniforms = this.idMaterial.uniforms;
    Object.assign(this.idRecessed, { polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 2 });
    this.staticLabels = staticInstances(scene);
    this.attachStaticIds();
  }

  /** Per-instance codes of the static layers: labelled scene objects (floor pallets, boxes on the
   * inspection tables) get their object's code; everything else is background (0). */
  private attachStaticIds() {
    const byLayer = new Map<string, Map<Shape, Map<number, number>>>();
    this.staticLabels.forEach((l, i) => {
      const shapes = byLayer.get(l.layer) ?? new Map(); byLayer.set(l.layer, shapes);
      const map = shapes.get(l.shape) ?? new Map(); shapes.set(l.shape, map);
      for (const index of l.instances) map.set(index, i + 1);
    });
    for (const [name, list] of this.instanced.layers) {
      for (const layer of list) {
        const shape = layer.shape;
        const n = layer.geometry.instanceCount, data = new Float32Array(n * 3);
        const labelled = byLayer.get(name)?.get(shape);
        if (labelled) for (const [index, objectIndex] of labelled) data.set(code(objectIndex), index * 3);
        layer.geometry.setAttribute('iIdColor', new InstancedBufferAttribute(data, 3));
      }
    }
  }

  private target(key: string, width: number, height: number, samples: number) {
    let t = this.targets.get(key);
    if (!t || t.width !== width || t.height !== height) {
      t?.dispose();
      t = new WebGLRenderTarget(width, height, { samples, format: RGBAFormat, type: UnsignedByteType, minFilter: NearestFilter,
        magFilter: NearestFilter, depthBuffer: true, generateMipmaps: false });
      this.targets.set(key, t);
    }
    return t;
  }

  /** Render the camera of ``robotId`` for one backend world snapshot. */
  capture(state: CaptureState, robotId: string, opts: CaptureOptions): Capture {
    const robot = state.entities.find(e => e.id === robotId && e.type === 'amr');
    if (!robot) throw new Error(`robot ${robotId} is not in the world state`);
    const base = { x: robot.x, y: robot.y, z: robot.z, yaw: robot.yaw };
    const mount = { ...this.mount, resolution: [opts.width, opts.height] as [number, number] };
    const pose = onboardPose(base, mount), optics = onboardOptics(mount);
    return this.render(state, { kind: 'onboard', id: robotId, pose, vfovDeg: optics.fov, near: optics.near, skipEntity: robotId, skipCamera: null, base }, opts);
  }

  /** Render the fixed industrial camera ``cameraId`` (scene cameras: position, yaw, pitch, vertical FOV)
   * at the requested resolution; square pixels, so the horizontal FOV follows from the image aspect. */
  captureFixed(state: CaptureState, cameraId: string, opts: CaptureOptions): Capture {
    const cam = this.scene.cameras.find(c => c.id === cameraId);
    if (!cam) throw new Error(`camera ${cameraId} is not in the scene`);
    return this.render(state, { kind: 'fixed', id: cameraId, pose: industrialPose(cam), vfovDeg: cam.vertical_fov * 180 / Math.PI, near: cam.near,
      skipEntity: null, skipCamera: cameraId, base: null }, opts);
  }

  private render(state: CaptureState, lens: { kind: 'onboard' | 'fixed'; id: string; pose: Pose; vfovDeg: number; near: number; skipEntity: string | null;
    skipCamera: string | null; base: Capture['base'] }, opts: CaptureOptions): Capture {
    const started = performance.now();
    const { pose, base } = lens, robotId = lens.skipEntity ?? '';
    const optics = { fov: lens.vfovDeg, near: lens.near };
    const eye = pose.position;
    // ------------------------------------------------------------- dynamic bodies, one code each
    const b = this.batch; b.reset();
    const instances: InstanceInfo[] = this.staticLabels.map((l, i) => ({ code: i + 1, id: l.id, kind: l.kind }));
    const ranges: { code: number; from: Record<Shape, number>; to: Record<Shape, number> }[] = [];
    const counts = (): Record<Shape, number> => ({ cube: b.cube.count, cylinder: b.cylinder.count, sphere: b.sphere.count });
    const routes = new Map();
    const draw = (id: string, kind: ObjectKind, paint: () => void) => {
      const from = counts(); paint(); const to = counts();
      const c = instances.length + 1; instances.push({ code: c, id, kind }); ranges.push({ code: c, from, to });
    };
    for (const e of state.entities) {
      if (e.id === lens.skipEntity) continue;      // the capturing robot's own body
      const kind: ObjectKind = e.type === 'human' ? 'person' : e.type;
      const rendered: RenderedEntity = { ...e, stale: false };
      draw(e.id, kind, () => this.live.draw(b, [rendered], [], routes, { people: true, vehicles: true, fields: false, routes: false,
        selected: null, eye, time: state.sim_time, onboard: robotId || null, dt: opts.dt ?? 0 }));
    }
    for (const o of state.obstacles)
      draw(o.id, o.kind, () => drawLooseObject(b, { type: o.kind, x: o.x, z: -o.y, yaw: o.yaw, w: o.length, d: o.width, tip: 0 }));
    // Installed industrial cameras (physical housings, background), as in the twin.
    for (const c of this.scene.cameras) {
      if (c.id === lens.skipCamera) continue;      // the capturing camera's own housing
      const [x, y, z] = rosToGl(...c.position), dx = Math.cos(c.yaw), dz = -Math.sin(c.yaw);
      boxDyn(b, x - dx * .25, y, z - dz * .25, .34, .2, .22, '#c79bff', c.yaw, .5);
      boxDyn(b, x - dx * .04, y - .02, z - dz * .04, .08, .14, .14, '#1b2129', c.yaw, 0);
    }
    this.instanced.uploadDynamic(b);
    for (const shape of SHAPES) {
      const layer = this.instanced.dynamic[shape], n = b[shape].count;
      if (this.dynamicIds[shape].length < b[shape].data.length / 13 * 3) this.dynamicIds[shape] = new Float32Array(b[shape].data.length / 13 * 3);
      const ids = this.dynamicIds[shape]; ids.fill(0, 0, n * 3);
      for (const r of ranges) { const c = code(r.code); for (let i = r.from[shape]; i < r.to[shape]; i++) ids.set(c, i * 3); }
      const attr = layer.geometry.getAttribute('iIdColor') as InstancedBufferAttribute | undefined;
      if (!attr || attr.array !== ids) layer.geometry.setAttribute('iIdColor', new InstancedBufferAttribute(ids, 3));
      else { attr.clearUpdateRanges(); attr.addUpdateRange(0, n * 3); attr.needsUpdate = true; }
    }
    // ------------------------------------------------------------- RGB pass (antialiased, like the twin)
    const three = this.instanced.renderer, view = { position: pose.position, quaternion: pose.quaternion, fov: optics.fov,
      aspect: opts.width / opts.height, near: optics.near, far: VIEW_FAR, viewport: null };
    // InstancedRenderer.render sets the viewport from its drawing-buffer size: keep it the image size.
    if (this.instanced.renderer.domElement.width !== opts.width || this.instanced.renderer.domElement.height !== opts.height)
      this.instanced.resize(opts.width, opts.height, 1);
    const rgbTarget = this.target('rgb', opts.width, opts.height, 4);
    three.setRenderTarget(rgbTarget);
    this.instanced.render(view, opts.night ? SKY_NIGHT : SKY_DAY, opts.night ? 1 : 0, 0);
    const rgb = new Uint8Array(opts.width * opts.height * 4);
    three.readRenderTargetPixels(rgbTarget, 0, 0, opts.width, opts.height, rgb);
    // ------------------------------------------------------------- instance-ID pass (no AA, same camera and geometry)
    let ids: Uint8Array | null = null;
    if (opts.ids) {
      const idTarget = this.target('ids', opts.width, opts.height, 0);
      const swapped: [Mesh, RawShaderMaterial][] = [];
      this.instanced.scene.traverse(o => {
        const m = o as Mesh;
        if (!m.isMesh) return;
        const material = m.material as RawShaderMaterial;
        swapped.push([m, material]);
        m.material = material === this.instanced.recessedMaterial ? this.idRecessed : this.idMaterial;
      });
      three.setRenderTarget(idTarget); three.setClearColor(0x000000, 1); three.clear();
      three.render(this.instanced.scene, this.instanced.camera);
      for (const [m, material] of swapped) m.material = material;
      ids = new Uint8Array(opts.width * opts.height * 4);
      three.readRenderTargetPixels(idTarget, 0, 0, opts.width, opts.height, ids);
    }
    three.setRenderTarget(null);
    const fy = (opts.height / 2) / Math.tan(optics.fov * Math.PI / 360);
    return { width: opts.width, height: opts.height, rgb, ids, instances, base, render_ms: performance.now() - started,
      camera: { kind: lens.kind, id: lens.id, position: pose.position, quaternion: pose.quaternion, fov_vertical_deg: optics.fov,
        horizontal_fov_rad: 2 * Math.atan(opts.width / 2 / fy), near: optics.near, far: VIEW_FAR,
        intrinsics: { fx: fy, fy, cx: opts.width / 2, cy: opts.height / 2, width: opts.width, height: opts.height, distortion: [0, 0, 0, 0, 0] },
        ...opticalAxesWorld(pose) } };
  }
}

/** ROS-world position and optical axes (x right, y down, z forward) of a Three.js camera pose (WebGL axes,
 * camera looks along local −Z with +Y up). WebGL (X, Y, Z) → ROS (X, −Z, Y). */
export function opticalAxesWorld(pose: Pose): { position_world: number[]; optical_axes_world: number[][] } {
  const [qx, qy, qz, qw] = pose.quaternion as [number, number, number, number];
  const rot = (v: [number, number, number]) => {        // rotate v by q
    const [vx, vy, vz] = v, ix = qw * vx + qy * vz - qz * vy, iy = qw * vy + qz * vx - qx * vz, iz = qw * vz + qx * vy - qy * vx, iw = -qx * vx - qy * vy - qz * vz;
    return [ix * qw + iw * -qx + iy * -qz - iz * -qy, iy * qw + iw * -qy + iz * -qx - ix * -qz, iz * qw + iw * -qz + ix * -qy - iy * -qx];
  };
  const ros = (g: number[]) => [g[0]!, -g[2]!, g[1]!];
  const [px, py, pz] = pose.position as [number, number, number];
  return { position_world: ros([px, py, pz]), optical_axes_world: [ros(rot([1, 0, 0])), ros(rot([0, -1, 0])), ros(rot([0, 0, -1]))] };
}
