import { Vec3 } from '../../src/math/vec3.js';
import { Mat4 } from '../../src/math/mat4.js';

/** Orbit camera: yaw and pitch around a target point at some distance. */
export class OrbitCamera {
  readonly target = new Vec3(0, 2, 0);
  yaw = 0.6;
  pitch = 0.45;
  distance = 18;
  fov = (50 * Math.PI) / 180;
  near = 0.1;
  far = 500;
  readonly position = new Vec3();
  readonly view = new Mat4();
  readonly proj = new Mat4();
  readonly viewProj = new Mat4();
  readonly invViewProj = new Mat4();

  set(target: Vec3, distance: number, yaw: number, pitch: number): void {
    this.target.copy(target);
    this.distance = distance;
    this.yaw = yaw;
    this.pitch = pitch;
  }

  orbit(dx: number, dy: number): void {
    this.yaw -= dx * 0.006;
    this.pitch = Math.max(-1.5, Math.min(1.5, this.pitch + dy * 0.006));
  }

  zoom(factor: number): void {
    this.distance = Math.max(1.5, Math.min(300, this.distance * factor));
  }

  /** Moves the target in the camera's screen plane. */
  pan(dx: number, dy: number): void {
    const s = this.distance * 0.0015;
    const right = new Vec3(Math.cos(this.yaw), 0, -Math.sin(this.yaw));
    const up = new Vec3(0, 1, 0);
    this.target.addScaled(right, -dx * s).addScaled(up, dy * s);
  }

  update(aspect: number): void {
    const cp = Math.cos(this.pitch);
    this.position.set(
      this.target.x + this.distance * cp * Math.sin(this.yaw),
      this.target.y + this.distance * Math.sin(this.pitch),
      this.target.z + this.distance * cp * Math.cos(this.yaw),
    );
    this.view.lookAt(this.position, this.target, new Vec3(0, 1, 0));
    this.proj.perspective(this.fov, aspect, this.near, this.far);
    this.viewProj.multiplyMatrices(this.proj, this.view);
    this.invViewProj.copy(this.viewProj).invert();
  }

  /** World-space ray through a pixel (in normalized device coordinates). */
  ray(ndcX: number, ndcY: number, origin: Vec3, dir: Vec3): void {
    const near = this.invViewProj.transformPoint(new Vec3(ndcX, ndcY, -1), new Vec3());
    const far = this.invViewProj.transformPoint(new Vec3(ndcX, ndcY, 1), new Vec3());
    origin.copy(near);
    dir.subVectors(far, near).normalize();
  }
}
