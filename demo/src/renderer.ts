// A small WebGL2 renderer: instanced meshes with a directional light and a
// shadow map, plus a line pass for debug drawing.

import { Mat4 } from '../../src/math/mat4.js';
import { Vec3 } from '../../src/math/vec3.js';
import type { MeshData } from './meshes.js';

const MESH_VS = `#version 300 es
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec4 aM0;
layout(location = 3) in vec4 aM1;
layout(location = 4) in vec4 aM2;
layout(location = 5) in vec4 aM3;
layout(location = 6) in vec3 aColor;
uniform mat4 uViewProj;
uniform mat4 uLightViewProj;
out vec3 vNormal;
out vec3 vColor;
out vec3 vWorld;
out vec4 vLightPos;
void main() {
  mat4 model = mat4(aM0, aM1, aM2, aM3);
  vec4 world = model * vec4(aPos, 1.0);
  mat3 nm = transpose(inverse(mat3(model)));
  vNormal = normalize(nm * aNormal);
  vColor = aColor;
  vWorld = world.xyz;
  vLightPos = uLightViewProj * world;
  gl_Position = uViewProj * world;
}`;

const MESH_FS = `#version 300 es
precision highp float;
precision highp sampler2DShadow;
in vec3 vNormal;
in vec3 vColor;
in vec3 vWorld;
in vec4 vLightPos;
uniform vec3 uLightDir;
uniform vec3 uCameraPos;
uniform sampler2DShadow uShadow;
uniform float uShadowOn;
uniform float uTexel;
out vec4 outColor;
float shadowFactor(vec3 n) {
  vec3 p = vLightPos.xyz / vLightPos.w * 0.5 + 0.5;
  if (p.x < 0.0 || p.x > 1.0 || p.y < 0.0 || p.y > 1.0 || p.z > 1.0) return 1.0;
  float bias = max(0.0015 * (1.0 - dot(n, -uLightDir)), 0.0005);
  float s = 0.0;
  for (int y = -1; y <= 1; y++) {
    for (int x = -1; x <= 1; x++) {
      s += texture(uShadow, vec3(p.xy + vec2(x, y) * uTexel, p.z - bias));
    }
  }
  return s / 9.0;
}
void main() {
  vec3 n = normalize(vNormal);
  if (!gl_FrontFacing) n = -n;
  vec3 l = -uLightDir;
  float diff = max(dot(n, l), 0.0);
  float sh = uShadowOn > 0.5 ? shadowFactor(n) : 1.0;
  vec3 v = normalize(uCameraPos - vWorld);
  vec3 h = normalize(l + v);
  float spec = pow(max(dot(n, h), 0.0), 32.0) * 0.25;
  float hemi = 0.5 + 0.5 * n.y;
  vec3 ambient = vColor * mix(vec3(0.18, 0.17, 0.16), vec3(0.32, 0.34, 0.38), hemi);
  vec3 color = ambient + vColor * diff * 0.85 * sh + vec3(spec) * sh;
  // Light distance fog.
  float d = length(uCameraPos - vWorld);
  float fog = clamp((d - 60.0) / 140.0, 0.0, 1.0);
  color = mix(color, vec3(0.62, 0.68, 0.74), fog);
  outColor = vec4(pow(color, vec3(1.0 / 2.2)), 1.0);
}`;

const DEPTH_VS = `#version 300 es
layout(location = 0) in vec3 aPos;
layout(location = 2) in vec4 aM0;
layout(location = 3) in vec4 aM1;
layout(location = 4) in vec4 aM2;
layout(location = 5) in vec4 aM3;
uniform mat4 uLightViewProj;
void main() {
  mat4 model = mat4(aM0, aM1, aM2, aM3);
  gl_Position = uLightViewProj * model * vec4(aPos, 1.0);
}`;

const DEPTH_FS = `#version 300 es
precision highp float;
void main() {}`;

const LINE_VS = `#version 300 es
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aColor;
uniform mat4 uViewProj;
out vec3 vColor;
void main() {
  vColor = aColor;
  gl_Position = uViewProj * vec4(aPos, 1.0);
}`;

const LINE_FS = `#version 300 es
precision highp float;
in vec3 vColor;
out vec4 outColor;
void main() { outColor = vec4(vColor, 1.0); }`;

function compile(gl: WebGL2RenderingContext, vs: string, fs: string): WebGLProgram {
  const make = (type: number, src: string): WebGLShader => {
    const s = gl.createShader(type)!;
    gl.shaderSource(s, src);
    gl.compileShader(s);
    if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s) ?? 'shader error');
    return s;
  };
  const p = gl.createProgram()!;
  gl.attachShader(p, make(gl.VERTEX_SHADER, vs));
  gl.attachShader(p, make(gl.FRAGMENT_SHADER, fs));
  gl.linkProgram(p);
  if (!gl.getProgramParameter(p, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(p) ?? 'link error');
  return p;
}

/** A mesh on the GPU plus a growable per-instance buffer (16 floats matrix + 3 color). */
export class GpuMesh {
  readonly vao: WebGLVertexArrayObject;
  readonly indexCount: number;
  private readonly instanceBuffer: WebGLBuffer;
  private instanceData = new Float32Array(19 * 64);
  instanceCount = 0;

  constructor(private readonly gl: WebGL2RenderingContext, data: MeshData) {
    this.vao = gl.createVertexArray()!;
    gl.bindVertexArray(this.vao);
    const vb = gl.createBuffer()!;
    gl.bindBuffer(gl.ARRAY_BUFFER, vb);
    gl.bufferData(gl.ARRAY_BUFFER, data.vertices, gl.STATIC_DRAW);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 24, 0);
    gl.enableVertexAttribArray(1);
    gl.vertexAttribPointer(1, 3, gl.FLOAT, false, 24, 12);
    const ib = gl.createBuffer()!;
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, ib);
    gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, data.indices, gl.STATIC_DRAW);
    this.indexCount = data.indices.length;
    this.instanceBuffer = gl.createBuffer()!;
    gl.bindBuffer(gl.ARRAY_BUFFER, this.instanceBuffer);
    for (let k = 0; k < 4; k++) {
      gl.enableVertexAttribArray(2 + k);
      gl.vertexAttribPointer(2 + k, 4, gl.FLOAT, false, 76, k * 16);
      gl.vertexAttribDivisor(2 + k, 1);
    }
    gl.enableVertexAttribArray(6);
    gl.vertexAttribPointer(6, 3, gl.FLOAT, false, 76, 64);
    gl.vertexAttribDivisor(6, 1);
    gl.bindVertexArray(null);
  }

  begin(): void {
    this.instanceCount = 0;
  }

  add(m: Mat4, r: number, g: number, b: number): void {
    const need = (this.instanceCount + 1) * 19;
    if (need > this.instanceData.length) {
      const grown = new Float32Array(this.instanceData.length * 2);
      grown.set(this.instanceData);
      this.instanceData = grown;
    }
    const o = this.instanceCount * 19;
    const d = this.instanceData;
    for (let i = 0; i < 16; i++) d[o + i] = m.e[i];
    d[o + 16] = r;
    d[o + 17] = g;
    d[o + 18] = b;
    this.instanceCount++;
  }

  upload(): void {
    const gl = this.gl;
    gl.bindBuffer(gl.ARRAY_BUFFER, this.instanceBuffer);
    gl.bufferData(gl.ARRAY_BUFFER, this.instanceData.subarray(0, this.instanceCount * 19), gl.DYNAMIC_DRAW);
  }

  draw(): void {
    if (this.instanceCount === 0) return;
    const gl = this.gl;
    gl.bindVertexArray(this.vao);
    gl.drawElementsInstanced(gl.TRIANGLES, this.indexCount, gl.UNSIGNED_INT, 0, this.instanceCount);
  }
}

const SHADOW_SIZE = 2048;

export class Renderer {
  readonly gl: WebGL2RenderingContext;
  private readonly meshProgram: WebGLProgram;
  private readonly depthProgram: WebGLProgram;
  private readonly lineProgram: WebGLProgram;
  private readonly shadowFbo: WebGLFramebuffer;
  private readonly shadowTex: WebGLTexture;
  private readonly lineVao: WebGLVertexArrayObject;
  private readonly lineBuffer: WebGLBuffer;
  private lineData = new Float32Array(6 * 2048);
  private lineCount = 0;
  readonly lightDir = new Vec3(0.55, -1, -0.15).normalize();
  shadows = true;
  private readonly lightViewProj = new Mat4();
  private readonly uniforms: Record<string, WebGLUniformLocation | null> = {};

  constructor(readonly canvas: HTMLCanvasElement) {
    const gl = canvas.getContext('webgl2', { antialias: true });
    if (!gl) throw new Error('WebGL2 is not available');
    this.gl = gl;
    this.meshProgram = compile(gl, MESH_VS, MESH_FS);
    this.depthProgram = compile(gl, DEPTH_VS, DEPTH_FS);
    this.lineProgram = compile(gl, LINE_VS, LINE_FS);
    for (const name of ['uViewProj', 'uLightViewProj', 'uLightDir', 'uCameraPos', 'uShadow', 'uShadowOn', 'uTexel']) {
      this.uniforms['mesh.' + name] = gl.getUniformLocation(this.meshProgram, name);
    }
    this.uniforms['depth.uLightViewProj'] = gl.getUniformLocation(this.depthProgram, 'uLightViewProj');
    this.uniforms['line.uViewProj'] = gl.getUniformLocation(this.lineProgram, 'uViewProj');

    this.shadowTex = gl.createTexture()!;
    gl.bindTexture(gl.TEXTURE_2D, this.shadowTex);
    gl.texStorage2D(gl.TEXTURE_2D, 1, gl.DEPTH_COMPONENT24, SHADOW_SIZE, SHADOW_SIZE);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_COMPARE_MODE, gl.COMPARE_REF_TO_TEXTURE);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_COMPARE_FUNC, gl.LEQUAL);
    this.shadowFbo = gl.createFramebuffer()!;
    gl.bindFramebuffer(gl.FRAMEBUFFER, this.shadowFbo);
    gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.DEPTH_ATTACHMENT, gl.TEXTURE_2D, this.shadowTex, 0);
    // Depth only: no color output.
    gl.drawBuffers([gl.NONE]);
    gl.readBuffer(gl.NONE);
    const status = gl.checkFramebufferStatus(gl.FRAMEBUFFER);
    if (status !== gl.FRAMEBUFFER_COMPLETE) console.warn('shadow framebuffer incomplete: 0x' + status.toString(16));
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);

    this.lineVao = gl.createVertexArray()!;
    gl.bindVertexArray(this.lineVao);
    this.lineBuffer = gl.createBuffer()!;
    gl.bindBuffer(gl.ARRAY_BUFFER, this.lineBuffer);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 24, 0);
    gl.enableVertexAttribArray(1);
    gl.vertexAttribPointer(1, 3, gl.FLOAT, false, 24, 12);
    gl.bindVertexArray(null);
  }

  createMesh(data: MeshData): GpuMesh {
    return new GpuMesh(this.gl, data);
  }

  resize(): void {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = Math.floor(this.canvas.clientWidth * dpr);
    const h = Math.floor(this.canvas.clientHeight * dpr);
    if (this.canvas.width !== w || this.canvas.height !== h) {
      this.canvas.width = w;
      this.canvas.height = h;
    }
  }

  // ---- debug lines ----

  beginLines(): void {
    this.lineCount = 0;
  }

  line(a: Vec3, b: Vec3, r: number, g: number, bl: number): void {
    const need = (this.lineCount + 1) * 12;
    if (need > this.lineData.length) {
      const grown = new Float32Array(this.lineData.length * 2);
      grown.set(this.lineData);
      this.lineData = grown;
    }
    const d = this.lineData;
    const o = this.lineCount * 12;
    d[o] = a.x; d[o + 1] = a.y; d[o + 2] = a.z; d[o + 3] = r; d[o + 4] = g; d[o + 5] = bl;
    d[o + 6] = b.x; d[o + 7] = b.y; d[o + 8] = b.z; d[o + 9] = r; d[o + 10] = g; d[o + 11] = bl;
    this.lineCount++;
  }

  // ---- frame ----

  /**
   * Draws one frame. `focus` is the point the shadow map is centered on
   * and `radius` the half size of the area it covers.
   */
  render(meshes: GpuMesh[], viewProj: Mat4, cameraPos: Vec3, focus: Vec3, radius: number): void {
    const gl = this.gl;
    for (const m of meshes) m.upload();

    // Light matrices: orthographic box around the focus point.
    const eye = focus.clone().addScaled(this.lightDir, -radius * 2);
    const up = Math.abs(this.lightDir.y) > 0.99 ? new Vec3(1, 0, 0) : new Vec3(0, 1, 0);
    const lightView = new Mat4().lookAt(eye, focus, up);
    const lightProj = new Mat4().orthographic(-radius, radius, -radius, radius, 0.1, radius * 4);
    this.lightViewProj.multiplyMatrices(lightProj, lightView);

    gl.enable(gl.DEPTH_TEST);
    gl.disable(gl.CULL_FACE);
    if (this.shadows) {
      // The shadow texture must not stay bound for sampling while we render into it.
      gl.activeTexture(gl.TEXTURE0);
      gl.bindTexture(gl.TEXTURE_2D, null);
      gl.bindFramebuffer(gl.FRAMEBUFFER, this.shadowFbo);
      gl.viewport(0, 0, SHADOW_SIZE, SHADOW_SIZE);
      gl.clear(gl.DEPTH_BUFFER_BIT);
      gl.useProgram(this.depthProgram);
      gl.uniformMatrix4fv(this.uniforms['depth.uLightViewProj'], false, this.lightViewProj.toFloat32());
      gl.enable(gl.POLYGON_OFFSET_FILL);
      gl.polygonOffset(2, 4);
      for (const m of meshes) m.draw();
      gl.disable(gl.POLYGON_OFFSET_FILL);
      gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    }

    gl.viewport(0, 0, this.canvas.width, this.canvas.height);
    gl.clearColor(0.62, 0.68, 0.74, 1);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.useProgram(this.meshProgram);
    const u = this.uniforms;
    gl.uniformMatrix4fv(u['mesh.uViewProj'], false, viewProj.toFloat32());
    gl.uniformMatrix4fv(u['mesh.uLightViewProj'], false, this.lightViewProj.toFloat32());
    gl.uniform3f(u['mesh.uLightDir'], this.lightDir.x, this.lightDir.y, this.lightDir.z);
    gl.uniform3f(u['mesh.uCameraPos'], cameraPos.x, cameraPos.y, cameraPos.z);
    gl.uniform1f(u['mesh.uShadowOn'], this.shadows ? 1 : 0);
    gl.uniform1f(u['mesh.uTexel'], 1 / SHADOW_SIZE);
    gl.activeTexture(gl.TEXTURE0);
    gl.bindTexture(gl.TEXTURE_2D, this.shadowTex);
    gl.uniform1i(u['mesh.uShadow'], 0);
    for (const m of meshes) m.draw();

    if (this.lineCount > 0) {
      gl.useProgram(this.lineProgram);
      gl.uniformMatrix4fv(u['line.uViewProj'], false, viewProj.toFloat32());
      gl.bindVertexArray(this.lineVao);
      gl.bindBuffer(gl.ARRAY_BUFFER, this.lineBuffer);
      gl.bufferData(gl.ARRAY_BUFFER, this.lineData.subarray(0, this.lineCount * 12), gl.DYNAMIC_DRAW);
      gl.disable(gl.DEPTH_TEST);
      gl.drawArrays(gl.LINES, 0, this.lineCount * 2);
      gl.enable(gl.DEPTH_TEST);
    }
    gl.bindVertexArray(null);
  }
}
