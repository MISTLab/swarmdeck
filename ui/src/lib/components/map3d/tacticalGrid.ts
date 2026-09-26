import * as THREE from 'three';

export interface TacticalGridOptions {
  size?: number;
  majorStep?: number;
  minorStep?: number;
  minorColor?: number;
  minorOpacity?: number;
  majorColor?: number;
  majorOpacity?: number;
  axisColor?: number;
  axisOpacity?: number;
}

export const TACTICAL_GRID_DEFAULTS = {
  size: 100000,
  majorStep: 5,
  minorStep: 1,
  minorColor: 0x475569,
  minorOpacity: 0.65,
  majorColor: 0x64748b,
  majorOpacity: 0.9,
  axisColor: 0x38bdf8,
  axisOpacity: 0.9
} as const;

export function createTacticalGridMaterial(options: TacticalGridOptions = {}): THREE.ShaderMaterial {
  const majorStep = options.majorStep ?? TACTICAL_GRID_DEFAULTS.majorStep;
  const minorStep = options.minorStep ?? TACTICAL_GRID_DEFAULTS.minorStep;
  const minorColor = options.minorColor ?? TACTICAL_GRID_DEFAULTS.minorColor;
  const minorOpacity = options.minorOpacity ?? TACTICAL_GRID_DEFAULTS.minorOpacity;
  const majorColor = options.majorColor ?? TACTICAL_GRID_DEFAULTS.majorColor;
  const majorOpacity = options.majorOpacity ?? TACTICAL_GRID_DEFAULTS.majorOpacity;
  const axisColor = options.axisColor ?? TACTICAL_GRID_DEFAULTS.axisColor;
  const axisOpacity = options.axisOpacity ?? TACTICAL_GRID_DEFAULTS.axisOpacity;

  return new THREE.ShaderMaterial({
    side: THREE.DoubleSide,
    transparent: true,
    depthWrite: false,
    depthTest: true,
    polygonOffset: true,
    polygonOffsetFactor: -1,
    polygonOffsetUnits: -1,
    uniforms: {
      uMinorColor: { value: new THREE.Color(minorColor) },
      uMinorOpacity: { value: minorOpacity },
      uMajorColor: { value: new THREE.Color(majorColor) },
      uMajorOpacity: { value: majorOpacity },
      uAxisColor: { value: new THREE.Color(axisColor) },
      uAxisOpacity: { value: axisOpacity },
      uMinorStep: { value: minorStep },
      uMajorStep: { value: majorStep }
    },
    vertexShader: `
      varying vec2 vWorldCoord;

      void main() {
        vec4 worldPos = modelMatrix * vec4(position, 1.0);
        worldPos.xy += cameraPosition.xy;
        vWorldCoord = worldPos.xy;
        gl_Position = projectionMatrix * viewMatrix * worldPos;
      }
    `,
    fragmentShader: `
      varying vec2 vWorldCoord;

      uniform vec3 uMinorColor;
      uniform float uMinorOpacity;
      uniform vec3 uMajorColor;
      uniform float uMajorOpacity;
      uniform vec3 uAxisColor;
      uniform float uAxisOpacity;
      uniform float uMinorStep;
      uniform float uMajorStep;

      void main() {
        // Axis crosshairs (x = 0 and y = 0)
        vec2 axisDeriv = max(fwidth(vWorldCoord), vec2(0.00001));
        vec2 axisDist = abs(vWorldCoord);
        vec2 axisLine = axisDist / axisDeriv;
        float axisAlpha = 1.0 - smoothstep(0.0, 1.0, min(axisLine.x, axisLine.y));

        // Major grid lines
        vec2 majorCoord = vWorldCoord / uMajorStep;
        vec2 majorDeriv = max(fwidth(majorCoord), vec2(0.00001));
        vec2 majorDist = abs(fract(majorCoord - 0.5) - 0.5);
        vec2 majorLine = majorDist / majorDeriv;
        float majorAlpha = 1.0 - smoothstep(0.0, 1.0, min(majorLine.x, majorLine.y));
        float majorDensity = max(majorDeriv.x, majorDeriv.y);
        majorAlpha *= 1.0 - smoothstep(0.1, 0.5, majorDensity);

        // Minor grid lines
        vec2 minorCoord = vWorldCoord / uMinorStep;
        vec2 minorDeriv = max(fwidth(minorCoord), vec2(0.00001));
        vec2 minorDist = abs(fract(minorCoord - 0.5) - 0.5);
        vec2 minorLine = minorDist / minorDeriv;
        float minorAlpha = 1.0 - smoothstep(0.0, 1.0, min(minorLine.x, minorLine.y));
        // Fade minor lines only when they become sub-pixel to prevent noise
        float minorDensity = max(minorDeriv.x, minorDeriv.y);
        float minorFade = 1.0 - smoothstep(0.3, 1.0, minorDensity);

        float aAxis = axisAlpha * uAxisOpacity;
        float aMajor = majorAlpha * uMajorOpacity;
        float aMinor = minorAlpha * uMinorOpacity * minorFade;

        vec3 col = uMinorColor;
        float a = aMinor;

        if (aMajor > 0.0) {
          float nextA = aMajor + a * (1.0 - aMajor);
          col = (uMajorColor * aMajor + col * a * (1.0 - aMajor)) / max(nextA, 0.00001);
          a = nextA;
        }

        if (aAxis > 0.0) {
          float nextA = aAxis + a * (1.0 - aAxis);
          col = (uAxisColor * aAxis + col * a * (1.0 - aAxis)) / max(nextA, 0.00001);
          a = nextA;
        }

        if (a <= 0.0) discard;

        gl_FragColor = vec4(col, a);
        #include <tonemapping_fragment>
        #include <colorspace_fragment>
      }
    `
  });
}

export function buildTacticalGridMesh(options: TacticalGridOptions = {}): THREE.Mesh {
  const size = options.size ?? TACTICAL_GRID_DEFAULTS.size;
  const geometry = new THREE.PlaneGeometry(size, size, 1, 1);
  const material = createTacticalGridMaterial(options);
  const mesh = new THREE.Mesh(geometry, material);
  mesh.frustumCulled = false;
  mesh.position.set(0, 0, 0);
  return mesh;
}
