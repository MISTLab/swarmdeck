import assert from 'node:assert/strict';
import test from 'node:test';
import * as THREE from 'three';
import {
  buildTacticalGridMesh,
  createTacticalGridMaterial,
  TACTICAL_GRID_DEFAULTS
} from '../src/lib/components/map3d/tacticalGrid.ts';

test('tactical grid material initializes with correct default uniforms and states', () => {
  const material = createTacticalGridMaterial();
  assert.equal(material instanceof THREE.ShaderMaterial, true);
  assert.equal(material.transparent, true);
  assert.equal(material.depthWrite, false);
  assert.equal(material.depthTest, true);
  assert.equal(material.side, THREE.DoubleSide);
  assert.equal(material.polygonOffset, true);
  assert.equal(material.polygonOffsetFactor, -1);
  assert.equal(material.polygonOffsetUnits, -1);

  // Check uniform values match tactical defaults
  assert.equal(material.uniforms.uMajorStep.value, TACTICAL_GRID_DEFAULTS.majorStep);
  assert.equal(material.uniforms.uMinorStep.value, TACTICAL_GRID_DEFAULTS.minorStep);
  assert.equal(material.uniforms.uMinorOpacity.value, TACTICAL_GRID_DEFAULTS.minorOpacity);
  assert.equal(material.uniforms.uMajorOpacity.value, TACTICAL_GRID_DEFAULTS.majorOpacity);
  assert.equal(material.uniforms.uAxisOpacity.value, TACTICAL_GRID_DEFAULTS.axisOpacity);

  assert.equal(material.uniforms.uMinorColor.value.getHex(), TACTICAL_GRID_DEFAULTS.minorColor);
  assert.equal(material.uniforms.uMajorColor.value.getHex(), TACTICAL_GRID_DEFAULTS.majorColor);
  assert.equal(material.uniforms.uAxisColor.value.getHex(), TACTICAL_GRID_DEFAULTS.axisColor);

  material.dispose();
});

test('tactical grid material accepts custom steps, colors and opacities', () => {
  const custom = createTacticalGridMaterial({
    majorStep: 10,
    minorStep: 2,
    minorColor: 0x112233,
    minorOpacity: 0.4,
    majorColor: 0x445566,
    majorOpacity: 0.8,
    axisColor: 0x778899,
    axisOpacity: 0.95
  });

  assert.equal(custom.uniforms.uMajorStep.value, 10);
  assert.equal(custom.uniforms.uMinorStep.value, 2);
  assert.equal(custom.uniforms.uMinorColor.value.getHex(), 0x112233);
  assert.equal(custom.uniforms.uMinorOpacity.value, 0.4);
  assert.equal(custom.uniforms.uMajorColor.value.getHex(), 0x445566);
  assert.equal(custom.uniforms.uMajorOpacity.value, 0.8);
  assert.equal(custom.uniforms.uAxisColor.value.getHex(), 0x778899);
  assert.equal(custom.uniforms.uAxisOpacity.value, 0.95);

  custom.dispose();
});

test('tactical grid shader contains required derivatives, screen-space AA and sub-pixel fade', () => {
  const material = createTacticalGridMaterial();

  // Vertex shader centers grid on cameraPosition in XY and passes vWorldCoord
  assert.match(material.vertexShader, /cameraPosition\.xy/);
  assert.match(material.vertexShader, /vWorldCoord/);

  // Fragment shader uses fwidth and smoothstep for AA and density fade
  assert.match(material.fragmentShader, /fwidth\(minorCoord\)/);
  assert.match(material.fragmentShader, /fwidth\(majorCoord\)/);
  assert.match(material.fragmentShader, /fwidth\(vWorldCoord\)/);
  assert.match(material.fragmentShader, /minorFade/);
  assert.match(material.fragmentShader, /smoothstep\(0\.3,\s*1\.0,\s*minorDensity\)/);
  assert.match(material.fragmentShader, /smoothstep\(0\.1,\s*0\.5,\s*majorDensity\)/);

  material.dispose();
});

test('tactical grid density fade maths prevent grey sheets at high zoom and preserve close detail', () => {
  function smoothstep(min: number, max: number, x: number) {
    const t = Math.max(0, Math.min(1, (x - min) / (max - min)));
    return t * t * (3 - 2 * t);
  }

  // Minor lines fade between density 0.3 and 1.0 (sub-pixel)
  const minorFadeClose = 1.0 - smoothstep(0.3, 1.0, 0.2);
  assert.equal(minorFadeClose, 1.0); // Full visibility up close

  const minorFadeSubpixel = 1.0 - smoothstep(0.3, 1.0, 1.0);
  assert.equal(minorFadeSubpixel, 0.0); // Completely faded when subpixel

  // Major lines fade between density 0.1 and 0.5 so zoomed-out ground doesn't turn grey
  const majorFadeClose = 1.0 - smoothstep(0.1, 0.5, 0.05);
  assert.equal(majorFadeClose, 1.0); // Full visibility at tactical distance

  const majorFadeCrowded = 1.0 - smoothstep(0.1, 0.5, 0.5);
  assert.equal(majorFadeCrowded, 0.0); // Completely faded out when cells crowd

  // At distance 5000m top-down (approx 3.8m/px -> majorDensity ~ 0.77), major lines are 0 alpha
  const majorDensityAt5000m = 3.8 / 5.0; // 0.76
  const majorFadeAt5000m = 1.0 - smoothstep(0.1, 0.5, majorDensityAt5000m);
  assert.equal(majorFadeAt5000m, 0.0); // No grey sheet!
});

test('tactical grid mesh covers far plane with frustum culling disabled', () => {
  const mesh = buildTacticalGridMesh();

  assert.equal(mesh instanceof THREE.Mesh, true);
  assert.equal(mesh.frustumCulled, false);
  assert.equal(mesh.position.z, 0);

  const geo = mesh.geometry as THREE.PlaneGeometry;
  assert.equal(geo.parameters.width >= 40000, true);
  assert.equal(geo.parameters.height >= 40000, true);

  geo.dispose();
  (mesh.material as THREE.Material).dispose();
});
