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
  assert.match(material.fragmentShader, /smoothstep\(0\.1,\s*0\.5,\s*minorDensity\)/);

  material.dispose();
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
