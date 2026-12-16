// SPDX-License-Identifier: MIT
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import createApexCloud from './apexcloud_web.js';

const $ = (id) => document.getElementById(id);
const num = (id) => Number($(id).value);
const status = (text, isError = false) => { $('status').textContent = text; $('status').classList.toggle('error', isError); };
const yieldToBrowser = () => new Promise((resolve) => setTimeout(resolve, 20));
const METHOD_NAMES = { icp: 'Point-to-point ICP', point_to_plane: 'Point-to-plane ICP', gicp: 'GICP', vgicp: 'VGICP', ndt: 'NDT' };

// ---------- 3D view ----------
const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
const container = $('canvas');
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(window.devicePixelRatio);
container.appendChild(renderer.domElement);
const scene = new THREE.Scene();
const camera = new THREE.PerspectiveCamera(50, 1, 0.01, 10000);
camera.up.set(0, 0, 1);  // point clouds are z-up
const controls = new OrbitControls(camera, renderer.domElement);
const layers = { target: null, source: null, aligned: null };
const colours = { target: '--target', source: '--source', aligned: '--aligned' };

function resize() {
  const w = container.clientWidth, h = container.clientHeight;
  renderer.setSize(w, h, false); camera.aspect = w / Math.max(h, 1); camera.updateProjectionMatrix();
}
function setLayer(name, xyz) {
  if (layers[name]) { scene.remove(layers[name]); layers[name].geometry.dispose(); layers[name].material.dispose(); layers[name] = null; }
  if (!xyz || xyz.length === 0) return;
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.BufferAttribute(xyz, 3));
  geometry.computeBoundingSphere();
  const material = new THREE.PointsMaterial({ color: new THREE.Color(css(colours[name])), size: 2, sizeAttenuation: false });
  layers[name] = new THREE.Points(geometry, material);
  layers[name].visible = $('show-' + name).checked;
  scene.add(layers[name]);
}
function frame() {
  const sphere = layers.target?.geometry.boundingSphere || layers.source?.geometry.boundingSphere;
  if (!sphere) return;
  controls.target.copy(sphere.center);
  camera.position.copy(sphere.center).add(new THREE.Vector3(1.2, -1.6, 1.0).multiplyScalar(sphere.radius));
  camera.near = sphere.radius / 1000; camera.far = sphere.radius * 100; camera.updateProjectionMatrix();
  controls.update();
}
function recolour() {
  scene.background = new THREE.Color(css('--canvas'));
  for (const name of Object.keys(layers)) if (layers[name]) layers[name].material.color = new THREE.Color(css(colours[name]));
}
for (const name of Object.keys(layers)) $('show-' + name).addEventListener('change', (e) => { if (layers[name]) layers[name].visible = e.target.checked; });
window.matchMedia('(prefers-color-scheme: dark)').addEventListener('change', recolour);
new ResizeObserver(resize).observe(container);
resize(); recolour();
renderer.setAnimationLoop(() => { controls.update(); renderer.render(scene, camera); });

// ---------- build information ----------
async function showBuild(module) {
  const parts = [`ApexCloud ${module.version()}`];
  try {
    const info = await (await fetch('build-info.json', { cache: 'no-store' })).json();
    if (info.commit) parts.push(`commit <a href="https://github.com/rsasaki0109/ApexCloud/commit/${info.commit}">${info.commit.slice(0, 7)}</a>`);
    if (info.emscripten) parts.push(`Emscripten ${info.emscripten}`);
    if (info.tests) {
      const t = info.tests, ok = t.failed === 0;
      parts.push(`<span class="${ok ? 'ok' : 'bad'}">WebAssembly test suite: ${t.passed}/${t.total} passed</span>` +
        (ok ? '' : ` (failed: ${t.failed_names.join(', ')})`));
    }
  } catch { parts.push('local build'); }
  $('build').innerHTML = parts.join(' · ');
}

// ---------- results ----------
const fmt = (v, digits) => (v === undefined || v === null ? '–' : Number(v).toFixed(digits));
function addRow(method, r) {
  const tr = document.createElement('tr');
  const hasTruth = r.rotation_error !== undefined;
  const rotDeg = hasTruth ? r.rotation_error * 180 / Math.PI : undefined;
  const pass = hasTruth && rotDeg <= num('max-rot') && r.translation_error <= num('max-trans');
  const cells = [METHOD_NAMES[method], fmt(r.ms, 1), r.iterations, r.converged ? 'yes' : 'no', fmt(r.fitness, 3),
    fmt(r.rmse, 4), fmt(rotDeg, 4), fmt(r.translation_error, 4), hasTruth ? (pass ? 'pass' : 'fail') : '–'];
  cells.forEach((text, i) => {
    const td = document.createElement('td'); td.textContent = text;
    if (i === cells.length - 1 && hasTruth) td.className = pass ? 'pass' : 'fail';
    tr.appendChild(td);
  });
  $('rows').prepend(tr);
  return pass;
}

// ---------- actions ----------
const module = await createApexCloud();
showBuild(module);
const buttons = [...document.querySelectorAll('button'), ...document.querySelectorAll('input[type=file]')];
async function busy(text, fn) {
  buttons.forEach((b) => { b.disabled = true; });
  status(text);
  await yieldToBrowser();
  try { await fn(); } catch (e) { status(String(e.message || e), true); }
  finally { buttons.forEach((b) => { b.disabled = false; }); }
}
function check(result) { if (result && result.error) throw new Error(result.error); return result; }
function refresh({ aligned = false, reframe = false } = {}) {
  setLayer('target', module.points('target', false));
  setLayer('source', module.points('source', false));
  setLayer('aligned', aligned ? module.points('source', true) : null);
  if (reframe) frame();
}
function perturb() {
  const r = check(module.perturb(num('rx'), num('ry'), num('rz'), num('tx'), num('ty'), num('tz'), num('noise'), num('keep'), num('seed') >>> 0));
  refresh();
  return r;
}
async function loadFile(role, file) {
  const path = '/' + role + (file.name.toLowerCase().endsWith('.pcd') ? '.pcd' : '.ply');
  module.FS.writeFile(path, new Uint8Array(await file.arrayBuffer()));
  const r = check(module.load(role, path));
  module.FS.unlink(path);
  return r;
}
function runOne(method) {
  return check(module.run(method, num('distance'), num('resolution'), Number($('neighbors').value), num('iterations')));
}

$('synthetic').addEventListener('click', () => busy('Generating…', async () => {
  const t = module.synthetic();
  const s = perturb();
  refresh({ reframe: true });
  status(`Synthetic target: ${t.points} points; source: ${s.points} points with a known motion.`);
}));
$('target-file').addEventListener('change', (e) => busy('Reading target…', async () => {
  const file = e.target.files[0]; if (!file) return;
  const r = await loadFile('target', file); e.target.value = '';
  refresh({ reframe: true });
  status(`Target: ${r.points} points from ${file.name}` + (r.dropped ? ` (${r.dropped} non-finite dropped)` : '') + '. Now make or load a source.');
}));
$('source-file').addEventListener('change', (e) => busy('Reading source…', async () => {
  const file = e.target.files[0]; if (!file) return;
  const r = await loadFile('source', file); e.target.value = '';
  refresh({ reframe: true });
  status(`Source: ${r.points} points from ${file.name}; no ground truth, so errors stay blank.`);
}));
$('target-downsample').addEventListener('click', () => busy('Filtering…', async () => {
  const r = check(module.downsample('target', num('target-leaf')));
  refresh();
  status(`Target voxel filter: ${r.before} → ${r.after} points. Make the source again to keep the truth consistent.`);
}));
$('perturb').addEventListener('click', () => busy('Moving…', async () => {
  const r = perturb();
  status(`Source: ${r.points} points, moved by the motion above.`);
}));
$('run').addEventListener('click', () => busy('Registering…', async () => {
  const method = $('method').value;
  const r = runOne(method);
  addRow(method, r);
  refresh({ aligned: true });
  status(`${METHOD_NAMES[method]}: ${r.iterations} iterations in ${fmt(r.ms, 1)} ms.`);
}));
$('verify').addEventListener('click', () => busy('Verifying…', async () => {
  let passed = 0, total = 0;
  for (const method of ['icp', 'point_to_plane', 'gicp', 'vgicp', 'ndt']) {
    status(`Verifying: ${METHOD_NAMES[method]}…`); await yieldToBrowser();
    const r = runOne(method);
    total += 1; if (addRow(method, r)) passed += 1;
  }
  refresh({ aligned: true });
  status(`Verification: ${passed}/${total} methods within the thresholds` + (passed < total ? '; a local method can miss a large motion, so try a smaller one.' : '.'));
}));

// Start with the synthetic scene so the page shows something useful at once.
$('synthetic').click();
