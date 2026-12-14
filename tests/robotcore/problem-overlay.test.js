/**
 * The problem overlay: which problems belong to which part, how parts are
 * coloured and faded, the labels and markers, the hover tooltip, and that
 * clear() puts every material back. Runs on robotBuilder's bad arm example.
 */
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync, readdirSync, statSync } from 'node:fs';
import { join, relative, dirname } from 'node:path';
import { fileURLToPath } from 'node:url';
import { DOMParser, parseHTML } from 'linkedom';
import * as THREE from 'three';

globalThis.DOMParser = DOMParser;
const probe = new DOMParser().parseFromString('<a/>', 'text/xml');
globalThis.Document ??= probe.constructor;
globalThis.Element ??= probe.documentElement.constructor;
globalThis.ProgressEvent ??= class extends Event {
    constructor(type, init = {}) { super(type); Object.assign(this, init); }
};

const { buildReport } = await import('../../src/robotcore/ProblemReport.js');
const { ModelLoaderFactory } = await import('../../src/loaders/ModelLoaderFactory.js');
const hints = await import('../../src/robotcore/ProblemHints.js');
const { ProblemOverlay, ownVisualMeshes, OVERLAY_COLORS } = await import('../../src/robotcore/ProblemOverlay.js');

const HERE = dirname(fileURLToPath(import.meta.url));
const FIXTURES = join(HERE, '../fixtures/robotcore');
const URDF_PATH = 'rover/werobot_bad_arm.urdf';

function fileMapOf(dir) {
    const walk = d => readdirSync(d).flatMap(n => statSync(join(d, n)).isDirectory() ? walk(join(d, n)) : [join(d, n)]);
    const map = new Map();
    for (const p of walk(dir)) map.set(relative(FIXTURES, p), new File([readFileSync(p)], p.split('/').pop()));
    return map;
}

async function loadBadArm() {
    const urdf = readFileSync(join(FIXTURES, URDF_PATH), 'utf8');
    const fileMap = fileMapOf(join(FIXTURES, 'rover'));
    const model = await ModelLoaderFactory.loadModel('urdf', urdf, URDF_PATH, fileMap);
    const deadline = Date.now() + 3000;
    while (Date.now() < deadline) {
        let pending = 0;
        model.threeObject.traverse(o => { if ((o.isURDFVisual || o.isURDFCollider) && o.children.length === 0) pending++; });
        if (pending === 0) break;
        await new Promise(r => setTimeout(r, 50));
    }
    model.threeObject.updateMatrixWorld(true);
    const report = await buildReport({ urdfText: urdf, model, fileMap, urdfPath: URDF_PATH });
    return { model, report };
}

function makeScene() {
    const { document } = parseHTML('<html><body><div id="canvas-container"><canvas id="canvas"></canvas></div></body></html>');
    const canvas = document.getElementById('canvas');
    Object.defineProperty(canvas, 'clientWidth', { value: 800 });
    Object.defineProperty(canvas, 'clientHeight', { value: 600 });
    canvas.getBoundingClientRect = () => ({ left: 0, top: 0, width: 800, height: 600 });
    const camera = new THREE.PerspectiveCamera(50, 800 / 600, 0.01, 1000);
    const scene = new THREE.Scene();
    let redraws = 0;
    const sceneManager = { canvas, camera, scene, redraw: () => { redraws++; } };
    return { document, sceneManager, redraws: () => redraws };
}

const { model, report } = await loadBadArm();
const codesOf = issues => issues.map(i => i.code).sort();

test('the bad arm has its nine mistakes', () => {
    assert.deepEqual(report.counts, { error: 2, warning: 5, info: 2 });
});

test('every problem the checks can report has a fix hint', () => {
    const src = ['URDFChecker.js', 'GeometryChecks.js']
        .map(f => readFileSync(join(HERE, '../../src/robotcore', f), 'utf8')).join('\n');
    const codes = [...src.matchAll(/add\('(?:error|warning|info)', '([a-z-]+)'/g)].map(m => m[1]);
    assert.ok(codes.length > 50);
    for (const code of new Set(codes)) assert.ok(hints.FIX_HINTS[code], `no fix hint for ${code}`);
    assert.match(hints.fixHint({ code: 'scale-too-large' }), /0\.001/);
});

test('problems are matched to the parts they belong to', () => {
    assert.deepEqual(codesOf(hints.issuesForLink(report, 'upper_arm')),
        ['com-outside-geometry', 'joint-limits-reversed']);
    assert.deepEqual(codesOf(hints.issuesForLink(report, 'forearm')), ['inertia-vs-size']);
    assert.deepEqual(codesOf(hints.issuesForLink(report, 'camera_link')), ['scale-too-large']);
    assert.deepEqual(codesOf(hints.issuesForLink(report, 'left_finger')), ['collision-overlap']);
    assert.deepEqual(codesOf(hints.issuesForLink(report, 'right_finger')), ['collision-overlap']);
    assert.deepEqual(hints.issuesForLink(report, 'gripper_link'), []);
    assert.deepEqual(codesOf(hints.issuesForJoint(report, 'shoulder_pitch_joint')), ['joint-limits-reversed']);
    assert.deepEqual(codesOf(hints.unplacedIssues(report)), ['transmission-missing-joint']);
    // errors come first
    assert.equal(hints.issuesForLink(report, 'upper_arm')[0].severity, 'error');
});

test('a picked mesh is traced back to its own link, not the moving parent', () => {
    const cameraMesh = ownVisualMeshes(model.links.get('camera_link').threeObject)[0];
    assert.ok(cameraMesh);
    assert.equal(hints.linkNameOf(cameraMesh), 'camera_link');
});

test('the tooltip lists each problem with its severity and fix', () => {
    const { document } = parseHTML('<html><body></body></html>');
    const el = hints.buildTooltip(document, 'upper_arm', hints.issuesForLink(report, 'upper_arm'));
    const items = el.querySelectorAll('.rc-tip-item');
    assert.equal(el.querySelector('.rc-tip-title').textContent, 'upper_arm');
    assert.equal(items.length, 2);
    assert.match(items[0].querySelector('.rc-tip-sev').textContent, /Error/);
    assert.match(items[0].querySelector('.rc-tip-msg').textContent, /lower limit above its upper limit/);
    assert.match(items[0].querySelector('.rc-tip-fix').textContent, /^Fix: Swap lower and upper/);
    assert.match(items[1].querySelector('.rc-tip-sev').textContent, /Warning/);
    const empty = hints.buildTooltip(document, 'gripper_link', []);
    assert.match(empty.textContent, /No problems/);
});

test('problem parts glow, the rest fades, and clear() restores every material', () => {
    const { document, sceneManager } = makeScene();
    const before = new Map();
    model.threeObject.traverse(o => { if (o.isMesh) before.set(o, o.material); });

    const overlay = new ProblemOverlay({ sceneManager, doc: document });
    overlay.show(model, report, { dim: true, labels: true });

    const upper = ownVisualMeshes(model.links.get('upper_arm').threeObject)[0];
    assert.ok(upper.material.isMeshPhongMaterial);
    assert.equal(upper.material.emissive.getHex(), OVERLAY_COLORS.error);
    const forearm = ownVisualMeshes(model.links.get('forearm').threeObject)[0];
    assert.equal(forearm.material.emissive.getHex(), OVERLAY_COLORS.warning);
    const shoulder = ownVisualMeshes(model.links.get('shoulder_link').threeObject)[0];
    assert.equal(shoulder.material.emissive.getHex(), OVERLAY_COLORS.info);
    const gripper = ownVisualMeshes(model.links.get('gripper_link').threeObject)[0];
    assert.ok(gripper.material.transparent && gripper.material.opacity < 0.3, 'healthy parts fade');
    const camera = ownVisualMeshes(model.links.get('camera_link').threeObject)[0];
    assert.ok(camera.material.transparent && camera.material.opacity < 0.3, 'a 60 m mesh is see-through');

    // the glow pulses
    const a = upper.material.emissiveIntensity;
    overlay.tick(0); const b = upper.material.emissiveIntensity;
    overlay.tick(260 * Math.PI / 2); const c = upper.material.emissiveIntensity;
    assert.notEqual(b, c);
    assert.ok(a > 0);

    // a ring on the joint, a dot and line for the centre of mass, a box for the overlap
    const markers = [];
    sceneManager.scene.traverse(o => { if (o.userData.isRobotcoreMarker) markers.push(o); });
    model.threeObject.traverse(o => { if (o.userData.isRobotcoreMarker) markers.push(o); });
    const ring = markers.find(m => m.geometry?.type === 'TorusGeometry');
    assert.ok(ring, 'joint ring');
    assert.equal(ring.parent.name, 'shoulder_pitch_joint');
    assert.ok(markers.find(m => m.geometry?.type === 'SphereGeometry'), 'COM dot');
    assert.ok(markers.find(m => m.isLine), 'COM line');
    assert.ok(markers.find(m => m.isGroup && m.parent === sceneManager.scene), 'overlap box');

    // labels for each problem link plus the joint
    const labels = [...document.querySelectorAll('.rc-label')].map(l => l.textContent);
    assert.ok(labels.some(t => t.includes('shoulder_pitch_joint')));
    assert.ok(labels.some(t => t.includes('camera_link')));
    assert.ok(labels.some(t => t.includes('upper_arm')));
    assert.ok(!labels.some(t => t.includes('gripper_link')));
    overlay.updateLabels();

    // banner counts, and the transmission problem that has no part
    const banner = document.querySelector('.rc-banner');
    assert.equal(banner.hidden, false);
    assert.match(banner.textContent, /2 errors · 5 warnings · 2 notes/);
    assert.match(banner.textContent, /1 more in the Problems list/);

    // hover a marker or a part
    assert.equal(overlay.describe(ring).title, 'Joint shoulder_pitch_joint');
    assert.equal(overlay.describe(camera).title, 'camera_link');
    assert.equal(overlay.describe(gripper), null);

    // pretend the viewer's hover highlight is on the forearm when clear() runs
    const tinted = forearm.material;
    forearm.__origMaterial = tinted;
    forearm.material = new THREE.MeshBasicMaterial();
    overlay.clear();
    assert.equal(forearm.__origMaterial, before.get(forearm));
    forearm.material = forearm.__origMaterial;
    delete forearm.__origMaterial;

    for (const [mesh, material] of before) assert.equal(mesh.material, material);
    let left = 0;
    model.threeObject.traverse(o => { if (o.userData.isRobotcoreMarker) left++; });
    sceneManager.scene.traverse(o => { if (o.userData.isRobotcoreMarker) left++; });
    assert.equal(left, 0);
    assert.equal(document.querySelectorAll('.rc-label').length, 0);
    assert.equal(document.querySelector('.rc-banner').hidden, true);
});

test('hovering through the see-through camera mesh finds the arm part behind it', () => {
    const { document, sceneManager } = makeScene();
    const overlay = new ProblemOverlay({ sceneManager, doc: document });
    overlay.show(model, report);

    // look straight at the forearm from the side
    const target = new THREE.Box3().setFromObject(ownVisualMeshes(model.links.get('forearm').threeObject)[0])
        .getCenter(new THREE.Vector3());
    sceneManager.camera.position.copy(target).add(new THREE.Vector3(0, -1, 0));
    sceneManager.camera.lookAt(target);
    sceneManager.camera.updateMatrixWorld(true);

    const hit = overlay.pick(new THREE.Vector2(0, 0));
    assert.equal(hints.linkNameOf(hit), 'forearm');

    overlay.onPointerMove({ clientX: 400, clientY: 300, buttons: 0 });
    const tip = document.querySelector('.rc-tooltip');
    assert.equal(tip.hidden, false);
    assert.equal(tip.querySelector('.rc-tip-title').textContent, 'forearm');
    assert.match(tip.textContent, /Fix: Recompute the inertia/);

    overlay.onPointerMove({ clientX: 400, clientY: 300, buttons: 1 });   // dragging hides it
    assert.equal(tip.hidden, true);
    overlay.clear();
});
