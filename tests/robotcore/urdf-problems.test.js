/**
 * robot.core URDF problem checks: the structural checker (a port of
 * robotBuilder's urdf.util.validateRobot), the 3D geometry checks, and the
 * merged report with robot.core's .issues.json sidecar.
 */
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync, readdirSync, statSync } from 'node:fs';
import { join, relative, dirname } from 'node:path';
import { fileURLToPath } from 'node:url';
import { DOMParser } from 'linkedom';

globalThis.DOMParser = DOMParser;
const probe = new DOMParser().parseFromString('<a/>', 'text/xml');
globalThis.Document ??= probe.constructor;
globalThis.Element ??= probe.documentElement.constructor;
globalThis.ProgressEvent ??= class extends Event {
    constructor(type, init = {}) { super(type); Object.assign(this, init); }
};

const { checkURDF, symmetricEigenvalues, numbersOf } = await import('../../src/robotcore/URDFChecker.js');
const { buildReport } = await import('../../src/robotcore/ProblemReport.js');
const { ModelLoaderFactory } = await import('../../src/loaders/ModelLoaderFactory.js');

const FIXTURES = join(dirname(fileURLToPath(import.meta.url)), '../fixtures/robotcore');
const read = (...p) => readFileSync(join(FIXTURES, ...p), 'utf8');
const codes = issues => issues.map(i => i.code).sort();

function fileMapOf(dir, extra = {}) {
    const walk = d => readdirSync(d).flatMap(n => statSync(join(d, n)).isDirectory() ? walk(join(d, n)) : [join(d, n)]);
    const map = new Map();
    for (const p of walk(dir)) map.set(relative(FIXTURES, p), new File([readFileSync(p)], p.split('/').pop()));
    for (const [k, v] of Object.entries(extra)) map.set(k, new File([v], k.split('/').pop()));
    return map;
}

async function loadRobot(urdfText, path, fileMap) {
    const model = await ModelLoaderFactory.loadModel('urdf', urdfText, path, fileMap);
    // Meshes load asynchronously; wait until every link with a <mesh> has one.
    const deadline = Date.now() + 3000;
    while (Date.now() < deadline) {
        let pending = 0;
        model.threeObject.traverse(o => { if ((o.isURDFVisual || o.isURDFCollider) && o.children.length === 0) pending++; });
        if (pending === 0) break;
        await new Promise(r => setTimeout(r, 50));
    }
    return model;
}

test('robotBuilder example rover has no problems', async () => {
    const urdf = read('rover', 'werobot_rover.urdf');
    const fileMap = fileMapOf(join(FIXTURES, 'rover'));
    const model = await loadRobot(urdf, 'rover/werobot_rover.urdf', fileMap);
    const report = await buildReport({ urdfText: urdf, model, fileMap, urdfPath: 'rover/werobot_rover.urdf' });
    assert.deepEqual(report.issues, []);
    assert.deepEqual(report.counts, { error: 0, warning: 0, info: 0 });
});

test('a missing mesh file is an error that names the link', () => {
    const urdf = read('rover', 'werobot_rover.urdf');
    const { issues } = checkURDF(urdf, { meshExists: () => false });
    const missing = issues.filter(i => i.code === 'mesh-not-found');
    assert.ok(missing.length >= 1);
    assert.equal(missing[0].severity, 'error');
    assert.equal(missing[0].link, 'camera_link');
});

test('structural mistakes are found with their link or joint', () => {
    const { issues, rootLinks } = checkURDF(read('broken.urdf'), { meshExists: () => false });
    assert.deepEqual(codes(issues), [
        'inertia-triangle', 'joint-axis-zero', 'joint-limits-reversed', 'joint-type',
        'link-no-collision', 'mass-negative', 'mesh-not-found', 'tree-many-roots'
    ]);
    const byCode = Object.fromEntries(issues.map(i => [i.code, i]));
    assert.equal(byCode['joint-axis-zero'].joint, 'shoulder');
    assert.equal(byCode['joint-type'].joint, 'elbow');
    assert.equal(byCode['mass-negative'].link, 'lower');
    assert.deepEqual(byCode['tree-many-roots'].links, ['base', 'orphan']);
    assert.deepEqual(rootLinks, ['base', 'orphan']);
    assert.ok(issues.every(i => i.source === 'viewer'));
});

test('geometry checks wait for a single-root tree', async () => {
    const urdf = read('broken.urdf');
    const model = await loadRobot(urdf, 'broken.urdf', new Map());
    const report = await buildReport({ urdfText: urdf, model, fileMap: new Map(), urdfPath: 'broken.urdf' });
    assert.ok(report.issues.some(i => i.code === 'geometry-skipped'));
    assert.ok(!report.issues.some(i => i.code === 'collision-overlap'));
});

test('geometry checks find a misplaced COM, oversized inertia and overlapping collisions', async () => {
    const urdf = read('tree_ok.urdf');
    const model = await loadRobot(urdf, 'tree_ok.urdf', new Map());
    const report = await buildReport({ urdfText: urdf, model, fileMap: new Map(), urdfPath: 'tree_ok.urdf' });
    const geo = report.issues.filter(i => ['com-outside-geometry', 'inertia-vs-size', 'collision-overlap'].includes(i.code));
    assert.deepEqual(codes(geo), ['collision-overlap', 'com-outside-geometry', 'inertia-vs-size']);
    const com = geo.find(i => i.code === 'com-outside-geometry');
    assert.equal(com.link, 'upper');
    assert.deepEqual(com.point, [0, 0, 3]);
    assert.deepEqual(geo.find(i => i.code === 'collision-overlap').links.sort(), ['base', 'tool']);
    // Links joined by a moving joint are expected to touch, so base/upper is not reported.
    assert.ok(!geo.some(i => i.code === 'collision-overlap' && i.links.includes('upper')));
});

test('robot.core sidecar findings are merged, marked and de-duplicated', async () => {
    const urdf = read('broken.urdf');
    const sidecar = JSON.stringify({
        issues: [
            { severity: 'error', code: 'joint-axis-zero', joint: 'shoulder', message: "Joint 'shoulder' has a zero axis." },
            { severity: 'warning', code: 'robotcore-custom', link: 'upper', message: 'Motor on upper is undersized.' }
        ]
    });
    const fileMap = new Map([['broken.urdf', new File([urdf], 'broken.urdf')],
                             ['broken.issues.json', new File([sidecar], 'broken.issues.json')]]);
    const report = await buildReport({ urdfText: urdf, model: null, fileMap, urdfPath: 'broken.urdf' });
    const zero = report.issues.filter(i => i.message === "Joint 'shoulder' has a zero axis.");
    assert.equal(zero.length, 1);
    assert.equal(zero[0].source, 'robot.core');
    const custom = report.issues.find(i => i.code === 'robotcore-custom');
    assert.equal(custom.source, 'robot.core');
    assert.equal(custom.link, 'upper');
    assert.equal(report.issues[0].severity, 'error');
});

test('number helpers', () => {
    assert.deepEqual(symmetricEigenvalues([[2, 0, 0], [0, 3, 0], [0, 0, 4]]).map(v => +v.toFixed(9)).sort(), [2, 3, 4]);
    const ev = symmetricEigenvalues([[2, 1, 0], [1, 2, 0], [0, 0, 2]]).map(v => +v.toFixed(9)).sort();
    assert.deepEqual(ev, [1, 2, 3]);
    const el = new DOMParser().parseFromString('<o xyz="1 2  3"/>', 'text/xml').documentElement;
    assert.deepEqual(numbersOf(el, 'xyz'), { values: [1, 2, 3], ok: true });
});
