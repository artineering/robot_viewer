/**
 * URDF robots under MuJoCo physics: the URDF -> MJCF conversion, the joint
 * servo, and a real MuJoCo (WASM) run of robotBuilder's rover, which must
 * roll forward on the floor when its wheel angles are changed.
 */
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync, readdirSync, statSync } from 'node:fs';
import { join, relative, dirname } from 'node:path';
import { fileURLToPath } from 'node:url';
import { DOMParser } from 'linkedom';
import * as THREE from 'three';

globalThis.DOMParser = DOMParser;
const probe = new DOMParser().parseFromString('<a/>', 'text/xml');
globalThis.Document ??= probe.constructor;
globalThis.Element ??= probe.documentElement.constructor;
globalThis.ProgressEvent ??= class extends Event {
    constructor(type, init = {}) { super(type); Object.assign(this, init); }
};

const { urdfToMJCF, rpyToQuat, servoGain } = await import('../../src/physics/URDFToMJCF.js');
const { servoVelocity, POSITION_GAIN } = await import('../../src/physics/JointServo.js');
const { URDFPhysicsSession } = await import('../../src/physics/URDFPhysicsSession.js');
const { ModelLoaderFactory } = await import('../../src/loaders/ModelLoaderFactory.js');
const { getMujocoRuntime } = await import('../../src/utils/MujocoRuntime.js');
const { isTextSTL, toBinarySTL } = await import('../../src/physics/STLFormat.js');

const FIXTURES = join(dirname(fileURLToPath(import.meta.url)), '../fixtures/robotcore');
const ROVER_PATH = 'rover/werobot_rover.urdf';
const read = (...p) => readFileSync(join(FIXTURES, ...p), 'utf8');
const parse = xml => new DOMParser().parseFromString(xml, 'text/xml');
const WHEEL_RADIUS = 0.06;

function fileMapOf(dir, extra = {}) {
    const walk = d => readdirSync(d).flatMap(n => statSync(join(d, n)).isDirectory() ? walk(join(d, n)) : [join(d, n)]);
    const map = new Map();
    for (const p of walk(dir)) map.set(relative(FIXTURES, p), new File([readFileSync(p)], p.split('/').pop()));
    for (const [k, v] of Object.entries(extra)) map.set(k, new File([v], k.split('/').pop()));
    return map;
}

async function loadRobot(urdfText, path, fileMap) {
    const model = await ModelLoaderFactory.loadModel('urdf', urdfText, path, fileMap);
    const deadline = Date.now() + 3000;
    while (Date.now() < deadline) {
        let pending = 0;
        model.threeObject.traverse(o => { if ((o.isURDFVisual || o.isURDFCollider) && o.children.length === 0) pending++; });
        if (pending === 0) break;
        await new Promise(r => setTimeout(r, 50));
    }
    return model;
}

/** The viewer's scene setup: robot under a Z-up "world", ground plane at y. */
function fakeScene(model, groundY = 0) {
    const scene = new THREE.Scene();
    const world = new THREE.Object3D();
    world.rotation.set(-Math.PI / 2, 0, 0);
    scene.add(world);
    world.add(model.threeObject);
    scene.updateMatrixWorld(true);
    return { scene, world, groundPlane: { position: new THREE.Vector3(0, groundY, 0) } };
}

async function roverSession(groundY = 0) {
    const urdf = read(ROVER_PATH);
    const fileMap = fileMapOf(join(FIXTURES, 'rover'));
    const model = await loadRobot(urdf, ROVER_PATH, fileMap);
    const sceneManager = fakeScene(model, groundY);
    const mujoco = await getMujocoRuntime();
    const session = new URDFPhysicsSession(mujoco, sceneManager);
    await session.load(model, fileMap, ROVER_PATH);
    return { session, model, mujoco };
}

// ---- conversion ------------------------------------------------------------

test('the rover becomes a free-moving MuJoCo robot with a floor and wheel motors', () => {
    const { xml, rootLink, freeBase, joints, warnings } = urdfToMJCF(read(ROVER_PATH));
    assert.equal(rootLink, 'base_footprint');
    assert.equal(freeBase, true);
    assert.deepEqual(warnings, []);
    const doc = parse(xml);

    assert.equal(doc.querySelectorAll('freejoint').length, 1);
    const floor = doc.querySelector('worldbody > geom[type="plane"]');
    assert.ok(floor, 'floor plane');
    assert.equal(floor.getAttribute('zaxis'), '0 0 1');

    // one body per URDF link, so link names map straight to MuJoCo bodies
    const bodies = [...doc.querySelectorAll('body')].map(b => b.getAttribute('name')).sort();
    assert.deepEqual(bodies, ['base_footprint', 'base_link', 'camera_link', 'camera_mast', 'caster_wheel',
        'left_wheel', 'pan_link', 'right_wheel', 'tilt_link']);

    // moving joints keep their URDF names, fixed joints become welds
    assert.deepEqual(joints.map(j => j.name), ['left_wheel_joint', 'right_wheel_joint', 'pan_joint', 'tilt_joint']);
    const left = doc.querySelector('joint[name="left_wheel_joint"]');
    assert.equal(left.getAttribute('type'), 'hinge');
    assert.equal(left.hasAttribute('range'), false, 'continuous joint is unlimited');
    assert.equal(doc.querySelector('joint[name="tilt_joint"]').getAttribute('range'), '-0.5 1');

    // motors use the URDF effort; the velocity loop gain comes from effort and velocity
    const motor = doc.querySelector('velocity[joint="left_wheel_joint"]');
    assert.equal(motor.getAttribute('forcerange'), '-2 2');
    assert.equal(Number(motor.getAttribute('kv')), servoGain({ effort: 2, velocity: 20 }));

    // wheels: collision cylinders, the inertial and no visual geometry
    const wheel = doc.querySelector('body[name="left_wheel"]');
    const geom = wheel.querySelector(':scope > geom');
    assert.equal(geom.getAttribute('type'), 'cylinder');
    assert.equal(geom.getAttribute('size'), '0.06 0.02');
    assert.equal(wheel.querySelector(':scope > inertial').getAttribute('mass'), '0.3');
    assert.equal(doc.querySelectorAll('worldbody geom').length, 1 + 8, 'floor plus the 8 collision shapes');

    // <gazebo reference="caster_wheel"><mu1>0</mu1> makes the caster slippery
    const caster = doc.querySelector('body[name="caster_wheel"] > geom');
    assert.equal(caster.getAttribute('friction').split(' ')[0], '0');
    assert.equal(caster.getAttribute('priority'), '1');
});

test('the floor follows the viewer ground: height and up direction', () => {
    const { xml } = urdfToMJCF(read(ROVER_PATH), { up: [0, 1, 0], floorHeight: -0.5 });
    const floor = parse(xml).querySelector('geom[type="plane"]');
    assert.equal(floor.getAttribute('zaxis'), '0 1 0');
    assert.equal(floor.getAttribute('pos'), '0 -0.5 0');
    assert.equal(parse(xml).querySelector('option').getAttribute('gravity'), '0 -9.81 0');
});

const SMALL = (body) => `<?xml version="1.0"?><robot name="t">${body}</robot>`;

test('a root link called "world" keeps the robot fixed in place', () => {
    const { xml, freeBase } = urdfToMJCF(SMALL(`
        <link name="world"/>
        <link name="base"><inertial><mass value="1"/><inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/></inertial></link>
        <joint name="fix" type="fixed"><parent link="world"/><child link="base"/></joint>`));
    assert.equal(freeBase, false);
    assert.equal(parse(xml).querySelectorAll('freejoint').length, 0);
});

test('origin rpy becomes a quaternion and an inertial rpy rotates the tensor', () => {
    const [w, x, y, z] = rpyToQuat([0, 0, Math.PI / 2]);
    assert.ok(Math.abs(w - Math.SQRT1_2) < 1e-12 && Math.abs(z - Math.SQRT1_2) < 1e-12 && x === 0 && y === 0);

    const { xml } = urdfToMJCF(SMALL(`
        <link name="a"><inertial><origin xyz="0.1 0 0" rpy="0 0 1.5707963267949"/><mass value="2"/>
          <inertia ixx="1" iyy="2" izz="3" ixy="0" ixz="0" iyz="0"/></inertial></link>`));
    const inertial = parse(xml).querySelector('inertial');
    assert.equal(inertial.getAttribute('pos'), '0.1 0 0');
    const full = inertial.getAttribute('fullinertia').split(' ').map(Number);
    // turning 90 degrees about z swaps ixx and iyy
    assert.ok(Math.abs(full[0] - 2) < 1e-9 && Math.abs(full[1] - 1) < 1e-9 && Math.abs(full[2] - 3) < 1e-9);
});

test('mimic joints follow their leader and get no motor', () => {
    const { xml, joints } = urdfToMJCF(SMALL(`
        <link name="b"/><link name="l"/><link name="r"/>
        <joint name="left" type="prismatic"><parent link="b"/><child link="l"/><limit lower="0" upper="0.04" effort="5" velocity="0.1"/></joint>
        <joint name="right" type="prismatic"><parent link="b"/><child link="r"/><limit lower="0" upper="0.04" effort="5" velocity="0.1"/>
          <mimic joint="left" multiplier="-1" offset="0.01"/></joint>`));
    const doc = parse(xml);
    const eq = doc.querySelector('equality > joint');
    assert.equal(eq.getAttribute('joint1'), 'right');
    assert.equal(eq.getAttribute('joint2'), 'left');
    assert.equal(eq.getAttribute('polycoef'), '0.01 -1 0 0 0');
    assert.deepEqual(joints.filter(j => j.actuator).map(j => j.name), ['left']);
    assert.equal(doc.querySelector('joint[name="left"]').getAttribute('type'), 'slide');
});

test('collision meshes: STL becomes a mesh asset, other formats a bounding box', () => {
    const urdf = SMALL(`<link name="a">
        <collision><geometry><mesh filename="package://p/m.stl" scale="0.001 0.001 0.001"/></geometry></collision>
        <collision><origin xyz="1 0 0"/><geometry><mesh filename="package://p/m.dae"/></geometry></collision>
      </link>`);
    const { xml, warnings } = urdfToMJCF(urdf, {
        meshFiles: new Map([['package://p/m.stl', 'meshes/m0.stl']]),
        meshBox: (link, index) => (link === 'a' && index === 1 ? { center: [0, 0, 0.5], halfSize: [0.1, 0.2, 0.3] } : null)
    });
    const doc = parse(xml);
    const asset = doc.querySelector('asset > mesh');
    assert.equal(asset.getAttribute('file'), 'meshes/m0.stl');
    assert.equal(asset.getAttribute('scale'), '0.001 0.001 0.001');
    const [mesh, box] = doc.querySelectorAll('body > geom');
    assert.equal(mesh.getAttribute('type'), 'mesh');
    assert.equal(box.getAttribute('type'), 'box');
    assert.equal(box.getAttribute('pos'), '1 0 0.5');
    assert.equal(box.getAttribute('size'), '0.1 0.2 0.3');
    assert.equal(warnings.length, 1);
    assert.match(warnings[0], /m\.dae.*bounding box/);
});

test('joints without effort or velocity limits still get a motor', () => {
    const { joints } = urdfToMJCF(SMALL(`<link name="b"/><link name="c"/>
        <joint name="j" type="continuous"><parent link="b"/><child link="c"/></joint>`));
    assert.equal(joints[0].effortFromURDF, false);
    assert.ok(joints[0].effort > 0 && joints[0].velocity > 0);
});

// ---- servo -----------------------------------------------------------------

test('the servo heads for the target within the URDF velocity and joint limits', () => {
    const joint = { velocity: 20, lower: -Infinity, upper: Infinity };
    assert.equal(servoVelocity(joint, 10, 0), 20);
    assert.equal(servoVelocity(joint, -10, 0), -20);
    assert.ok(Math.abs(servoVelocity(joint, 0.1, 0) - POSITION_GAIN * 0.1) < 1e-12);
    assert.equal(servoVelocity({ velocity: 2, lower: -0.5, upper: 1 }, 5, 1), 0, 'target clamped to the upper limit');
});

test('text STL files are rewritten as binary for MuJoCo; binary ones pass through', () => {
    const text = read('rover', 'werobot_rover_description', 'meshes', 'camera_body.stl');
    const buffer = new TextEncoder().encode(text).buffer;
    assert.equal(isTextSTL(buffer), true);
    const facets = (text.match(/facet normal/g) || []).length;
    const binary = toBinarySTL(buffer);
    assert.equal(binary.length, 84 + 50 * facets);
    assert.equal(new DataView(binary.buffer).getUint32(80, true), facets);
    assert.equal(isTextSTL(binary.buffer), false);
    // a binary file whose header happens to start with "solid" stays binary
    const tricky = binary.slice();
    tricky.set(new TextEncoder().encode('solid exported'), 0);
    assert.equal(isTextSTL(tricky.buffer), false);
    assert.equal(toBinarySTL(tricky.buffer).length, tricky.length);
});

// ---- MuJoCo run -------------------------------------------------------------

test('the rover rests on the floor and rolls forward when both wheel angles change', async () => {
    const { session, model } = await roverSession();
    const robot = model.threeObject;

    session.step(1.0);
    session.applyPose();
    const rest = session.rootPosition();
    assert.ok(Math.abs(rest[2]) < 0.005, `rests on the floor, z = ${rest[2]}`);
    assert.ok(Math.abs(rest[0]) < 0.005, `stays put with no wheel change, x = ${rest[0]}`);

    // half a turn on both wheel sliders
    assert.equal(session.setTarget('left_wheel_joint', Math.PI), true);
    assert.equal(session.setTarget('right_wheel_joint', Math.PI), true);
    session.step(2.0);
    session.applyPose();

    const moved = session.rootPosition();
    const ideal = WHEEL_RADIUS * Math.PI;   // 0.188 m with no wheel slip
    assert.ok(moved[0] > 0.7 * ideal && moved[0] < 1.05 * ideal, `rolled ${moved[0].toFixed(3)} m forward`);
    assert.ok(Math.abs(moved[1]) < 0.01, 'straight ahead');
    assert.ok(Math.abs(session.jointPosition('left_wheel_joint') - Math.PI) < 0.02, 'wheel reached its angle');

    // the URDF model the viewer shows has moved with it
    assert.ok(Math.abs(robot.position.x - moved[0]) < 1e-9);
    const wheelValue = model.joints.get('left_wheel_joint').threeObject.angle;
    assert.ok(Math.abs(wheelValue - Math.PI) < 0.02);
    const worldPos = robot.getWorldPosition(new THREE.Vector3());
    assert.ok(worldPos.x > 0.1, 'moves along +x in the scene too');
    session.dispose();
});

test('turning one wheel turns the rover; reset puts it back', async () => {
    const { session, model } = await roverSession();
    session.setTarget('left_wheel_joint', -Math.PI);
    session.setTarget('right_wheel_joint', Math.PI);
    session.step(2.0);
    session.applyPose();
    const q = model.threeObject.quaternion;
    const yaw = 2 * Math.atan2(q.z, q.w);
    assert.ok(yaw > 0.5, `turned left by ${yaw.toFixed(2)} rad`);

    const start = session.reset();
    assert.equal(start.get('left_wheel_joint'), 0);
    assert.deepEqual(session.rootPosition(), [0, 0, 0]);
    assert.equal(model.threeObject.position.length(), 0);
    session.dispose();
});

test('dispose puts the URDF model back where the user left it', async () => {
    const { session, model } = await roverSession();
    session.setTarget('left_wheel_joint', 2);
    session.setTarget('right_wheel_joint', 2);
    session.step(1.0);
    session.applyPose();
    assert.ok(model.threeObject.position.x > 0.05);
    const tagged = session.taggedMeshes.length;
    assert.ok(tagged >= 9, 'link meshes carry MuJoCo body ids for pushing');
    session.dispose();
    assert.equal(model.threeObject.position.length(), 0);
    assert.equal(model.joints.get('left_wheel_joint').threeObject.angle, 0);
    let still = 0;
    model.threeObject.traverse(o => { if (o.bodyID !== undefined) still++; });
    assert.equal(still, 0);
});

test('the floor sits at the viewer ground height', async () => {
    const { session } = await roverSession(-0.25);   // ground drawn 25 cm lower
    session.step(1.5);
    const z = session.rootPosition()[2];
    assert.ok(Math.abs(z + 0.25) < 0.01, `drops to the ground, z = ${z.toFixed(3)}`);
    session.dispose();
});

test('a pushed link moves the robot', async () => {
    const { session } = await roverSession();
    session.step(0.5);
    const base = session.mujoco.mj_name2id(session.model, session.mujoco.mjtObj.mjOBJ_BODY.value, 'base_link');
    const before = session.rootPosition()[1];
    session.step(0.5, { bodyID: base, force: [0, 80, 0], point: [0, 0, 0.08] });
    assert.ok(session.rootPosition()[1] - before > 0.01, 'slid sideways');
    session.dispose();
});

test('an STL collision mesh is loaded into MuJoCo from the file map', async () => {
    const urdf = SMALL(`
        <link name="body"><inertial><mass value="0.5"/><inertia ixx="0.001" iyy="0.001" izz="0.001" ixy="0" ixz="0" iyz="0"/></inertial>
          <visual><geometry><box size="0.1 0.1 0.1"/></geometry></visual>
          <collision><geometry><mesh filename="package://werobot_rover_description/meshes/camera_body.stl" scale="0.001 0.001 0.001"/></geometry></collision>
        </link>`);
    const fileMap = fileMapOf(join(FIXTURES, 'rover'), { 'rover/cam.urdf': urdf });
    const model = await loadRobot(urdf, 'rover/cam.urdf', fileMap);
    fakeScene(model);
    const mujoco = await getMujocoRuntime();
    const session = new URDFPhysicsSession(mujoco, { groundPlane: { position: new THREE.Vector3() } });
    const result = await session.load(model, fileMap, 'rover/cam.urdf');
    assert.deepEqual(result.warnings, []);
    assert.equal(session.model.nmesh, 1);
    session.step(0.5);
    assert.ok(Number.isFinite(session.rootPosition()[2]));
    session.dispose();
});

test('robotBuilder\'s badly designed arm still runs under physics', async () => {
    const path = 'rover/werobot_bad_arm.urdf';
    const urdf = read(path);
    const fileMap = fileMapOf(join(FIXTURES, 'rover'));
    const model = await loadRobot(urdf, path, fileMap);
    const sceneManager = fakeScene(model);
    const mujoco = await getMujocoRuntime();
    const session = new URDFPhysicsSession(mujoco, sceneManager);
    await session.load(model, fileMap, path);
    session.step(1.0);
    session.applyPose();
    assert.ok(session.rootPosition().every(Number.isFinite));
    session.dispose();
});
