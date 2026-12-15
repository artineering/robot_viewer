/**
 * URDF -> MJCF conversion for running URDF robots under MuJoCo physics.
 *
 * The viewer keeps showing the original URDF model; MuJoCo only needs the
 * physics side of it. So the scene this builds has one body per URDF link
 * (no fusing, so link names map 1:1), the link's <inertial>, its <collision>
 * shapes, one MuJoCo joint per moving URDF joint, a velocity motor on every
 * driven joint and a floor. Visual geometry is left out.
 *
 * Conventions taken from Gazebo, which is what URDF authors usually expect:
 * - The robot is free to move (a free joint on the root link) unless the root
 *   link is called "world", in which case the robot is fixed to the ground.
 * - Links do not collide with each other, only with the floor.
 * - <gazebo reference="link"><mu1>..</mu1></gazebo> sets that link's friction.
 *
 * Pure function: no Three.js, no MuJoCo runtime, so it can be unit tested.
 */

const DEFAULT_EFFORT = 100;        // N·m or N when <limit effort> is missing
const DEFAULT_VELOCITY = 10;       // rad/s or m/s when <limit velocity> is missing
const MESH_FORMATS = ['stl', 'obj'];  // formats MuJoCo can read

/**
 * @param {string} urdfText - URDF XML (xacro already expanded)
 * @param {object} [options]
 * @param {Map<string,string>} [options.meshFiles] - URDF mesh filename -> path
 *        of that file in MuJoCo's virtual file system, relative to the MJCF
 *        file. Only meshes listed here are used as mesh collision shapes.
 * @param {(link: string, index: number) => ({center: number[], halfSize: number[]}|null)} [options.meshBox]
 *        Fallback box (in the collision origin frame) for a collision mesh
 *        MuJoCo cannot read, e.g. a .dae file.
 * @param {number[]} [options.up] - unit "up" vector in the robot's frame
 * @param {number} [options.floorHeight] - floor height along `up`
 * @param {number[]} [options.rootPos] - root link start position
 * @param {number[]} [options.rootQuat] - root link start orientation (w x y z)
 * @returns {{xml: string, rootLink: string, freeBase: boolean,
 *            joints: Array<object>, warnings: string[]}}
 */
export function urdfToMJCF(urdfText, options = {}) {
    const {
        meshFiles = new Map(),
        meshBox = null,
        up = [0, 0, 1],
        floorHeight = 0,
        rootPos = [0, 0, 0],
        rootQuat = [1, 0, 0, 0]
    } = options;

    const doc = new DOMParser().parseFromString(urdfText, 'text/xml');
    const robot = doc.documentElement;
    if (!robot || robot.tagName !== 'robot') {
        throw new Error('Not a URDF file: the top element is not <robot>');
    }

    const warnings = [];
    const links = new Map();
    for (const link of childElements(robot, 'link')) {
        links.set(link.getAttribute('name'), link);
    }

    const jointsByParent = new Map();
    const childLinks = new Set();
    for (const joint of childElements(robot, 'joint')) {
        const parent = firstChild(joint, 'parent')?.getAttribute('link');
        const child = firstChild(joint, 'child')?.getAttribute('link');
        if (!links.has(parent) || !links.has(child)) {
            warnings.push(`Joint "${joint.getAttribute('name')}" connects a link that does not exist; left out.`);
            continue;
        }
        if (childLinks.has(child)) {
            warnings.push(`Link "${child}" has more than one parent joint; "${joint.getAttribute('name')}" left out.`);
            continue;
        }
        childLinks.add(child);
        if (!jointsByParent.has(parent)) jointsByParent.set(parent, []);
        jointsByParent.get(parent).push(joint);
    }

    const roots = [...links.keys()].filter(name => !childLinks.has(name));
    if (roots.length === 0) {
        throw new Error('The URDF has no root link (every link is a child of a joint).');
    }
    if (roots.length > 1) {
        warnings.push(`The URDF has ${roots.length} root links (${roots.join(', ')}); only "${roots[0]}" is simulated.`);
    }
    const rootLink = roots[0];
    const freeBase = rootLink !== 'world';

    const friction = gazeboFriction(robot);
    const mimics = [];
    const joints = [];
    const assets = new Map();   // key -> mesh asset name
    const assetXml = [];
    const usedNames = new Set();

    const out = [];
    const name = robot.getAttribute('name') || 'robot';
    const upVec = normalize(up);
    const gravity = upVec.map(v => -9.81 * v);
    const floorPos = upVec.map(v => v * floorHeight);

    // Geoms, inertial and child bodies of one link, written into `lines`.
    const writeLinkContents = (linkName, indent, lines) => {
        const link = links.get(linkName);
        const inertial = firstChild(link, 'inertial');
        if (inertial) lines.push(indent + inertialXml(inertial));
        let index = 0;
        for (const collision of childElements(link, 'collision')) {
            const geom = collisionGeom(collision, linkName, index++);
            if (geom) lines.push(indent + geom);
        }
        for (const joint of jointsByParent.get(linkName) || []) {
            writeBody(joint, indent, lines);
        }
    };

    const collisionGeom = (collision, linkName, index) => {
        const geometry = firstChild(collision, 'geometry');
        const shape = geometry && [...geometry.children][0];
        if (!shape) return null;
        const origin = originOf(collision);
        const attrs = {
            name: uniqueName(`${linkName}_collision_${index}`),
            ...poseAttrs(origin.xyz, origin.rpy)
        };
        const mu = friction.get(linkName);
        if (mu !== undefined) {
            // priority makes this geom's friction win over the floor's
            attrs.friction = `${fmt(mu)} 0.005 0.0001`;
            attrs.priority = '1';
        }
        switch (shape.tagName) {
            case 'box': {
                const size = numbers(shape.getAttribute('size'), [0, 0, 0]).map(v => v / 2);
                return geomXml({ ...attrs, type: 'box', size: size.map(fmt).join(' ') });
            }
            case 'cylinder': {
                const r = num(shape.getAttribute('radius'));
                const l = num(shape.getAttribute('length'));
                return geomXml({ ...attrs, type: 'cylinder', size: `${fmt(r)} ${fmt(l / 2)}` });
            }
            case 'sphere':
                return geomXml({ ...attrs, type: 'sphere', size: fmt(num(shape.getAttribute('radius'))) });
            case 'capsule': {
                const r = num(shape.getAttribute('radius'));
                const l = num(shape.getAttribute('length'));
                return geomXml({ ...attrs, type: 'capsule', size: `${fmt(r)} ${fmt(l / 2)}` });
            }
            case 'mesh': {
                const filename = shape.getAttribute('filename') || '';
                const scale = numbers(shape.getAttribute('scale'), [1, 1, 1]);
                const ext = filename.split('.').pop().toLowerCase();
                const file = meshFiles.get(filename);
                if (file && MESH_FORMATS.includes(ext)) {
                    const key = `${file}|${scale.join(' ')}`;
                    if (!assets.has(key)) {
                        const meshName = uniqueName(`mesh_${assets.size}`);
                        assets.set(key, meshName);
                        assetXml.push(`    <mesh name="${meshName}" file="${escapeAttr(file)}" scale="${scale.map(fmt).join(' ')}"/>`);
                    }
                    return geomXml({ ...attrs, type: 'mesh', mesh: assets.get(key) });
                }
                const box = meshBox?.(linkName, index);
                if (box) {
                    // The box is given in the collision frame; move it by its centre.
                    const R = rpyToMatrix(origin.rpy);
                    const centre = add(origin.xyz, mulVec(R, box.center));
                    warnings.push(`Collision mesh "${filename}" on link "${linkName}" is approximated by its bounding box (MuJoCo reads only STL and OBJ${file ? '' : ', or the file was not found'}).`);
                    return geomXml({ ...attrs, ...poseAttrs(centre, origin.rpy), type: 'box', size: box.halfSize.map(v => fmt(Math.max(v, 1e-4))).join(' ') });
                }
                warnings.push(`Collision mesh "${filename}" on link "${linkName}" could not be used, so that link has no collision shape.`);
                return null;
            }
            default:
                warnings.push(`Unknown collision shape <${shape.tagName}> on link "${linkName}"; left out.`);
                return null;
        }
    };

    const writeBody = (joint, indent, lines) => {
        const jointName = joint.getAttribute('name');
        const type = joint.getAttribute('type');
        const child = firstChild(joint, 'child').getAttribute('link');
        const origin = originOf(joint);
        lines.push(`${indent}<body name="${escapeAttr(child)}" ${attrString(poseAttrs(origin.xyz, origin.rpy, true))}>`);
        const inner = indent + '  ';
        const axis = normalize(numbers(firstChild(joint, 'axis')?.getAttribute('xyz'), [1, 0, 0]));
        const dynamics = firstChild(joint, 'dynamics');
        const limit = firstChild(joint, 'limit');
        const lower = num(limit?.getAttribute('lower'), NaN);
        const upper = num(limit?.getAttribute('upper'), NaN);
        const effort = num(limit?.getAttribute('effort'), 0);
        const velocity = num(limit?.getAttribute('velocity'), 0);

        if (type === 'revolute' || type === 'continuous' || type === 'prismatic') {
            const attrs = {
                name: jointName,
                type: type === 'prismatic' ? 'slide' : 'hinge',
                axis: axis.map(fmt).join(' ')
            };
            const limited = type !== 'continuous' && Number.isFinite(lower) && Number.isFinite(upper) && lower < upper;
            if (limited) attrs.range = `${fmt(lower)} ${fmt(upper)}`;
            const damping = num(dynamics?.getAttribute('damping'), 0);
            const frictionLoss = num(dynamics?.getAttribute('friction'), 0);
            if (damping > 0) attrs.damping = fmt(damping);
            if (frictionLoss > 0) attrs.frictionloss = fmt(frictionLoss);
            lines.push(`${inner}<joint ${attrString(attrs)}/>`);

            const mimic = firstChild(joint, 'mimic');
            if (mimic && mimic.getAttribute('joint')) {
                mimics.push({
                    joint: jointName,
                    leader: mimic.getAttribute('joint'),
                    multiplier: num(mimic.getAttribute('multiplier'), 1),
                    offset: num(mimic.getAttribute('offset'), 0)
                });
                joints.push({ name: jointName, type, mimic: true });
            } else {
                joints.push({
                    name: jointName,
                    type,
                    actuator: `${jointName}_motor`,
                    effort: effort > 0 ? effort : DEFAULT_EFFORT,
                    velocity: velocity > 0 ? velocity : DEFAULT_VELOCITY,
                    lower: limited ? lower : -Infinity,
                    upper: limited ? upper : Infinity,
                    effortFromURDF: effort > 0,
                    velocityFromURDF: velocity > 0
                });
            }
        } else if (type === 'floating') {
            warnings.push(`Floating joint "${jointName}" is simulated as fixed (MuJoCo allows free joints only on the root).`);
        } else if (type === 'planar') {
            warnings.push(`Planar joint "${jointName}" is simulated as fixed.`);
        } else if (type !== 'fixed') {
            warnings.push(`Joint "${jointName}" has unknown type "${type}" and is simulated as fixed.`);
        }

        writeLinkContents(child, inner, lines);
        lines.push(`${indent}</body>`);
    };

    // Body tree
    const body = [];
    if (freeBase) {
        body.push(`    <body name="${escapeAttr(rootLink)}" pos="${rootPos.map(fmt).join(' ')}" quat="${rootQuat.map(fmt).join(' ')}">`);
        body.push(`      <freejoint name="${escapeAttr(uniqueName('root_free_joint'))}"/>`);
        writeLinkContents(rootLink, '      ', body);
        body.push('    </body>');
    } else {
        // Root link "world" is MuJoCo's world body: the robot is fixed in place.
        for (const joint of jointsByParent.get(rootLink) || []) writeBody(joint, '    ', body);
    }

    const leaders = new Set(joints.map(j => j.name));
    const equality = [];
    for (const m of mimics) {
        if (!leaders.has(m.leader) && !mimics.some(other => other.joint === m.leader)) {
            warnings.push(`Joint "${m.joint}" mimics "${m.leader}", which is not a moving joint; it moves freely.`);
            continue;
        }
        equality.push(`    <joint joint1="${escapeAttr(m.joint)}" joint2="${escapeAttr(m.leader)}" polycoef="${fmt(m.offset)} ${fmt(m.multiplier)} 0 0 0"/>`);
    }

    out.push(`<mujoco model="${escapeAttr(name)}">`);
    // inertiafromgeom=false: a link without <inertial> has no mass, as in URDF.
    // boundmass/boundinertia keep such links from stopping the compile and
    // balanceinertia lets a design with a slightly impossible inertia run.
    out.push('  <compiler angle="radian" inertiafromgeom="false" boundmass="1e-4" boundinertia="1e-9" balanceinertia="true" autolimits="true"/>');
    out.push(`  <option timestep="0.002" integrator="implicitfast" gravity="${gravity.map(fmt).join(' ')}"/>`);
    // Robot geoms (contype 2) touch the floor (conaffinity 2) but not each other.
    out.push('  <default>');
    out.push('    <geom contype="2" conaffinity="1" condim="3" friction="1 0.005 0.0001"/>');
    out.push('  </default>');
    if (assetXml.length) {
        out.push('  <asset>');
        out.push(...assetXml);
        out.push('  </asset>');
    }
    out.push('  <worldbody>');
    out.push(`    <geom name="${uniqueName('floor')}" type="plane" size="0 0 1" pos="${floorPos.map(fmt).join(' ')}" zaxis="${upVec.map(fmt).join(' ')}" contype="1" conaffinity="2"/>`);
    out.push(...body);
    out.push('  </worldbody>');
    if (equality.length) {
        out.push('  <equality>');
        out.push(...equality);
        out.push('  </equality>');
    }
    const driven = joints.filter(j => j.actuator);
    if (driven.length) {
        out.push('  <actuator>');
        for (const j of driven) {
            // Velocity servo limited by the URDF effort; JointServo turns the
            // position target into a velocity command within the URDF velocity.
            out.push(`    <velocity name="${escapeAttr(j.actuator)}" joint="${escapeAttr(j.name)}" kv="${fmt(servoGain(j))}" forcerange="${fmt(-j.effort)} ${fmt(j.effort)}"/>`);
        }
        out.push('  </actuator>');
    }
    out.push('</mujoco>');

    function uniqueName(base) {
        let candidate = base;
        let i = 1;
        while (usedNames.has(candidate) || links.has(candidate)) candidate = `${base}_${i++}`;
        usedNames.add(candidate);
        return candidate;
    }

    return { xml: out.join('\n'), rootLink, freeBase, joints, warnings };
}

/**
 * Velocity loop gain: full effort when the speed is off by a tenth of the
 * velocity limit.
 */
export function servoGain(joint) {
    return joint.effort / (0.1 * joint.velocity);
}

/** <gazebo reference="link"><mu1>..</mu1></gazebo> -> Map(link -> mu) */
function gazeboFriction(robot) {
    const map = new Map();
    for (const gazebo of childElements(robot, 'gazebo')) {
        const ref = gazebo.getAttribute('reference');
        if (!ref) continue;
        const mu = firstChild(gazebo, 'mu1') || firstChild(gazebo, 'mu');
        const value = parseFloat(mu?.textContent);
        if (Number.isFinite(value) && value >= 0) map.set(ref, value);
    }
    return map;
}

function inertialXml(inertial) {
    const origin = originOf(inertial);
    const mass = num(firstChild(inertial, 'mass')?.getAttribute('value'), 0);
    const i = firstChild(inertial, 'inertia');
    const get = k => num(i?.getAttribute(k), 0);
    let I = [
        [get('ixx'), get('ixy'), get('ixz')],
        [get('ixy'), get('iyy'), get('iyz')],
        [get('ixz'), get('iyz'), get('izz')]
    ];
    // Express the tensor in the link frame instead of the inertial frame.
    const R = rpyToMatrix(origin.rpy);
    I = mulMat(mulMat(R, I), transpose(R));
    const full = [I[0][0], I[1][1], I[2][2], I[0][1], I[0][2], I[1][2]];
    return `<inertial pos="${origin.xyz.map(fmt).join(' ')}" mass="${fmt(mass)}" fullinertia="${full.map(fmt).join(' ')}"/>`;
}

function originOf(element) {
    const origin = firstChild(element, 'origin');
    return {
        xyz: numbers(origin?.getAttribute('xyz'), [0, 0, 0]),
        rpy: numbers(origin?.getAttribute('rpy'), [0, 0, 0])
    };
}

function poseAttrs(xyz, rpy, always = false) {
    const attrs = {};
    if (always || xyz.some(v => v !== 0)) attrs.pos = xyz.map(fmt).join(' ');
    if (rpy.some(v => v !== 0)) attrs.quat = rpyToQuat(rpy).map(fmt).join(' ');
    return attrs;
}

/** URDF roll-pitch-yaw (fixed axes X, Y, Z) -> quaternion [w, x, y, z]. */
export function rpyToQuat([roll, pitch, yaw]) {
    const cr = Math.cos(roll / 2), sr = Math.sin(roll / 2);
    const cp = Math.cos(pitch / 2), sp = Math.sin(pitch / 2);
    const cy = Math.cos(yaw / 2), sy = Math.sin(yaw / 2);
    return [
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy
    ];
}

export function rpyToMatrix([r, p, y]) {
    const cr = Math.cos(r), sr = Math.sin(r);
    const cp = Math.cos(p), sp = Math.sin(p);
    const cy = Math.cos(y), sy = Math.sin(y);
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr]
    ];
}

function mulMat(A, B) {
    return A.map((row, i) => B[0].map((_, j) => row.reduce((s, _v, k) => s + A[i][k] * B[k][j], 0)));
}
function transpose(A) { return A[0].map((_, j) => A.map(row => row[j])); }
function mulVec(A, v) { return A.map(row => row[0] * v[0] + row[1] * v[1] + row[2] * v[2]); }
function add(a, b) { return a.map((v, i) => v + b[i]); }
function normalize(v) {
    const n = Math.hypot(...v);
    return n > 0 ? v.map(x => x / n) : [0, 0, 1];
}

function childElements(parent, tag) {
    return [...parent.children].filter(el => el.tagName === tag);
}
function firstChild(parent, tag) {
    return parent ? childElements(parent, tag)[0] || null : null;
}
function num(text, fallback = 0) {
    const value = parseFloat(text);
    return Number.isFinite(value) ? value : fallback;
}
function numbers(text, fallback) {
    if (!text) return fallback.slice();
    const values = text.trim().split(/\s+/).map(Number);
    return values.length === fallback.length && values.every(Number.isFinite) ? values : fallback.slice();
}
function fmt(value) {
    if (Object.is(value, -0) || Math.abs(value) < 1e-15) return '0';
    return String(Number(value.toPrecision(12)));
}
function escapeAttr(text) {
    return String(text).replace(/&/g, '&amp;').replace(/"/g, '&quot;').replace(/</g, '&lt;');
}
function attrString(attrs) {
    return Object.entries(attrs).map(([k, v]) => `${k}="${escapeAttr(v)}"`).join(' ');
}
function geomXml(attrs) {
    return `<geom ${attrString(attrs)}/>`;
}
