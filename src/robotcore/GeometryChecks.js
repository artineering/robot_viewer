/**
 * GeometryChecks - problems that only show once the robot is built in 3D:
 * a centre of mass outside the link's own shapes, an inertia far from what
 * the link's size and mass give, mesh units that look like millimetres, and
 * collision shapes of different bodies that overlap at the current pose.
 *
 * These are heuristics, so they report warnings and notes, never errors.
 * They run on the loaded Three.js robot (urdf-loader's URDFLink objects) and
 * the inertials read from the URDF text (URDFChecker.parseInertials).
 */
import * as THREE from 'three';

export const GEOMETRY_LIMITS = {
    comMarginFraction: 0.1,   // grow the link's box by 10% of its size ...
    comMarginMin: 0.01,       // ... or 1 cm, whichever is larger
    inertiaRatio: 10,         // flag inertia 10x above or below a solid box
    largestLinkSize: 10,      // metres; a link this big is probably in mm
    smallestMeshSize: 0.001,  // metres; a mesh this small is probably scaled twice
    overlapFraction: 0.05     // share of the smaller collision box
};

/**
 * @param {object} model - UnifiedRobotModel with threeObject from urdf-loader
 * @param {Map} inertials - from parseInertials
 * @param {object[]} jointTree - from checkURDF; read from the XML because
 *   urdf-loader rearranges a malformed tree
 * @returns {object[]} issues
 */
export function checkGeometry(model, inertials, jointTree = [], limits = GEOMETRY_LIMITS) {
    const issues = [];
    const robot = model?.threeObject;
    if (!robot || !robot.links) return issues;
    robot.updateMatrixWorld(true);

    const add = (severity, code, message, target) => {
        issues.push({ severity, code, message, ...target, source: 'viewer' });
    };

    // With more than one root, urdf-loader hangs shapes and joints on the
    // wrong links, so the 3D model can't be trusted until the tree is fixed.
    const names = Object.keys(robot.links);
    const children = new Set(jointTree.map(j => j.child));
    const roots = names.filter(n => !children.has(n));
    if (jointTree.length > 0 && roots.length !== 1) {
        add('info', 'geometry-skipped',
            'Geometry checks are skipped until the link tree has exactly one root, because the 3D model may be assembled wrongly.', {});
        return issues;
    }

    const bodies = rigidBodies(robot, jointTree);

    for (const [name, link] of Object.entries(robot.links)) {
        const own = ownShapes(link);
        const localAll = localBox(link, [...own.visuals, ...own.colliders]);
        const localPhysical = own.colliders.length ? localBox(link, own.colliders) : localAll;
        const inertial = inertials.get(name);

        // Centre of mass outside the link's own shapes
        if (inertial && inertial.mass > 0 && !localAll.isEmpty()) {
            const size = localAll.getSize(new THREE.Vector3());
            const margin = Math.max(limits.comMarginMin, limits.comMarginFraction * Math.max(size.x, size.y, size.z));
            const grown = localAll.clone().expandByScalar(margin);
            const com = new THREE.Vector3(...inertial.xyz);
            if (!grown.containsPoint(com)) {
                const distance = localAll.distanceToPoint(com);
                add('warning', 'com-outside-geometry',
                    `Link '${name}' has its centre of mass ${fmt(distance)} m outside its own shapes; check the inertial origin.`,
                    { link: name, point: com.toArray() });
            }
        }

        // Inertia against a solid box of the same size and mass
        if (inertial && inertial.mass > 0 && !localPhysical.isEmpty() &&
            [inertial.ixx, inertial.iyy, inertial.izz].every(Number.isFinite)) {
            const s = localPhysical.getSize(new THREE.Vector3());
            const m = inertial.mass;
            const boxTrace = (m / 12) * 2 * (s.x * s.x + s.y * s.y + s.z * s.z);
            const trace = inertial.ixx + inertial.iyy + inertial.izz;
            if (boxTrace > 0 && trace > 0) {
                const ratio = trace / boxTrace;
                if (ratio > limits.inertiaRatio || ratio < 1 / limits.inertiaRatio) {
                    add('warning', 'inertia-vs-size',
                        `Link '${name}' has an inertia ${ratio > 1 ? fmt(ratio) + ' times larger' : fmt(1 / ratio) + ' times smaller'} ` +
                        `than a solid box of its size and mass (${fmt(m)} kg); check the mass, the inertia values and their units.`,
                        { link: name });
                }
            }
        }

        // Units that look wrong
        if (!localAll.isEmpty()) {
            const s = localAll.getSize(new THREE.Vector3());
            const largest = Math.max(s.x, s.y, s.z);
            if (largest > limits.largestLinkSize) {
                add('warning', 'scale-too-large',
                    `Link '${name}' is ${fmt(largest)} m across; a mesh in millimetres needs scale="0.001 0.001 0.001".`,
                    { link: name });
            }
        }
        for (const mesh of meshesOf([...own.visuals, ...own.colliders])) {
            const box = new THREE.Box3().setFromObject(mesh);
            const s = box.getSize(new THREE.Vector3());
            const largest = Math.max(s.x, s.y, s.z);
            if (largest > 0 && largest < limits.smallestMeshSize) {
                add('warning', 'scale-too-small',
                    `Link '${name}' has a shape only ${fmt(largest * 1000)} mm across; check the mesh scale.`,
                    { link: name });
                break;
            }
        }
    }

    // Collision shapes of different rigid bodies that overlap now
    const boxes = [];
    for (const [name, link] of Object.entries(robot.links)) {
        const colliders = ownShapes(link).colliders;
        if (!colliders.length) continue;
        const box = worldBox(colliders);
        if (!box.isEmpty()) boxes.push({ name, box, body: bodies.get(name) });
    }
    const adjacent = adjacentBodies(jointTree, bodies);
    for (let i = 0; i < boxes.length; i++) {
        for (let j = i + 1; j < boxes.length; j++) {
            const a = boxes[i];
            const b = boxes[j];
            if (a.body === b.body || adjacent.has(pairKey(a.body, b.body))) continue;
            const overlap = a.box.clone().intersect(b.box);
            if (overlap.isEmpty()) continue;
            const vol = volume(overlap);
            const smaller = Math.min(volume(a.box), volume(b.box));
            if (smaller > 0 && vol / smaller > limits.overlapFraction) {
                add('info', 'collision-overlap',
                    `The collision shapes of links '${a.name}' and '${b.name}' overlap at this pose ` +
                    `(${Math.round(100 * vol / smaller)}% of the smaller one's bounding box), so a simulator may push them apart.`,
                    { links: [a.name, b.name] });
            }
        }
    }

    return issues;
}

// ---------------------------------------------------------------- helpers

function fmt(x) {
    if (!Number.isFinite(x)) return String(x);
    const a = Math.abs(x);
    return a >= 100 ? x.toFixed(0) : a >= 1 ? x.toFixed(2).replace(/\.?0+$/, '') : x.toPrecision(2);
}

/** A link's own visual and collision groups, not those of child links. */
function ownShapes(link) {
    const visuals = [];
    const colliders = [];
    for (const child of link.children) {
        if (child.isURDFVisual) visuals.push(child);
        else if (child.isURDFCollider) colliders.push(child);
    }
    return { visuals, colliders };
}

function meshesOf(roots) {
    const meshes = [];
    for (const root of roots) {
        root.traverse(o => {
            if (o.isMesh && o.geometry) meshes.push(o);
        });
    }
    return meshes;
}

/** Bounding box of shapes in the link's own frame. */
function localBox(link, roots) {
    const box = new THREE.Box3();
    const toLink = link.matrixWorld.clone().invert();
    for (const mesh of meshesOf(roots)) {
        if (!mesh.geometry.boundingBox) mesh.geometry.computeBoundingBox();
        const m = toLink.clone().multiply(mesh.matrixWorld);
        box.union(mesh.geometry.boundingBox.clone().applyMatrix4(m));
    }
    return box;
}

function worldBox(roots) {
    const box = new THREE.Box3();
    for (const mesh of meshesOf(roots)) {
        if (!mesh.geometry.boundingBox) mesh.geometry.computeBoundingBox();
        box.union(mesh.geometry.boundingBox.clone().applyMatrix4(mesh.matrixWorld));
    }
    return box;
}

function volume(box) {
    const s = box.getSize(new THREE.Vector3());
    return s.x * s.y * s.z;
}

/** Links joined by fixed joints act as one rigid body in simulators. */
function rigidBodies(robot, jointTree) {
    const body = new Map();
    const find = n => {
        while (body.get(n) !== n) n = body.get(n);
        return n;
    };
    for (const name of Object.keys(robot.links)) body.set(name, name);
    for (const { type, parent, child } of jointTree) {
        if (type === 'fixed' && body.has(parent) && body.has(child)) {
            const a = find(child);
            const b = find(parent);
            if (a !== b) body.set(a, b);
        }
    }
    const result = new Map();
    for (const name of Object.keys(robot.links)) result.set(name, find(name));
    return result;
}

function pairKey(a, b) {
    return a < b ? `${a}|${b}` : `${b}|${a}`;
}

/** Bodies joined directly by a moving joint are expected to touch. */
function adjacentBodies(jointTree, bodies) {
    const pairs = new Set();
    for (const { parent, child } of jointTree) {
        if (bodies.has(parent) && bodies.has(child)) pairs.add(pairKey(bodies.get(parent), bodies.get(child)));
    }
    return pairs;
}
