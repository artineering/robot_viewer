/**
 * URDFChecker - finds problems in a URDF design, from the XML text.
 *
 * The structural rules match robot.core's MATLAB validator
 * (robotBuilder_matlab, urdf.util.validateRobot): the same checks, severities
 * and wording, so a robot checked in MATLAB and in the viewer reports the same
 * problems. Each issue also names the link or joint it belongs to, so the
 * viewer can point at it.
 *
 * The XML is checked directly rather than through urdf-loader, because the
 * loader quietly drops or repairs much of what is wrong (a joint to a missing
 * link, a second root, a bad number).
 *
 * Issue shape:
 *   { severity: 'error' | 'warning' | 'info', code, message,
 *     link?: string, joint?: string, source: 'viewer' }
 */

export const JOINT_TYPES = ['revolute', 'continuous', 'prismatic', 'fixed', 'floating', 'planar'];

/**
 * Check URDF text.
 * @param {string} xmlText - URDF document
 * @param {object} [options]
 * @param {(filename: string) => boolean} [options.meshExists] - returns false
 *   for a mesh file that the viewer cannot find; leave out to skip that check
 * @returns {{ issues: object[], robotName: string, linkNames: string[], jointNames: string[], rootLinks: string[], jointTree: {name:string,type:string,parent:string,child:string}[] }}
 */
export function checkURDF(xmlText, options = {}) {
    const issues = [];
    const add = (severity, code, message, target = {}) => {
        issues.push({ severity, code, message, ...target, source: 'viewer' });
    };

    let doc;
    try {
        doc = new DOMParser().parseFromString(xmlText, 'text/xml');
    } catch (error) {
        add('error', 'xml-invalid', `The file is not valid XML: ${error.message}`);
        return { issues, robotName: '', linkNames: [], jointNames: [], rootLinks: [] };
    }
    const parserError = doc.getElementsByTagName?.('parsererror')?.[0];
    const robot = doc.documentElement;
    if (parserError || !robot || nameOf(robot) !== 'robot') {
        add('error', 'xml-invalid', 'The file is not a URDF: it has no <robot> element at the top.');
        return { issues, robotName: '', linkNames: [], jointNames: [], rootLinks: [] };
    }

    const robotName = robot.getAttribute('name') || '';
    if (!robotName) {
        add('error', 'robot-no-name', 'The robot has no name.');
    }

    const links = childElements(robot, 'link');
    const joints = childElements(robot, 'joint');
    if (links.length === 0) {
        add('error', 'robot-no-links', 'The robot has no links.');
    }

    const linkNames = links.map(l => l.getAttribute('name') || '');
    const jointNames = joints.map(j => j.getAttribute('name') || '');
    checkUnique(add, linkNames, 'link');
    checkUnique(add, jointNames, 'joint');

    // Materials defined on the robot
    const materialNames = [];
    for (const material of childElements(robot, 'material')) {
        const name = material.getAttribute('name') || '';
        materialNames.push(name);
        if (isMaterialReference(material)) {
            add('warning', 'material-empty', `Material '${name}' is defined on the robot without a color or texture.`);
        }
        checkMaterialValues(add, material, `material '${name}'`, {});
    }

    // Joints
    const parentNames = [];
    const childNames = [];
    joints.forEach((joint, k) => {
        const name = jointNames[k];
        const type = joint.getAttribute('type') || '';
        const parentName = firstChild(joint, 'parent')?.getAttribute('link') || '';
        const childName = firstChild(joint, 'child')?.getAttribute('link') || '';
        parentNames.push(parentName);
        childNames.push(childName);
        const where = `Joint '${name}'`;
        const target = { joint: name };

        if (!JOINT_TYPES.includes(type)) {
            add('error', 'joint-type', `${where} has unknown type '${type}'.`, target);
        }
        if (!parentName) {
            add('error', 'joint-no-parent', `${where} has no parent link.`, target);
        } else if (!linkNames.includes(parentName)) {
            add('error', 'joint-missing-parent', `${where} refers to parent link '${parentName}', which does not exist.`, target);
        }
        if (!childName) {
            add('error', 'joint-no-child', `${where} has no child link.`, target);
        } else if (!linkNames.includes(childName)) {
            add('error', 'joint-missing-child', `${where} refers to child link '${childName}', which does not exist.`, target);
        }
        if (parentName && parentName === childName) {
            add('error', 'joint-self', `${where} connects link '${parentName}' to itself.`, target);
        }

        checkOrigin(add, firstChild(joint, 'origin'), where, target);

        const axis = firstChild(joint, 'axis');
        if (axis) {
            const { values, ok } = numbersOf(axis, 'xyz');
            if (!ok || (values && values.length !== 3)) {
                add('error', 'joint-axis', `${where} has an axis that is not 3 numbers.`, target);
            } else if (values && Math.hypot(...values) === 0) {
                add('error', 'joint-axis-zero', `${where} has a zero axis.`, target);
            } else if (values && Math.abs(Math.hypot(...values) - 1) > 1e-6) {
                add('info', 'joint-axis-not-unit', `${where} has an axis of length ${round(Math.hypot(...values))}; URDF readers normalise it, but a unit axis avoids surprises.`, target);
            }
        }

        const limit = firstChild(joint, 'limit');
        const requiresLimits = type === 'revolute' || type === 'prismatic';
        if (requiresLimits && !limit) {
            add('error', 'joint-no-limit', `${where} is ${type} and needs a <limit> with effort and velocity.`, target);
        }
        if (limit) {
            const values = {};
            for (const field of ['lower', 'upper', 'effort', 'velocity']) {
                const parsed = numbersOf(limit, field);
                if (!parsed.ok || (parsed.values && parsed.values.length > 1)) {
                    add('error', 'joint-limit-invalid', `${where} has an invalid limit ${field}.`, target);
                    values[field] = null;
                } else {
                    values[field] = parsed.values ? parsed.values[0] : null;
                }
            }
            if (requiresLimits && values.effort === null) {
                add('error', 'joint-no-effort', `${where} needs an effort limit.`, target);
            }
            if (requiresLimits && values.velocity === null) {
                add('error', 'joint-no-velocity', `${where} needs a velocity limit.`, target);
            }
            if (values.effort !== null && values.effort < 0) {
                add('error', 'joint-negative-effort', `${where} has a negative effort limit.`, target);
            }
            if (values.velocity !== null && values.velocity < 0) {
                add('error', 'joint-negative-velocity', `${where} has a negative velocity limit.`, target);
            }
            if (requiresLimits && values.lower !== null && values.upper !== null) {
                if (values.lower > values.upper) {
                    add('error', 'joint-limits-reversed', `${where} has a lower limit above its upper limit.`, target);
                } else if (values.lower === values.upper) {
                    add('warning', 'joint-zero-range', `${where} has equal lower and upper limits, so it cannot move.`, target);
                }
            }
            if (requiresLimits && values.effort === 0) {
                add('warning', 'joint-zero-effort', `${where} has an effort limit of 0, so it cannot be driven.`, target);
            }
            if (requiresLimits && values.velocity === 0) {
                add('warning', 'joint-zero-velocity', `${where} has a velocity limit of 0, so it cannot move.`, target);
            }
            if (requiresLimits && values.lower === null && values.upper === null) {
                add('warning', 'joint-no-range', `${where} has no lower or upper limit, so both default to 0.`, target);
            }
        }

        const safety = firstChild(joint, 'safety_controller');
        if (safety && !safety.hasAttribute('k_velocity')) {
            add('error', 'joint-safety', `${where} has a safety controller without k_velocity.`, target);
        }

        const mimic = firstChild(joint, 'mimic');
        if (mimic) {
            const mimicked = mimic.getAttribute('joint') || '';
            if (!mimicked) {
                add('error', 'joint-mimic', `${where} has a mimic without a joint.`, target);
            } else if (mimicked === name) {
                add('error', 'joint-mimic', `${where} mimics itself.`, target);
            } else if (!jointNames.includes(mimicked)) {
                add('error', 'joint-mimic', `${where} mimics joint '${mimicked}', which does not exist.`, target);
            }
        }
    });

    // Tree structure
    for (const linkName of linkNames) {
        const parents = childNames.filter(c => c === linkName).length;
        if (parents > 1) {
            add('error', 'link-two-parents',
                `Link '${linkName}' is the child of ${parents} joints; a link can have only one parent.`, { link: linkName });
        }
    }
    const rootLinks = linkNames.filter(n => n && !childNames.includes(n));
    if (links.length > 0 && rootLinks.length === 0) {
        add('error', 'tree-no-root', 'There is no root link: every link is the child of a joint, so the joints form a loop.');
    } else if (rootLinks.length > 1) {
        add('error', 'tree-many-roots',
            `There are ${rootLinks.length} root links (${rootLinks.join(', ')}); connect them so exactly one remains.`,
            { links: rootLinks });
    }
    if (rootLinks.length === 1) {
        const reached = reachableLinks(rootLinks[0], parentNames, childNames);
        const unreached = linkNames.filter(n => n && !reached.has(n));
        if (unreached.length > 0) {
            add('error', 'tree-unreached',
                `Links ${unreached.join(', ')} are not connected to root link '${rootLinks[0]}' (the joints form a loop).`,
                { links: unreached });
        }
    }

    // Links
    links.forEach((link, k) => {
        const name = linkNames[k];
        const where = `Link '${name}'`;
        const target = { link: name };
        const inertials = childElements(link, 'inertial');
        if (inertials.length > 1) {
            add('error', 'link-two-inertials', `${where} has more than one <inertial>.`, target);
        }
        if (inertials.length > 0) {
            checkInertial(add, inertials[0], where, target);
            if (rootLinks.length === 1 && name === rootLinks[0]) {
                add('warning', 'root-inertial',
                    `${where} is the root link and has an inertial. KDL (used by robot_state_publisher) ignores it; ` +
                    'add a massless root link such as base_footprint with a fixed joint.', target);
            }
        } else {
            const idx = childNames.indexOf(name);
            if (idx >= 0 && (joints[idx].getAttribute('type') || '') !== 'fixed') {
                add('warning', 'link-no-inertial',
                    `${where} moves (joint '${jointNames[idx]}') but has no inertial, so Gazebo and Simscape will treat it as massless or drop it.`,
                    { link: name, joint: jointNames[idx] });
            }
        }

        const visuals = childElements(link, 'visual');
        const collisions = childElements(link, 'collision');
        [...visuals, ...collisions].forEach((element, e) => {
            const kind = nameOf(element);
            const label = `${where} ${kind} ${e + 1}`;
            checkOrigin(add, firstChild(element, 'origin'), label, target);
            checkGeometry(add, childElements(element, 'geometry'), label, target, options.meshExists);
            if (kind === 'visual') {
                const material = firstChild(element, 'material');
                if (material) {
                    checkMaterialValues(add, material, label, target);
                    if (isMaterialReference(material)) {
                        const materialName = material.getAttribute('name') || '';
                        if (!materialName) {
                            add('error', 'material-no-name', `${label} has a material with no name, color or texture.`, target);
                        } else if (!materialNames.includes(materialName)) {
                            add('error', 'material-undefined',
                                `${label} uses material '${materialName}', which is not defined on the robot.`, target);
                        }
                    }
                }
            }
        });
        if (visuals.length > 0 && collisions.length === 0) {
            add('info', 'link-no-collision',
                `${where} has a visual but no collision, so physics engines will pass through it.`, target);
        }
    });

    // Transmissions and Gazebo references
    for (const transmission of childElements(robot, 'transmission')) {
        const tName = transmission.getAttribute('name') || '';
        const tags = childElements(transmission, 'joint');
        if (tags.length === 0) {
            add('error', 'transmission-no-joint', `Transmission '${tName}' has no joint.`);
        }
        for (const tag of tags) {
            const jointName = tag.getAttribute('name') || '';
            if (!jointNames.includes(jointName)) {
                add('error', 'transmission-missing-joint',
                    `Transmission '${tName}' refers to joint '${jointName}', which does not exist.`);
            }
        }
    }
    for (const gazebo of childElements(robot, 'gazebo')) {
        const ref = gazebo.getAttribute('reference') || '';
        if (ref && !linkNames.includes(ref) && !jointNames.includes(ref)) {
            add('warning', 'gazebo-reference', `A <gazebo> block refers to '${ref}', which is not a link or joint.`);
        }
    }

    const jointTree = joints.map((j, k) => ({
        name: jointNames[k], type: j.getAttribute('type') || '', parent: parentNames[k], child: childNames[k]
    }));
    return { issues, robotName, linkNames, jointNames, rootLinks, jointTree };
}

// ---------------------------------------------------------------- helpers

function nameOf(element) {
    return element.localName || element.tagName || '';
}

function childElements(element, name) {
    const result = [];
    for (const child of element.childNodes || []) {
        if (child.nodeType === 1 && nameOf(child) === name) {
            result.push(child);
        }
    }
    return result;
}

function firstChild(element, name) {
    return childElements(element, name)[0] || null;
}

/** Parse a whitespace-separated number attribute without throwing. */
export function numbersOf(element, attr) {
    if (!element.hasAttribute(attr)) {
        return { values: null, ok: true };
    }
    const text = element.getAttribute(attr).trim();
    if (text === '') {
        return { values: null, ok: false };
    }
    const values = text.split(/\s+/).map(Number);
    return { values, ok: values.every(Number.isFinite) };
}

function round(x) {
    return Math.round(x * 1e4) / 1e4;
}

function isMaterialReference(material) {
    return !firstChild(material, 'color') && !firstChild(material, 'texture');
}

function checkUnique(add, names, kind) {
    if (names.some(n => !n)) {
        add('error', `${kind}-no-name`, `A ${kind} has no name.`);
    }
    const counts = new Map();
    for (const n of names.filter(Boolean)) {
        counts.set(n, (counts.get(n) || 0) + 1);
    }
    for (const [n, count] of [...counts].sort((a, b) => a[0].localeCompare(b[0]))) {
        if (count > 1) {
            add('error', `${kind}-duplicate`, `There are ${count} ${kind}s named '${n}'.`, { [kind]: n });
        }
    }
}

function checkOrigin(add, origin, where, target) {
    if (!origin) return;
    for (const attr of ['xyz', 'rpy']) {
        const { values, ok } = numbersOf(origin, attr);
        if (!ok || (values && values.length !== 3)) {
            add('error', 'origin-invalid', `${where} has an origin ${attr} that is not 3 numbers.`, target);
        }
    }
}

function checkGeometry(add, geometries, where, target, meshExists) {
    if (geometries.length !== 1) {
        add('error', 'geometry-count', `${where} needs exactly one <geometry>.`, target);
        return;
    }
    const shapes = [...(geometries[0].childNodes || [])].filter(n => n.nodeType === 1);
    if (shapes.length !== 1) {
        add('error', 'geometry-shapes', `${where} needs exactly one shape in its geometry, found ${shapes.length}.`, target);
        return;
    }
    const shape = shapes[0];
    const num = attr => numbersOf(shape, attr);
    switch (nameOf(shape)) {
        case 'box': {
            const { values, ok } = num('size');
            if (!ok || !values || values.length !== 3 || values.some(v => v <= 0)) {
                add('error', 'box-size', `${where} has a box whose size is not 3 positive numbers.`, target);
            }
            break;
        }
        case 'cylinder': {
            const r = num('radius');
            const l = num('length');
            if (!r.ok || !l.ok || !r.values || !l.values || r.values.length !== 1 || l.values.length !== 1 ||
                r.values[0] <= 0 || l.values[0] <= 0) {
                add('error', 'cylinder-size', `${where} has a cylinder without a positive radius and length.`, target);
            }
            break;
        }
        case 'sphere': {
            const r = num('radius');
            if (!r.ok || !r.values || r.values.length !== 1 || r.values[0] <= 0) {
                add('error', 'sphere-size', `${where} has a sphere without a positive radius.`, target);
            }
            break;
        }
        case 'mesh': {
            const filename = shape.getAttribute('filename') || '';
            if (!filename) {
                add('error', 'mesh-no-file', `${where} has a mesh without a filename.`, target);
            } else if (meshExists && !meshExists(filename)) {
                add('error', 'mesh-not-found', `${where} uses mesh '${filename}', which the viewer cannot find next to the URDF.`, target);
            }
            const { values, ok } = num('scale');
            if (!ok || (values && (values.length !== 3 || values.some(v => v === 0)))) {
                add('error', 'mesh-scale', `${where} has a mesh scale that is not 3 non-zero numbers.`, target);
            }
            break;
        }
        default:
            add('error', 'geometry-unknown', `${where} has an unknown shape <${nameOf(shape)}>.`, target);
    }
}

function checkMaterialValues(add, material, where, target) {
    const color = firstChild(material, 'color');
    if (!color) return;
    const { values, ok } = numbersOf(color, 'rgba');
    if (!ok || !values || values.length !== 4 || values.some(v => v < 0 || v > 1)) {
        add('error', 'color-invalid', `${where} has a color that is not 4 numbers from 0 to 1.`, target);
    }
}

function checkInertial(add, inertial, where, target) {
    checkOrigin(add, firstChild(inertial, 'origin'), `${where} inertial`, target);
    const massTag = firstChild(inertial, 'mass');
    if (!massTag) {
        add('error', 'inertial-no-mass', `${where} has an inertial without a mass.`, target);
    } else {
        const { values, ok } = numbersOf(massTag, 'value');
        if (!ok || !values || values.length !== 1) {
            add('error', 'mass-invalid', `${where} has an invalid mass.`, target);
        } else if (values[0] < 0) {
            add('error', 'mass-negative', `${where} has a negative mass.`, target);
        } else if (values[0] === 0) {
            add('warning', 'mass-zero', `${where} has zero mass.`, target);
        }
    }
    const inertiaTag = firstChild(inertial, 'inertia');
    if (!inertiaTag) {
        add('error', 'inertial-no-tensor', `${where} has an inertial without an inertia tensor.`, target);
        return;
    }
    const v = {};
    for (const field of ['ixx', 'ixy', 'ixz', 'iyy', 'iyz', 'izz']) {
        const { values, ok } = numbersOf(inertiaTag, field);
        if (!ok || !values || values.length !== 1) {
            add('error', 'inertia-invalid', `${where} needs a single number for inertia ${field}.`, target);
            return;
        }
        v[field] = values[0];
    }
    const d = symmetricEigenvalues([
        [v.ixx, v.ixy, v.ixz],
        [v.ixy, v.iyy, v.iyz],
        [v.ixz, v.iyz, v.izz]
    ]);
    const scale = Math.max(1, ...Object.values(v).map(Math.abs));
    const tol = 1e-12 * scale;
    if (d.some(x => x <= 0)) {
        add('warning', 'inertia-not-pd', `${where} has an inertia tensor that is not positive definite.`, target);
    } else if (d[0] + d[1] < d[2] - tol || d[0] + d[2] < d[1] - tol || d[1] + d[2] < d[0] - tol) {
        add('warning', 'inertia-triangle',
            `${where} has principal moments of inertia that break the triangle inequality, which no real body has.`, target);
    }
}

/** Eigenvalues of a symmetric 3x3 matrix, ascending (closed form). */
export function symmetricEigenvalues(A) {
    const p1 = A[0][1] ** 2 + A[0][2] ** 2 + A[1][2] ** 2;
    if (p1 === 0) {
        return [A[0][0], A[1][1], A[2][2]].sort((a, b) => a - b);
    }
    const q = (A[0][0] + A[1][1] + A[2][2]) / 3;
    const p2 = (A[0][0] - q) ** 2 + (A[1][1] - q) ** 2 + (A[2][2] - q) ** 2 + 2 * p1;
    const p = Math.sqrt(p2 / 6);
    const B = A.map((row, i) => row.map((x, j) => (x - (i === j ? q : 0)) / p));
    const detB = B[0][0] * (B[1][1] * B[2][2] - B[1][2] * B[2][1]) -
                 B[0][1] * (B[1][0] * B[2][2] - B[1][2] * B[2][0]) +
                 B[0][2] * (B[1][0] * B[2][1] - B[1][1] * B[2][0]);
    const r = Math.min(1, Math.max(-1, detB / 2));
    const phi = Math.acos(r) / 3;
    const e1 = q + 2 * p * Math.cos(phi);
    const e3 = q + 2 * p * Math.cos(phi + (2 * Math.PI / 3));
    const e2 = 3 * q - e1 - e3;
    return [e1, e2, e3].sort((a, b) => a - b);
}

function reachableLinks(root, parentNames, childNames) {
    const reached = new Set([root]);
    const frontier = [root];
    while (frontier.length > 0) {
        const current = frontier.shift();
        parentNames.forEach((p, k) => {
            const c = childNames[k];
            if (p === current && c && !reached.has(c)) {
                reached.add(c);
                frontier.push(c);
            }
        });
    }
    return reached;
}

/**
 * Read each link's <inertial> from URDF text, for the geometry checks.
 * @returns {Map<string, {mass:number, xyz:number[], rpy:number[], ixx:number, iyy:number, izz:number, ixy:number, ixz:number, iyz:number}>}
 */
export function parseInertials(xmlText) {
    const result = new Map();
    let doc;
    try {
        doc = new DOMParser().parseFromString(xmlText, 'text/xml');
    } catch {
        return result;
    }
    const robot = doc.documentElement;
    if (!robot) return result;
    for (const link of childElements(robot, 'link')) {
        const inertial = firstChild(link, 'inertial');
        if (!inertial) continue;
        const one = (el, attr, fallback) => {
            const parsed = el ? numbersOf(el, attr) : { values: null, ok: true };
            return parsed.ok && parsed.values && parsed.values.length === 1 ? parsed.values[0] : fallback;
        };
        const three = (el, attr) => {
            const parsed = el ? numbersOf(el, attr) : { values: null, ok: true };
            return parsed.ok && parsed.values && parsed.values.length === 3 ? parsed.values : [0, 0, 0];
        };
        const origin = firstChild(inertial, 'origin');
        const inertia = firstChild(inertial, 'inertia');
        result.set(link.getAttribute('name') || '', {
            mass: one(firstChild(inertial, 'mass'), 'value', NaN),
            xyz: three(origin, 'xyz'),
            rpy: three(origin, 'rpy'),
            ixx: one(inertia, 'ixx', NaN), iyy: one(inertia, 'iyy', NaN), izz: one(inertia, 'izz', NaN),
            ixy: one(inertia, 'ixy', 0), ixz: one(inertia, 'ixz', 0), iyz: one(inertia, 'iyz', 0)
        });
    }
    return result;
}
