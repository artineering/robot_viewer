/**
 * ProblemHints - what to do about each URDF problem, and which problems
 * belong to a part of the robot. Pure functions, so the hover tooltip and
 * the problems list can share them and tests can run them without WebGL.
 */

import { SEVERITY_ORDER } from './ProblemReport.js';

export { SEVERITY_ORDER };
export const SEVERITY_ICONS = { error: '●', warning: '▲', info: 'i', ok: '✓' };
export const SEVERITY_LABELS = { error: 'Error', warning: 'Warning', info: 'Note' };

/** One line on how to fix each problem, keyed by issue code. */
export const FIX_HINTS = {
    'xml-invalid': 'Fix the XML so the file starts with a <robot> element.',
    'robot-no-name': 'Give <robot> a name attribute.',
    'robot-no-links': 'Add at least one <link>.',
    'origin-invalid': 'Write xyz and rpy as three numbers each.',
    'joint-type': 'Use revolute, continuous, prismatic, fixed, floating or planar.',
    'joint-no-parent': 'Add <parent link="..."/> to the joint.',
    'joint-no-child': 'Add <child link="..."/> to the joint.',
    'joint-missing-parent': 'Check the spelling of the parent link, or add that link.',
    'joint-missing-child': 'Check the spelling of the child link, or add that link.',
    'joint-self': 'Connect the joint to two different links.',
    'joint-axis': 'Write the axis as three numbers, e.g. xyz="0 0 1".',
    'joint-axis-zero': 'Give the axis a direction, e.g. xyz="0 0 1".',
    'joint-axis-not-unit': 'Normalize the axis to length 1.',
    'joint-no-limit': 'Add <limit effort="..." velocity="..."/> (and lower/upper for revolute and prismatic).',
    'joint-limit-invalid': 'Write each limit value as a single number.',
    'joint-no-effort': 'Add an effort value to <limit>.',
    'joint-no-velocity': 'Add a velocity value to <limit>.',
    'joint-negative-effort': 'Make the effort limit positive.',
    'joint-negative-velocity': 'Make the velocity limit positive.',
    'joint-limits-reversed': 'Swap lower and upper so lower is the smaller value.',
    'joint-zero-effort': 'Set the effort limit to what the motor can deliver.',
    'joint-zero-velocity': 'Set the velocity limit to the joint\'s top speed.',
    'joint-no-range': 'Add lower and upper limits, or make it a continuous joint.',
    'joint-zero-range': 'Give lower and upper different values, or make it a fixed joint.',
    'joint-safety': 'Add k_velocity to <safety_controller>.',
    'joint-mimic': 'Point <mimic joint="..."/> at another joint that exists.',
    'link-two-parents': 'Give the link one parent joint; rename the copy if it is a second part.',
    'tree-no-root': 'Remove a joint so one link is not the child of any joint.',
    'tree-many-roots': 'Connect the extra root links to the tree with joints.',
    'tree-unreached': 'Break the loop so every link hangs from the root.',
    'link-two-inertials': 'Keep one <inertial> per link.',
    'inertial-no-mass': 'Add <mass value="..."/> to the inertial.',
    'inertial-no-tensor': 'Add <inertia ixx=... izz=.../> to the inertial.',
    'mass-invalid': 'Write the mass as one number in kg.',
    'mass-negative': 'Make the mass positive.',
    'mass-zero': 'Give the link its real mass, or remove the <inertial>.',
    'inertia-invalid': 'Write each inertia value as one number in kg·m².',
    'inertia-not-pd': 'Check signs and units: ixx, iyy and izz must be positive.',
    'inertia-triangle': 'Recompute the inertia; each principal moment must be at most the sum of the other two.',
    'inertia-vs-size': 'Recompute the inertia in metres and kg, e.g. robotBuilder\'s setInertialFromShape.',
    'root-inertial': 'Add a massless root such as base_footprint with a fixed joint to this link.',
    'link-no-inertial': 'Add an <inertial> with the link\'s mass and inertia.',
    'link-no-collision': 'Add a <collision>, often a simple box or cylinder.',
    'com-outside-geometry': 'Check the inertial origin; it is probably in millimetres or on the wrong axis.',
    'scale-too-large': 'Set the mesh scale to "0.001 0.001 0.001" for a millimetre mesh.',
    'scale-too-small': 'Check the mesh scale; it may have been applied twice.',
    'collision-overlap': 'Move one of the parts, or shrink the collision shapes so they do not touch.',
    'geometry-count': 'Give the element exactly one <geometry>.',
    'geometry-shapes': 'Put exactly one shape inside <geometry>.',
    'geometry-unknown': 'Use box, cylinder, sphere or mesh.',
    'box-size': 'Give the box three positive sizes in metres.',
    'cylinder-size': 'Give the cylinder a positive radius and length.',
    'sphere-size': 'Give the sphere a positive radius.',
    'mesh-no-file': 'Add filename="package://..." to the mesh.',
    'mesh-not-found': 'Drop the mesh folder together with the URDF, or fix the path.',
    'mesh-scale': 'Write the scale as three non-zero numbers.',
    'color-invalid': 'Write rgba as four numbers from 0 to 1.',
    'material-no-name': 'Name the material, or give it a color.',
    'material-undefined': 'Define the material on <robot>, or give it a color here.',
    'material-empty': 'Give the material a color or texture.',
    'transmission-no-joint': 'Add <joint name="..."> to the transmission.',
    'transmission-missing-joint': 'Check the spelling of the joint name in the transmission.',
    'gazebo-reference': 'Point the <gazebo reference> at a link or joint that exists.',
    'geometry-skipped': 'Fix the tree first; the 3D checks run once the robot has one root.'
};

export function fixHint(issue) {
    return issue?.fix || FIX_HINTS[issue?.code] || '';
}

export function worstSeverity(issues) {
    let worst = null;
    for (const i of issues) {
        if (worst === null || SEVERITY_ORDER[i.severity] < SEVERITY_ORDER[worst]) worst = i.severity;
    }
    return worst;
}

export function sortBySeverity(issues) {
    return [...issues].sort((a, b) => SEVERITY_ORDER[a.severity] - SEVERITY_ORDER[b.severity]);
}

/** Name of the URDF link that a picked three.js object belongs to. */
export function linkNameOf(object) {
    for (let o = object; o; o = o.parent) {
        if (o.isURDFLink) return o.name;
        if (o.userData?.robotcoreLink) return o.userData.robotcoreLink;
    }
    return null;
}

/**
 * Problems about one link: its own, those of the joint that moves it (its
 * parent joint), and overlaps it takes part in.
 */
export function issuesForLink(report, linkName) {
    if (!report || !linkName) return [];
    const parentJoints = new Set((report.jointTree || []).filter(j => j.child === linkName).map(j => j.name));
    return sortBySeverity(report.issues.filter(i =>
        i.link === linkName ||
        (i.links || []).includes(linkName) ||
        (i.joint && !i.link && parentJoints.has(i.joint))));
}

/** Joints that have problems of their own. */
export function jointsWithIssues(report) {
    return new Set((report?.issues || []).filter(i => i.joint && !i.link).map(i => i.joint));
}

export function issuesForJoint(report, jointName) {
    if (!report || !jointName) return [];
    // A link problem may name the joint that moves the link; that belongs to the link.
    return sortBySeverity(report.issues.filter(i => i.joint === jointName && !i.link));
}

/** Problems that point at no link or joint, such as a transmission's. */
export function unplacedIssues(report) {
    if (!report) return [];
    return report.issues.filter(i => !i.link && !(i.links || []).length && !i.joint);
}

/**
 * Tooltip contents: a title, then each problem with its severity and fix.
 * @param {Document} doc
 */
export function buildTooltip(doc, title, issues, subtitle = '') {
    const root = doc.createElement('div');
    root.className = 'rc-tip-body';
    const head = doc.createElement('div');
    head.className = 'rc-tip-title';
    head.textContent = title;
    root.appendChild(head);
    if (subtitle) {
        const sub = doc.createElement('div');
        sub.className = 'rc-tip-sub';
        sub.textContent = subtitle;
        root.appendChild(sub);
    }
    if (!issues.length) {
        const ok = doc.createElement('div');
        ok.className = 'rc-tip-ok';
        ok.textContent = 'No problems on this part.';
        root.appendChild(ok);
        return root;
    }
    const list = doc.createElement('ul');
    list.className = 'rc-tip-list';
    for (const issue of issues) {
        const li = doc.createElement('li');
        li.className = `rc-tip-item rc-${issue.severity}`;
        const sev = doc.createElement('span');
        sev.className = 'rc-tip-sev';
        sev.textContent = `${SEVERITY_ICONS[issue.severity]} ${SEVERITY_LABELS[issue.severity]}`;
        const msg = doc.createElement('div');
        msg.className = 'rc-tip-msg';
        msg.textContent = issue.message;
        li.append(sev, msg);
        const hint = fixHint(issue);
        if (hint) {
            const fix = doc.createElement('div');
            fix.className = 'rc-tip-fix';
            fix.textContent = `Fix: ${hint}`;
            li.appendChild(fix);
        }
        list.appendChild(li);
    }
    root.appendChild(list);
    return root;
}
