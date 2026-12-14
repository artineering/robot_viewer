/**
 * ProblemOverlay - makes URDF problems hard to miss on the robot itself.
 *
 *  - Links with problems glow in their severity colour (errors and warnings
 *    pulse); the rest of the robot fades out so the problem parts stand out.
 *  - A label floats over each problem link and joint.
 *  - Joints with problems get a ring around their axis, a misplaced centre of
 *    mass gets a dot and a line from the link, and overlapping collision
 *    shapes get a filled box.
 *  - Hovering a part, a ring or a label shows a tooltip with each problem,
 *    its severity and how to fix it.
 *
 * Materials are swapped, never edited, and put back on clear().
 */
import * as THREE from 'three';
import {
    SEVERITY_ICONS, worstSeverity, linkNameOf, issuesForLink, issuesForJoint,
    unplacedIssues, buildTooltip, sortBySeverity, jointsWithIssues
} from './ProblemHints.js';

export const OVERLAY_COLORS = { error: 0xff2d20, warning: 0xffa000, info: 0x2f8cff, com: 0xff2fd0 };
const PULSE = { error: [0.55, 0.4], warning: [0.45, 0.3], info: [0.3, 0] };
const DIM_OPACITY = 0.18;
const GHOST_OPACITY = 0.15;   // for a link drawn far too large

export class ProblemOverlay {
    constructor({ sceneManager, onFocus = () => {}, doc = globalThis.document }) {
        this.sceneManager = sceneManager;
        this.onFocus = onFocus;
        this.doc = doc;
        this.options = { dim: true, labels: true };
        this.model = null;
        this.report = null;
        this.swapped = [];      // { mesh, original, replacement }
        this.pulsing = [];      // { material, severity }
        this.markers = [];
        this.pickables = [];    // marker meshes that show a tooltip on hover
        this.anchors = [];      // { object, point, el }
        this.raf = null;
        this.raycaster = new THREE.Raycaster();
        this.buildDom();
    }

    // ------------------------------------------------------------- DOM

    buildDom() {
        const doc = this.doc;
        if (!doc?.body) return;
        const host = this.sceneManager.canvas?.parentElement || doc.body;
        this.layer = doc.createElement('div');
        this.layer.className = 'rc-label-layer';
        host.appendChild(this.layer);

        this.banner = doc.createElement('div');
        this.banner.className = 'rc-banner';
        this.banner.hidden = true;
        host.appendChild(this.banner);

        this.tooltip = doc.createElement('div');
        this.tooltip.className = 'rc-tooltip';
        this.tooltip.hidden = true;
        doc.body.appendChild(this.tooltip);

        const canvas = this.sceneManager.canvas;
        if (canvas?.addEventListener) {
            canvas.addEventListener('pointermove', e => this.onPointerMove(e));
            canvas.addEventListener('pointerleave', () => this.hideTooltip());
            canvas.addEventListener('pointerdown', () => this.hideTooltip());
        }
    }

    // ------------------------------------------------------------- show / clear

    show(model, report, options = {}) {
        this.clear();
        Object.assign(this.options, options);
        this.model = model;
        this.report = report;
        if (!model?.threeObject || !report) return;

        const severities = new Map();
        for (const name of model.links.keys()) {
            const severity = worstSeverity(issuesForLink(report, name));
            if (severity) severities.set(name, severity);
        }
        const ghosts = new Set(report.issues.filter(i => i.code === 'scale-too-large').map(i => i.link));
        for (const [name, link] of model.links) {
            if (!link.threeObject) continue;
            const severity = severities.get(name);
            for (const mesh of ownVisualMeshes(link.threeObject)) {
                if (severity) this.swap(mesh, this.tintMaterial(mesh.material, severity, ghosts.has(name)));
                else if (this.options.dim) this.swap(mesh, dimMaterial(mesh.material));
            }
        }

        this.addJointRings();
        this.addComMarkers();
        this.addOverlapBoxes();
        if (this.options.labels) this.addLabels(severities);
        this.updateBanner();
        this.startPulse();
        this.sceneManager.redraw?.();
    }

    clear() {
        this.stopPulse();
        for (const { mesh, original, replacement } of this.swapped) {
            // The viewer's hover highlight keeps its own copy of the material
            // it replaced; point that copy back at the original too.
            if (mesh.__origMaterial === replacement) mesh.__origMaterial = original;
            if (mesh.material === replacement) mesh.material = original;
            disposeMaterial(replacement);
        }
        this.swapped = [];
        this.pulsing = [];
        for (const m of this.markers) {
            m.removeFromParent();
            m.traverse(o => { o.geometry?.dispose(); disposeMaterial(o.material); });
        }
        this.markers = [];
        this.pickables = [];
        for (const a of this.anchors) a.el.remove();
        this.anchors = [];
        if (this.banner) this.banner.hidden = true;
        this.hideTooltip();
        this.model = null;
        this.report = null;
        this.sceneManager.redraw?.();
    }

    swap(mesh, replacement) {
        const original = mesh.material;
        if (mesh.__origMaterial) mesh.__origMaterial = replacement;  // hovered right now
        else mesh.material = replacement;
        this.swapped.push({ mesh, original, replacement });
    }

    tintMaterial(original, severity, ghost) {
        const make = orig => {
            const color = new THREE.Color(OVERLAY_COLORS[severity]);
            const base = orig?.color ? orig.color.clone() : new THREE.Color(0xffffff);
            const m = new THREE.MeshPhongMaterial({
                color: base.lerp(color, 0.6),
                emissive: color,
                emissiveIntensity: PULSE[severity][0],
                shininess: 30,
                side: orig?.side ?? THREE.FrontSide
            });
            if (ghost) {
                m.transparent = true;
                m.opacity = GHOST_OPACITY;
                m.depthWrite = false;
            }
            m.userData.robotcoreSeverity = severity;
            this.pulsing.push({ material: m, severity });
            return m;
        };
        return Array.isArray(original) ? original.map(make) : make(original);
    }

    // ------------------------------------------------------------- markers

    addMarker(parent, marker, pick = null) {
        marker.userData.isVisualization = true;   // not part of the robot's own meshes
        marker.userData.isRobotcoreMarker = true;
        marker.traverse(o => {
            o.raycast = () => {};                 // keep out of the viewer's own picking
            o.renderOrder = 999;
            if (o.material) {
                o.material.depthTest = false;
                o.material.transparent = true;
            }
            if (pick && o.isMesh) {
                o.userData.robotcorePick = pick;
                this.pickables.push(o);
            }
        });
        parent.add(marker);
        this.markers.push(marker);
        return marker;
    }

    addJointRings() {
        const jointNames = jointsWithIssues(this.report);
        for (const name of jointNames) {
            const joint = this.model.joints?.get(name);
            const obj = joint?.threeObject;
            if (!obj) continue;
            const issues = issuesForJoint(this.report, name);
            const severity = worstSeverity(issues);
            const child = this.report.jointTree?.find(j => j.name === name)?.child;
            const size = linkSize(this.model.links.get(child)?.threeObject);
            const radius = THREE.MathUtils.clamp(size * 0.6, 0.02, 0.12);
            const ring = new THREE.Mesh(
                new THREE.TorusGeometry(radius, radius * 0.12, 10, 48),
                new THREE.MeshBasicMaterial({ color: OVERLAY_COLORS[severity], opacity: 0.95 })
            );
            const axis = new THREE.Vector3(...(joint.axis?.xyz || [0, 0, 1]));
            if (axis.lengthSq() > 0) ring.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), axis.normalize());
            this.addMarker(obj, ring, { title: `Joint ${name}`, issues });
        }
    }

    addComMarkers() {
        for (const issue of this.report.issues) {
            if (issue.code !== 'com-outside-geometry' || !issue.point) continue;
            const obj = this.model.links.get(issue.link)?.threeObject;
            if (!obj) continue;
            const pick = { title: `Centre of mass of ${issue.link}`, issues: [issue] };
            const point = new THREE.Vector3().fromArray(issue.point);
            const dot = new THREE.Mesh(
                new THREE.SphereGeometry(THREE.MathUtils.clamp(linkSize(obj) * 0.15, 0.01, 0.05), 16, 12),
                new THREE.MeshBasicMaterial({ color: OVERLAY_COLORS.com, opacity: 0.95 }));
            dot.position.copy(point);
            this.addMarker(obj, dot, pick);
            const from = ownLocalBox(obj);
            const start = from.isEmpty() ? new THREE.Vector3() : from.getCenter(new THREE.Vector3());
            const line = new THREE.Line(
                new THREE.BufferGeometry().setFromPoints([start, point]),
                new THREE.LineBasicMaterial({ color: OVERLAY_COLORS.com, opacity: 0.9 }));
            this.addMarker(obj, line);
        }
    }

    addOverlapBoxes() {
        const scene = this.sceneManager.scene;
        if (!scene) return;
        for (const issue of this.report.issues) {
            if (issue.code !== 'collision-overlap' || issue.links?.length !== 2) continue;
            const [a, b] = issue.links.map(n => this.model.links.get(n)?.threeObject);
            if (!a || !b) continue;
            const overlap = ownWorldBox(a, true).intersect(ownWorldBox(b, true));
            if (overlap.isEmpty()) continue;
            const size = overlap.getSize(new THREE.Vector3()).max(new THREE.Vector3(0.002, 0.002, 0.002));
            const group = new THREE.Group();
            const fill = new THREE.Mesh(new THREE.BoxGeometry(size.x, size.y, size.z),
                new THREE.MeshBasicMaterial({ color: OVERLAY_COLORS[issue.severity], opacity: 0.45 }));
            group.add(fill);
            group.add(new THREE.LineSegments(new THREE.EdgesGeometry(fill.geometry),
                new THREE.LineBasicMaterial({ color: OVERLAY_COLORS[issue.severity] })));
            group.position.copy(overlap.getCenter(new THREE.Vector3()));
            this.addMarker(scene, group, { title: `Overlap: ${issue.links.join(' and ')}`, issues: [issue] });
        }
    }

    // ------------------------------------------------------------- labels

    addLabels(severities) {
        if (!this.layer) return;
        for (const [name, severity] of severities) {
            const own = this.report.issues.filter(i => i.link === name || (i.links || []).includes(name));
            if (!own.length) continue;   // only its joint has problems; the joint gets the label
            const obj = this.model.links.get(name)?.threeObject;
            if (!obj) continue;
            const box = ownLocalBox(obj);
            const point = box.isEmpty() ? new THREE.Vector3() : box.getCenter(new THREE.Vector3());
            this.addLabel(obj, point, name, worstSeverity(own), own.length,
                () => ({ title: name, issues: issuesForLink(this.report, name) }), name);
        }
        const jointNames = jointsWithIssues(this.report);
        for (const name of jointNames) {
            const obj = this.model.joints?.get(name)?.threeObject;
            if (!obj) continue;
            const issues = issuesForJoint(this.report, name);
            const child = this.report.jointTree?.find(j => j.name === name)?.child;
            this.addLabel(obj, new THREE.Vector3(), name, worstSeverity(issues), issues.length,
                () => ({ title: `Joint ${name}`, issues }), child);
        }
    }

    addLabel(object, point, text, severity, count, content, focusLink) {
        const el = this.doc.createElement('button');
        el.type = 'button';
        el.className = `rc-label rc-label-${severity}`;
        el.textContent = `${SEVERITY_ICONS[severity]} ${text}${count > 1 ? ` (${count})` : ''}`;
        el.addEventListener('pointerenter', e => {
            const { title, issues } = content();
            this.showTooltip(title, issues, e.clientX, e.clientY);
        });
        el.addEventListener('pointermove', e => this.moveTooltip(e.clientX, e.clientY));
        el.addEventListener('pointerleave', () => this.hideTooltip());
        el.addEventListener('click', () => focusLink && this.onFocus(focusLink));
        this.layer.appendChild(el);
        this.anchors.push({ object, point, el });
    }

    updateLabels() {
        const camera = this.sceneManager.camera;
        const canvas = this.sceneManager.canvas;
        if (!camera || !canvas || !this.anchors.length) return;
        const w = canvas.clientWidth, h = canvas.clientHeight;
        const p = new THREE.Vector3();
        for (const { object, point, el } of this.anchors) {
            object.updateMatrixWorld?.();
            p.copy(point).applyMatrix4(object.matrixWorld).project(camera);
            const visible = p.z > -1 && p.z < 1 && Math.abs(p.x) <= 1.2 && Math.abs(p.y) <= 1.2;
            el.style.display = visible ? '' : 'none';
            if (visible) {
                el.style.transform = `translate(${((p.x + 1) / 2) * w}px, ${((1 - p.y) / 2) * h}px) translate(-50%, -140%)`;
            }
        }
    }

    updateBanner() {
        if (!this.banner) return;
        const c = this.report.counts || { error: 0, warning: 0, info: 0 };
        const total = c.error + c.warning + c.info;
        this.banner.hidden = total === 0;
        this.banner.className = `rc-banner rc-banner-${worstSeverity(this.report.issues) || 'info'}`;
        const parts = [];
        if (c.error) parts.push(`${c.error} error${c.error > 1 ? 's' : ''}`);
        if (c.warning) parts.push(`${c.warning} warning${c.warning > 1 ? 's' : ''}`);
        if (c.info) parts.push(`${c.info} note${c.info > 1 ? 's' : ''}`);
        const unplaced = unplacedIssues(this.report).length;
        this.banner.textContent = `${parts.join(' · ')}. Hover a coloured part for details` +
            (unplaced ? `; ${unplaced} more in the Problems list.` : '.');
    }

    // ------------------------------------------------------------- hover

    /** Problems for whatever the pointer is over: a marker first, then a link. */
    describe(object) {
        const pick = object?.userData?.robotcorePick;
        if (pick) return { title: pick.title, issues: sortBySeverity(pick.issues) };
        const name = linkNameOf(object);
        if (!name || !this.report) return null;
        const issues = issuesForLink(this.report, name);
        return issues.length ? { title: name, issues } : null;
    }

    pick(ndc) {
        const model = this.model;
        const camera = this.sceneManager.camera;
        if (!model?.threeObject || !camera) return null;
        this.raycaster.setFromCamera(ndc, camera);
        const hits = [];
        for (const m of this.pickables) {
            if (m.visible !== false) THREE.Mesh.prototype.raycast.call(m, this.raycaster, hits);
        }
        if (hits.length) return hits.sort((a, b) => a.distance - b.distance)[0].object;
        const robotHits = this.raycaster.intersectObject(model.threeObject, true)
            .filter(h => h.object.isMesh && h.object.visible && !inCollider(h.object) && !h.object.userData.isRobotcoreMarker);
        // Look through faded parts and through a see-through oversized mesh
        // (which can enclose the whole robot) to the first part with problems.
        const withProblems = robotHits.filter(h => this.describe(h.object));
        const solid = withProblems.find(h => !isSeeThrough(h.object));
        return (solid || withProblems[0])?.object || null;
    }

    onPointerMove(e) {
        if (!this.report || e.buttons) { this.hideTooltip(); return; }
        const rect = this.sceneManager.canvas.getBoundingClientRect();
        const ndc = new THREE.Vector2(
            ((e.clientX - rect.left) / rect.width) * 2 - 1,
            -((e.clientY - rect.top) / rect.height) * 2 + 1);
        const found = this.describe(this.pick(ndc));
        if (found) this.showTooltip(found.title, found.issues, e.clientX, e.clientY);
        else this.hideTooltip();
    }

    showTooltip(title, issues, x, y) {
        if (!this.tooltip) return;
        const key = title + '|' + issues.length;
        if (this.tooltipKey !== key) {
            this.tooltip.replaceChildren(buildTooltip(this.doc, title, issues));
            this.tooltip.className = `rc-tooltip rc-tooltip-${worstSeverity(issues) || 'ok'}`;
            this.tooltipKey = key;
        }
        this.tooltip.hidden = false;
        this.moveTooltip(x, y);
    }

    moveTooltip(x, y) {
        if (!this.tooltip || this.tooltip.hidden) return;
        const win = this.doc.defaultView || globalThis;
        const width = this.tooltip.offsetWidth || 320, height = this.tooltip.offsetHeight || 120;
        const left = Math.min(x + 16, (win.innerWidth || 1e4) - width - 8);
        const top = Math.min(y + 16, (win.innerHeight || 1e4) - height - 8);
        this.tooltip.style.left = `${Math.max(8, left)}px`;
        this.tooltip.style.top = `${Math.max(8, top)}px`;
    }

    hideTooltip() {
        if (this.tooltip) this.tooltip.hidden = true;
        this.tooltipKey = null;
    }

    // ------------------------------------------------------------- animation

    /** One animation step: pulse the glow and keep labels on their parts. */
    tick(timeMs) {
        const phase = (Math.sin(timeMs / 260) + 1) / 2;
        for (const { material, severity } of this.pulsing) {
            const [base, amp] = PULSE[severity];
            material.emissiveIntensity = base - amp / 2 + amp * phase;
        }
        this.updateLabels();
        this.sceneManager.redraw?.();
    }

    startPulse() {
        const raf = globalThis.requestAnimationFrame;
        if (!raf || this.raf !== null) return;
        let last = 0;
        const step = t => {
            if (this.raf === null) return;
            if (t - last > 45) { this.tick(t); last = t; }   // about 20 updates a second is plenty
            this.raf = raf(step);
        };
        this.raf = raf(step);
    }

    stopPulse() {
        if (this.raf !== null) globalThis.cancelAnimationFrame?.(this.raf);
        this.raf = null;
    }
}

// ----------------------------------------------------------------- helpers

function dimMaterial(original) {
    const make = orig => {
        const m = orig?.clone ? orig.clone() : new THREE.MeshPhongMaterial();
        m.transparent = true;
        m.opacity = DIM_OPACITY;
        m.depthWrite = false;
        return m;
    };
    return Array.isArray(original) ? original.map(make) : make(original);
}

function disposeMaterial(material) {
    if (Array.isArray(material)) material.forEach(m => m?.dispose?.());
    else material?.dispose?.();
}

function isSeeThrough(mesh) {
    const m = Array.isArray(mesh.material) ? mesh.material[0] : mesh.material;
    return Boolean(m?.transparent && m.opacity <= DIM_OPACITY);
}

function inCollider(object) {
    for (let o = object; o; o = o.parent) if (o.isURDFCollider) return true;
    return false;
}

/** Meshes of a link's own visuals (not those of child links). */
export function ownVisualMeshes(linkObj) {
    const meshes = [];
    for (const c of linkObj.children) {
        if (!c.isURDFVisual) continue;
        c.traverse(o => { if (o.isMesh && !o.userData.isRobotcoreMarker) meshes.push(o); });
    }
    return meshes;
}

function ownShapes(linkObj, collidersOnly = false) {
    return linkObj.children.filter(c => c.isURDFCollider || (!collidersOnly && c.isURDFVisual));
}

function eachMesh(roots, fn) {
    for (const r of roots) r.traverse(o => { if (o.isMesh && o.geometry && !o.userData.isRobotcoreMarker) fn(o); });
}

export function ownLocalBox(linkObj) {
    linkObj.updateMatrixWorld(true);
    const inv = linkObj.matrixWorld.clone().invert();
    const box = new THREE.Box3();
    eachMesh(ownShapes(linkObj), mesh => {
        if (!mesh.geometry.boundingBox) mesh.geometry.computeBoundingBox();
        box.union(mesh.geometry.boundingBox.clone().applyMatrix4(inv.clone().multiply(mesh.matrixWorld)));
    });
    return box;
}

export function ownWorldBox(linkObj, collidersOnly = false) {
    linkObj.updateMatrixWorld(true);
    const box = new THREE.Box3();
    eachMesh(ownShapes(linkObj, collidersOnly), mesh => {
        if (!mesh.geometry.boundingBox) mesh.geometry.computeBoundingBox();
        box.union(mesh.geometry.boundingBox.clone().applyMatrix4(mesh.matrixWorld));
    });
    return box;
}

/** Size of a link from its collision shapes (visuals may be scaled wrong). */
function linkSize(linkObj) {
    if (!linkObj) return 0.05;
    let box = ownWorldBox(linkObj, true);
    if (box.isEmpty()) box = ownWorldBox(linkObj);
    if (box.isEmpty()) return 0.05;
    const s = box.getSize(new THREE.Vector3());
    return Math.max(s.x, s.y, s.z);
}
