/**
 * ProblemsPanel - lists URDF design problems, with a fix for each, and has
 * ProblemOverlay mark them on the robot (glowing parts, labels, rings and
 * hover tooltips). Clicking a row or a label highlights the link (or the
 * joint's child link) and frames it.
 *
 * Everything lives under src/robotcore so upstream merges stay simple; main.js
 * only creates the panel and calls update() when a URDF finishes loading.
 */
import * as THREE from 'three';
import { buildReport } from './ProblemReport.js';
import { ProblemOverlay, ownWorldBox } from './ProblemOverlay.js';
import { fixHint, SEVERITY_ICONS } from './ProblemHints.js';
import './problems-panel.css';

const PANEL_ID = 'floating-problems-panel';
const BUTTON_ID = 'toggle-problems-panel';

export class ProblemsPanel {
    constructor({ sceneManager, panelManager }) {
        this.sceneManager = sceneManager;
        this.panelManager = panelManager;
        this.model = null;
        this.report = null;
        this.context = null;
        this.showMarkers = true;
        this.overlayOptions = { dim: true, labels: true };
        this.overlay = new ProblemOverlay({ sceneManager, onFocus: name => this.focusLink(name) });
        this.buildDom();
    }

    // ------------------------------------------------------------- DOM

    buildDom() {
        const panel = document.createElement('div');
        panel.id = PANEL_ID;
        panel.className = 'floating-panel';
        panel.style.display = 'none';
        panel.innerHTML = `
            <div class="floating-panel-header">
                <span>Problems</span>
                <span class="rc-counts"></span>
                <button class="rc-close" title="Close">✕</button>
            </div>
            <div class="rc-toolbar">
                <label><input type="checkbox" class="rc-show" checked> Show on robot</label>
                <label><input type="checkbox" class="rc-dim" checked> Fade the rest</label>
                <label><input type="checkbox" class="rc-labels" checked> Labels</label>
                <select class="rc-filter">
                    <option value="all">All</option>
                    <option value="error">Errors</option>
                    <option value="warning">Warnings</option>
                    <option value="info">Notes</option>
                </select>
                <button class="rc-recheck" title="Check again at the current joint pose">Check again</button>
            </div>
            <ul class="rc-list"></ul>`;
        document.body.appendChild(panel);
        this.panel = panel;
        this.list = panel.querySelector('.rc-list');
        this.countsEl = panel.querySelector('.rc-counts');

        panel.querySelector('.rc-close').addEventListener('click', () => this.setVisible(false));
        panel.querySelector('.rc-show').addEventListener('change', e => {
            this.showMarkers = e.target.checked;
            this.drawMarkers();
        });
        panel.querySelector('.rc-dim').addEventListener('change', e => {
            this.overlayOptions.dim = e.target.checked;
            this.drawMarkers();
        });
        panel.querySelector('.rc-labels').addEventListener('change', e => {
            this.overlayOptions.labels = e.target.checked;
            this.drawMarkers();
        });
        panel.querySelector('.rc-filter').addEventListener('change', () => this.renderList());
        panel.querySelector('.rc-recheck').addEventListener('click', () => this.recheck());

        const bar = document.querySelector('.control-bar-panels');
        if (bar) {
            const button = document.createElement('button');
            button.className = 'tool-button';
            button.id = BUTTON_ID;
            button.innerHTML = '<span class="tool-button-text">Problems</span><span class="rc-badge" hidden></span>';
            button.addEventListener('click', () => this.setVisible(this.panel.style.display === 'none'));
            const editor = document.getElementById('open-editor-btn');
            bar.insertBefore(button, editor || null);
            this.button = button;
            this.badge = button.querySelector('.rc-badge');
        }

        this.panelManager?.registerPanel(PANEL_ID);
    }

    setVisible(visible) {
        this.panel.style.display = visible ? 'flex' : 'none';
        this.button?.classList.toggle('active', visible);
    }

    // ------------------------------------------------------------- data

    /**
     * Check a newly loaded robot. Call after the scene's 'modelReady' event,
     * because meshes load asynchronously.
     */
    async update({ model, urdfText, fileMap, urdfPath }) {
        this.clearMarkers();
        this.model = model;
        this.context = { urdfText, fileMap, urdfPath };
        if (!model || !urdfText) {
            this.report = null;
            this.renderList();
            return;
        }
        this.report = await buildReport({ urdfText, model, fileMap, urdfPath });
        this.renderList();
        this.drawMarkers();
        if (this.report.counts.error > 0) this.setVisible(true);
    }

    async recheck() {
        if (this.model && this.context) await this.update({ model: this.model, ...this.context });
    }

    clear() {
        this.update({ model: null });
    }

    renderList() {
        const report = this.report;
        const counts = report?.counts || { error: 0, warning: 0, info: 0 };
        this.countsEl.textContent = report
            ? `${counts.error} errors · ${counts.warning} warnings · ${counts.info} notes`
            : '';
        if (this.badge) {
            const n = counts.error + counts.warning;
            this.badge.hidden = n === 0;
            this.badge.textContent = String(n);
            this.badge.className = 'rc-badge' + (counts.error ? ' rc-badge-error' : '');
        }

        this.list.replaceChildren();
        if (!report) {
            this.list.appendChild(row('info', 'Load a URDF to check it.'));
            return;
        }
        const filter = this.panel.querySelector('.rc-filter').value || 'all';
        const shown = report.issues.filter(i => filter === 'all' || i.severity === filter);
        if (report.issues.length === 0) {
            this.list.appendChild(row('ok', 'No problems found.'));
            return;
        }
        for (const issue of shown) {
            const li = row(issue.severity, issue.message);
            const where = issue.link || issue.joint || (issue.links || []).join(', ');
            if (where || issue.source === 'robot.core') {
                const meta = document.createElement('div');
                meta.className = 'rc-meta';
                meta.textContent = [where, issue.code, issue.source === 'robot.core' ? 'from robot.core' : '']
                    .filter(Boolean).join(' · ');
                li.appendChild(meta);
            }
            const hint = fixHint(issue);
            if (hint) {
                const fix = document.createElement('div');
                fix.className = 'rc-fix';
                fix.textContent = `Fix: ${hint}`;
                li.appendChild(fix);
            }
            if (this.targetLinks(issue).length) {
                li.classList.add('rc-clickable');
                li.addEventListener('click', () => this.focus(issue));
            }
            this.list.appendChild(li);
        }
    }

    /** Link names an issue points at; a joint points at its child link. */
    targetLinks(issue) {
        const names = [];
        if (issue.link) names.push(issue.link);
        if (issue.links) names.push(...issue.links);
        if (issue.joint && !issue.link) {
            const j = this.report?.jointTree.find(t => t.name === issue.joint);
            if (j?.child) names.push(j.child);
        }
        return names.filter(n => this.model?.links?.has(n));
    }

    focus(issue) {
        this.focusLinks(this.targetLinks(issue));
    }

    focusLink(name) {
        this.focusLinks([name].filter(n => this.model?.links?.has(n)));
    }

    focusLinks(names) {
        if (!names.length) return;
        const link = this.model.links.get(names[0]);
        this.sceneManager.highlightManager?.highlightLink(link, this.model);

        const box = new THREE.Box3();
        for (const n of names) {
            const obj = this.model.links.get(n)?.threeObject;
            if (!obj) continue;
            // Collision shapes give the real size even when a mesh is scaled wrong.
            const own = ownWorldBox(obj, true);
            box.union(own.isEmpty() ? ownWorldBox(obj) : own);
        }
        if (box.isEmpty()) {
            const p = link.threeObject?.getWorldPosition(new THREE.Vector3());
            if (p) box.setFromCenterAndSize(p, new THREE.Vector3(0.2, 0.2, 0.2));
        }
        if (!box.isEmpty()) {
            const size = box.getSize(new THREE.Vector3());
            const center = box.getCenter(new THREE.Vector3());
            this.sceneManager.fitCameraToModel?.(box, center, size);
        }
        this.sceneManager.redraw?.();
    }

    // ------------------------------------------------------------- markers

    clearMarkers() {
        this.overlay.clear();
    }

    drawMarkers() {
        this.overlay.clear();
        if (!this.showMarkers || !this.report || !this.model?.threeObject) return;
        this.overlay.show(this.model, this.report, this.overlayOptions);
    }
}

// ----------------------------------------------------------------- helpers

function row(severity, text) {
    const li = document.createElement('li');
    li.className = `rc-row rc-${severity}`;
    const icon = document.createElement('span');
    icon.className = 'rc-icon';
    icon.textContent = SEVERITY_ICONS[severity] || '';
    const msg = document.createElement('span');
    msg.className = 'rc-msg';
    msg.textContent = text;
    li.append(icon, msg);
    return li;
}
