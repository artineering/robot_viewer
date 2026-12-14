/**
 * ProblemReport - runs the URDF checks for a loaded robot and merges in any
 * findings robot.core wrote next to the URDF (<robot file>.issues.json).
 * See docs/robotcore-problems.md for the issue format.
 */
import { checkURDF, parseInertials } from './URDFChecker.js';
import { checkGeometry } from './GeometryChecks.js';
import { resolveFileFromMap } from '../utils/FileUtils.js';

export const SEVERITY_ORDER = { error: 0, warning: 1, info: 2 };

/** True if a mesh path in the URDF matches a dropped file. */
export function makeMeshExists(fileMap, urdfPath = '') {
    if (!fileMap || fileMap.size === 0) return null;  // nothing dropped: can't tell
    const baseDir = urdfPath.includes('/') ? urdfPath.slice(0, urdfPath.lastIndexOf('/')) : '';
    const keys = [...fileMap.keys()];
    return (filename) => {
        if (/^(https?|blob|data):/.test(filename)) return true;
        if (resolveFileFromMap(filename, fileMap, { baseDir })) return true;
        const tail = filename.replace(/^package:\/\/[^/]+\//, '').replace(/^file:\/\//, '').replace(/^\.?\//, '');
        return keys.some(k => k === tail || k.endsWith('/' + tail));
    };
}

/** Find and read robot.core's sidecar, if one was dropped with the URDF. */
export async function readSidecar(fileMap, urdfPath = '') {
    if (!fileMap || !urdfPath) return [];
    const stem = urdfPath.replace(/\.(urdf|xacro|xml)$/i, '');
    const wanted = [`${stem}.issues.json`, `${stem.split('/').pop()}.issues.json`];
    const key = [...fileMap.keys()].find(k => wanted.some(w => k === w || k.endsWith('/' + w)));
    if (!key) return [];
    try {
        const parsed = JSON.parse(await fileMap.get(key).text());
        const list = Array.isArray(parsed) ? parsed : parsed.issues;
        if (!Array.isArray(list)) return [];
        return list
            .filter(i => i && typeof i.message === 'string')
            .map(i => ({
                severity: SEVERITY_ORDER[i.severity] !== undefined ? i.severity : 'warning',
                code: typeof i.code === 'string' ? i.code : 'robotcore',
                message: i.message,
                ...(typeof i.link === 'string' ? { link: i.link } : {}),
                ...(typeof i.joint === 'string' ? { joint: i.joint } : {}),
                ...(Array.isArray(i.links) ? { links: i.links.filter(l => typeof l === 'string') } : {}),
                source: 'robot.core'
            }));
    } catch {
        return [{ severity: 'warning', code: 'sidecar-unreadable', message: `Could not read ${key}.`, source: 'viewer' }];
    }
}

/**
 * @returns {Promise<{issues: object[], counts: {error:number, warning:number, info:number}, jointTree: object[]}>}
 */
export async function buildReport({ urdfText, model, fileMap, urdfPath }) {
    const structure = checkURDF(urdfText, { meshExists: makeMeshExists(fileMap, urdfPath) });
    let geometry = [];
    if (model) {
        try {
            geometry = checkGeometry(model, parseInertials(urdfText), structure.jointTree);
        } catch (err) {
            geometry = [{ severity: 'info', code: 'geometry-failed', message: `Geometry checks stopped: ${err.message}`, source: 'viewer' }];
        }
    }
    const sidecar = await readSidecar(fileMap, urdfPath);
    const issues = dedupe([...sidecar, ...structure.issues, ...geometry])
        .sort((a, b) => SEVERITY_ORDER[a.severity] - SEVERITY_ORDER[b.severity]);
    const counts = { error: 0, warning: 0, info: 0 };
    for (const i of issues) counts[i.severity]++;
    return { issues, counts, jointTree: structure.jointTree };
}

/** robot.core and the viewer share messages, so drop exact repeats. */
function dedupe(issues) {
    const seen = new Set();
    return issues.filter(i => {
        const key = `${i.severity}|${i.message}`;
        if (seen.has(key)) return false;
        seen.add(key);
        return true;
    });
}
