/**
 * Runs a loaded URDF robot under MuJoCo physics.
 *
 * Unlike the MJCF path, which builds a second Three.js copy of the robot from
 * MuJoCo's geoms, this drives the URDF model the viewer already shows: every
 * frame the root link is placed where MuJoCo says the robot is and every joint
 * is set to MuJoCo's joint position. Colours, meshes, the problems overlay and
 * the joint axes therefore stay exactly as they were.
 *
 * Joint sliders become position targets: changing a wheel's angle makes its
 * motor turn the wheel there, and the robot rolls on the floor.
 */
import * as THREE from 'three';
import { urdfToMJCF } from './URDFToMJCF.js';
import { servoVelocity } from './JointServo.js';
import { toBinarySTL } from './STLFormat.js';
import { ModelLoaderFactory } from '../loaders/ModelLoaderFactory.js';

const VFS_DIR = '/working/urdf_physics';

export class URDFPhysicsSession {
    /**
     * @param {object} mujoco - loaded MuJoCo WASM module
     * @param {object} sceneManager - the viewer's SceneManager (ground plane)
     */
    constructor(mujoco, sceneManager) {
        this.mujoco = mujoco;
        this.sceneManager = sceneManager;
        this.model = null;      // MuJoCo MjModel
        this.data = null;       // MuJoCo MjData
        this.robotModel = null; // UnifiedRobotModel shown in the viewer
        this.joints = [];       // driven joints with MuJoCo addresses
        this.allJoints = [];    // every simulated joint (incl. mimic) with qpos address
        this.targets = new Map();
        this.startValues = new Map();
        this.freeBase = true;
        this.rootQposAdr = -1;
        this.startTransform = null;
        this.taggedMeshes = [];
        this.warnings = [];
        this.xml = '';
        this.time = 0;
    }

    /**
     * Build the MuJoCo scene for a URDF model.
     * @param {UnifiedRobotModel} robotModel
     * @param {Map<string, File>} fileMap - files the user loaded
     * @param {string} fileName - path of the URDF in fileMap
     */
    async load(robotModel, fileMap, fileName) {
        const urdfText = robotModel.sourceXML;
        if (!urdfText) throw new Error('This URDF model has no source text to simulate.');
        const robot = robotModel.threeObject;
        this.robotModel = robotModel;

        // Start from where the robot is drawn now.
        this.startTransform = {
            position: robot.position.clone(),
            quaternion: robot.quaternion.clone()
        };
        const { up, floorHeight } = this.floorInRobotFrame(robot);
        const q = robot.quaternion;

        const meshFiles = await this.writeCollisionMeshes(urdfText, fileMap || new Map(), fileName || '');
        const result = urdfToMJCF(urdfText, {
            meshFiles,
            meshBox: (link, index) => this.colliderBox(link, index),
            up,
            floorHeight,
            rootPos: robot.position.toArray(),
            rootQuat: [q.w, q.x, q.y, q.z]
        });
        this.xml = result.xml;
        this.warnings = result.warnings;
        this.freeBase = result.freeBase;
        result.warnings.forEach(w => console.warn('URDF physics:', w));

        const xmlPath = `${VFS_DIR}/robot.xml`;
        this.ensureDir(xmlPath);
        this.mujoco.FS.writeFile(xmlPath, result.xml);
        try {
            this.model = this.mujoco.MjModel.loadFromXML(xmlPath);
        } catch (error) {
            // The WASM build reports only the kind of error (mjXError for the
            // generated XML, mjCError while compiling), not MuJoCo's text.
            const kind = error?.name || error?.message || String(error);
            const notes = result.warnings.length ? `\n\n${result.warnings.join('\n')}` : '';
            throw new Error(`MuJoCo could not build this robot (${kind}). Check the robot's problems list and its collision meshes.${notes}`);
        }
        this.data = new this.mujoco.MjData(this.model);

        const jointId = name => this.mujoco.mj_name2id(this.model, this.mujoco.mjtObj.mjOBJ_JOINT.value, name);
        const actuatorId = name => this.mujoco.mj_name2id(this.model, this.mujoco.mjtObj.mjOBJ_ACTUATOR.value, name);
        this.allJoints = result.joints.map(j => {
            const id = jointId(j.name);
            return { ...j, qposAdr: this.model.jnt_qposadr[id], dofAdr: this.model.jnt_dofadr[id],
                actuatorId: j.actuator ? actuatorId(j.actuator) : -1 };
        });
        this.joints = this.allJoints.filter(j => j.actuatorId >= 0);
        if (this.freeBase) {
            const free = [...Array(this.model.njnt).keys()].find(i => this.model.jnt_type[i] === this.mujoco.mjtJoint.mjJNT_FREE.value);
            this.rootQposAdr = free === undefined ? -1 : this.model.jnt_qposadr[free];
        }

        this.startValues = new Map();
        for (const j of this.allJoints) {
            const value = robotModel.joints.get(j.name)?.currentValue;
            this.startValues.set(j.name, Number.isFinite(value) ? value : 0);
        }
        this.tagBodies();
        this.reset();
        return result;
    }

    /** Put the robot back where it started, targets included. */
    reset() {
        if (!this.model) return new Map();
        this.mujoco.mj_resetData(this.model, this.data);
        for (const j of this.allJoints) {
            this.data.qpos[j.qposAdr] = this.startValues.get(j.name) ?? 0;
        }
        this.targets = new Map(this.joints.map(j => [j.name, this.startValues.get(j.name) ?? 0]));
        this.mujoco.mj_forward(this.model, this.data);
        this.time = 0;
        this.applyPose();
        return new Map(this.startValues);
    }

    /** Position target for one joint, e.g. from its slider. */
    setTarget(jointName, value) {
        if (this.targets.has(jointName) && Number.isFinite(value)) {
            this.targets.set(jointName, value);
            return true;
        }
        return false;
    }

    /**
     * Advance the simulation by `seconds` (steps at the model's timestep).
     * @param {number} seconds
     * @param {null|{bodyID: number, force: number[], point: number[]}} [push]
     *        force and point in the robot's parent frame
     */
    step(seconds, push = null) {
        if (!this.model) return;
        const dt = this.model.opt.timestep;
        const steps = Math.max(0, Math.round(seconds / dt));
        for (let i = 0; i < steps; i++) {
            for (const j of this.joints) {
                this.data.ctrl[j.actuatorId] = servoVelocity(j, this.targets.get(j.name), this.data.qpos[j.qposAdr]);
            }
            const applied = this.data.qfrc_applied;
            for (let k = 0; k < applied.length; k++) applied[k] = 0;
            if (push && push.bodyID > 0) {
                this.mujoco.mj_applyFT(this.model, this.data, push.force, [0, 0, 0], push.point, push.bodyID, applied);
            }
            this.mujoco.mj_step(this.model, this.data);
        }
        this.time += steps * dt;
    }

    /** Draw the URDF model in the pose MuJoCo computed. */
    applyPose() {
        const robot = this.robotModel?.threeObject;
        if (!robot || !this.data) return;
        if (this.rootQposAdr >= 0) {
            const q = this.data.qpos;
            const a = this.rootQposAdr;
            robot.position.set(q[a], q[a + 1], q[a + 2]);
            robot.quaternion.set(q[a + 4], q[a + 5], q[a + 6], q[a + 3]).normalize();
        }
        for (const j of this.allJoints) {
            const urdfJoint = this.robotModel.joints.get(j.name)?.threeObject;
            if (!urdfJoint?.setJointValue) continue;
            // Physics may sit a hair past a limit; do not let the loader clamp it away.
            const ignore = urdfJoint.ignoreLimits;
            urdfJoint.ignoreLimits = true;
            urdfJoint.setJointValue(this.data.qpos[j.qposAdr]);
            urdfJoint.ignoreLimits = ignore;
        }
        robot.updateMatrixWorld(true);
    }

    /** Joint position MuJoCo computed (rad or m). */
    jointPosition(jointName) {
        const j = this.allJoints.find(x => x.name === jointName);
        return j && this.data ? this.data.qpos[j.qposAdr] : undefined;
    }

    /** Root link position in the robot's parent frame. */
    rootPosition() {
        if (!this.data || this.rootQposAdr < 0) return null;
        const a = this.rootQposAdr;
        return [this.data.qpos[a], this.data.qpos[a + 1], this.data.qpos[a + 2]];
    }

    bodyMass(bodyID) {
        return this.model ? this.model.body_mass[bodyID] : 0;
    }

    /** Scene-space point -> the robot parent's frame (MuJoCo's world). */
    sceneToSimPoint(point) {
        const parent = this.robotModel?.threeObject?.parent;
        return parent ? parent.worldToLocal(point.clone()) : point.clone();
    }

    /** Scene-space vector (e.g. a force) -> the robot parent's frame. */
    sceneToSimVector(vector) {
        const parent = this.robotModel?.threeObject?.parent;
        if (!parent) return vector.clone();
        const q = parent.getWorldQuaternion(new THREE.Quaternion()).invert();
        return vector.clone().applyQuaternion(q);
    }

    /** Free MuJoCo memory and put the URDF model back as the user left it. */
    dispose() {
        for (const mesh of this.taggedMeshes) delete mesh.bodyID;
        this.taggedMeshes = [];
        const robot = this.robotModel?.threeObject;
        if (robot && this.startTransform) {
            robot.position.copy(this.startTransform.position);
            robot.quaternion.copy(this.startTransform.quaternion);
        }
        if (this.robotModel) {
            for (const [name, joint] of this.robotModel.joints) {
                if (joint.threeObject?.setJointValue && Number.isFinite(joint.currentValue)) {
                    ModelLoaderFactory.setJointAngle(this.robotModel, name, joint.currentValue, false, false);
                }
            }
            robot?.updateMatrixWorld(true);
        }
        this.data?.delete?.();
        this.model?.delete?.();
        this.data = null;
        this.model = null;
        this.robotModel = null;
    }

    // ---- helpers -------------------------------------------------------

    /** The viewer's ground plane, expressed in the robot parent's frame. */
    floorInRobotFrame(robot) {
        const parent = robot.parent;
        const groundY = this.sceneManager?.groundPlane?.position?.y ?? 0;
        if (!parent) return { up: [0, 0, 1], floorHeight: 0 };
        parent.updateMatrixWorld(true);
        const inverse = parent.matrixWorld.clone().invert();
        const point = new THREE.Vector3(0, groundY, 0).applyMatrix4(inverse);
        const up = new THREE.Vector3(0, 1, 0).transformDirection(inverse);
        return { up: up.toArray(), floorHeight: point.dot(up) };
    }

    /**
     * Copy collision meshes MuJoCo can read into its file system.
     * @returns {Promise<Map<string,string>>} URDF filename -> path next to robot.xml
     */
    async writeCollisionMeshes(urdfText, fileMap, fileName) {
        const files = new Map();
        const doc = new DOMParser().parseFromString(urdfText, 'text/xml');
        const names = new Set();
        for (const collision of doc.getElementsByTagName('collision')) {
            for (const mesh of collision.getElementsByTagName('mesh')) {
                const filename = mesh.getAttribute('filename');
                if (filename) names.add(filename);
            }
        }
        let index = 0;
        for (const filename of names) {
            const ext = filename.split('.').pop().toLowerCase();
            if (ext !== 'stl' && ext !== 'obj') continue;
            const match = filename.match(/^package:\/\/([^/]+)\/(.*)$/);
            const [pkg, path] = match ? [match[1], match[2]] : [null, filename.replace(/^file:\/\//, '')];
            let buffer = null;
            try {
                buffer = await ModelLoaderFactory.resolveURDFPath(path, pkg, fileMap, fileName);
            } catch (error) {
                buffer = null;
            }
            if (!buffer || buffer.byteLength === 0) continue;
            const relative = `meshes/m${index++}.${ext}`;
            const target = `${VFS_DIR}/${relative}`;
            this.ensureDir(target);
            this.mujoco.FS.writeFile(target, ext === 'stl' ? toBinarySTL(buffer) : new Uint8Array(buffer));
            files.set(filename, relative);
        }
        return files;
    }

    /** Bounding box of a loaded collision mesh, in its collider's frame. */
    colliderBox(linkName, index) {
        const link = this.robotModel?.links?.get(linkName)?.threeObject;
        const collider = link?.children?.filter(c => c.isURDFCollider)[index];
        if (!collider) return null;
        collider.updateMatrixWorld(true);
        const inverse = collider.matrixWorld.clone().invert();
        const box = new THREE.Box3();
        const part = new THREE.Box3();
        collider.traverse(child => {
            if (!child.isMesh || !child.geometry) return;
            if (!child.geometry.boundingBox) child.geometry.computeBoundingBox();
            part.copy(child.geometry.boundingBox).applyMatrix4(inverse.clone().multiply(child.matrixWorld));
            box.union(part);
        });
        if (box.isEmpty()) return null;
        // Box3 in collider frame includes the collider's own scale, which the
        // URDF <mesh scale> already applied, so these are real sizes.
        return {
            center: box.getCenter(new THREE.Vector3()).toArray(),
            halfSize: box.getSize(new THREE.Vector3()).multiplyScalar(0.5).toArray()
        };
    }

    /** Mark the URDF link meshes with MuJoCo body ids so they can be pushed. */
    tagBodies() {
        const bodyId = name => this.mujoco.mj_name2id(this.model, this.mujoco.mjtObj.mjOBJ_BODY.value, name);
        for (const [name, link] of this.robotModel.links) {
            const id = bodyId(name);
            if (id <= 0 || !link.threeObject) continue;
            const visit = (object) => {
                for (const child of object.children) {
                    if (child.isURDFJoint || child.isURDFLink) continue;
                    if (child.isMesh) {
                        child.bodyID = id;
                        this.taggedMeshes.push(child);
                    }
                    visit(child);
                }
            };
            visit(link.threeObject);
        }
    }

    ensureDir(fullPath) {
        const parts = fullPath.split('/');
        let acc = '';
        for (let i = 1; i < parts.length - 1; i++) {
            acc += '/' + parts[i];
            if (!this.mujoco.FS.analyzePath(acc).exists) this.mujoco.FS.mkdir(acc);
        }
    }
}
