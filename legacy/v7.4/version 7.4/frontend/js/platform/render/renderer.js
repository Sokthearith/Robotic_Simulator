// Rendering engine: draws a RobotDescription (from the D-H model or a URDF) in a CAD style.
//
//   const view = await createRenderer(container, { onPick, interactive: true });
//   await view.setRobot(description, { meshes: meshLibrary });
//   view.setPose({ joint_1: 0.3, ... });       // forward kinematics -> link transforms
//   view.setSelected('joint_2'); view.setView('front'); view.setProjection('ortho');
//
// Scene graph: one Group per link (matrixAutoUpdate off, world matrix from FK) holding its
// visual meshes; outline edges (EdgesGeometry) give the CAD drawing look. Rendering is on
// demand: a frame is drawn only when the pose, the camera or the theme changed.

import { buildHierarchy } from '../model/hierarchy.js';
import { isMovable } from '../model/description.js';
import { linkTransforms, jointFrames } from '../sim/fk.js';
import { fromXyzRpy } from '../math.js';
import { createMaterials, cloneForLink, setGlow } from './materials.js';
import { createLighting } from './lighting.js';
import { enableShadows, fitShadow, createFloor } from './shadows.js';
import { CameraRig } from './camera.js';
import { buildDhParts, primitive, dhRadius } from './geometry.js';

const EDGE_ANGLE = 28;

function toMatrix4(THREE, T) {
    return new THREE.Matrix4().set(
        T[0][0], T[0][1], T[0][2], T[0][3],
        T[1][0], T[1][1], T[1][2], T[1][3],
        T[2][0], T[2][1], T[2][2], T[2][3],
        0, 0, 0, 1,
    );
}

export async function createRenderer(container, options = {}) {
    const THREE = await import('three');
    const { OrbitControls } = await import('three/addons/controls/OrbitControls.js');
    const view = new RobotRenderer(THREE, OrbitControls, container, options);
    await view.init();
    return view;
}

export class RobotRenderer {
    constructor(THREE, OrbitControls, container, options) {
        this.THREE = THREE;
        this.container = container;
        this.options = options;
        this.description = null;
        this.hierarchy = null;
        this.pose = {};
        this.links = new Map();          // linkName -> {group, materials: Set}
        this.selected = null;
        this.status = new Map();         // jointName -> 'online' | 'fault'
        this.appear = new Map();         // jointName -> start time
        this.flags = { edges: true, shadows: true, frames: false, grid: true };
        this.dirty = true;
        this.buildToken = 0;

        const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true, preserveDrawingBuffer: !!options.screenshots });
        renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
        renderer.toneMapping = THREE.ACESFilmicToneMapping;
        renderer.toneMappingExposure = 1.05;
        renderer.setClearColor(0x000000, 0);
        container.appendChild(renderer.domElement);
        renderer.domElement.classList.add('cad-canvas');
        this.renderer = renderer;
        this.scene = new THREE.Scene();
        this.rig = new CameraRig(THREE, OrbitControls, renderer.domElement);
        this.rig.onChange(() => this._requestRender());
        this.rig.controls.addEventListener('change', () => this._requestRender());
        this.materials = createMaterials(THREE);
        this.root = new THREE.Group();
        this.scene.add(this.root);
        this.helpers = new THREE.Group();
        this.scene.add(this.helpers);
    }

    async init() {
        const THREE = this.THREE;
        this.lights = await createLighting(THREE, this.renderer, this.scene);
        enableShadows(THREE, this.renderer, this.lights.key);
        this.floor = createFloor(THREE);
        this.scene.add(this.floor.group);
        this.floor.build(2, 0.1, this._isDark());
        this.raycaster = new THREE.Raycaster();
        const dom = this.renderer.domElement;
        dom.addEventListener('pointerdown', ev => {
            this.downAt = [ev.clientX, ev.clientY];
        });
        dom.addEventListener('pointerup', ev => this._pick(ev));
        this.resizeObserver = new ResizeObserver(() => this._resize());
        this.resizeObserver.observe(this.container);
        this.themeObserver = new MutationObserver(() => this._applyTheme());
        this.themeObserver.observe(document.documentElement, { attributes: true, attributeFilter: ['class'] });
        this._applyTheme();
        this._resize();
        this._loop = this._loop.bind(this);
        requestAnimationFrame(this._loop);
    }

    // ------------------------------------------------------------ robot
    async setRobot(description, { meshes = null, reframe = true } = {}) {
        const token = ++this.buildToken;
        const THREE = this.THREE;
        const hierarchy = buildHierarchy(description);
        const groups = new Map();
        for (const link of description.links) {
            const group = new THREE.Group();
            group.matrixAutoUpdate = false;
            group.userData.link = link.name;
            groups.set(link.name, { group, materials: new Set(), store: new Map() });
        }
        const addPart = (linkName, object, matrix, fallbackMaterial = null) => {
            const entry = groups.get(linkName);
            if (!entry) return;
            const holder = new THREE.Group();
            holder.matrixAutoUpdate = false;
            holder.matrix.copy(matrix);
            holder.add(object);
            entry.group.add(holder);
            this._dress(object, entry, fallbackMaterial, linkName);
        };

        if (description.dh) {
            // parts are placed from the description's own zero-pose link frames (base mount included)
            const zero = linkTransforms(description, hierarchy, {});
            const frameZero = name => {
                const T = zero.get(name);
                return T ? toMatrix4(THREE, T) : null;
            };
            const parts = await buildDhParts(THREE, description.dh, frameZero);
            for (const [linkName, list] of parts) {
                for (const { object, matrix } of list) addPart(linkName, object, matrix);
            }
        } else {
            const pending = [];
            for (const link of description.links) {
                for (const visual of link.visuals || []) {
                    const matrix = toMatrix4(THREE, fromXyzRpy(visual.origin?.xyz, visual.origin?.rpy));
                    const color = visual.material?.color || (visual.material?.name ? description.materials?.[visual.material.name] : null);
                    const material = color ? this.materials.fromColor(color) : this.materials.get('aluminium');
                    if (visual.geometry.type === 'mesh') {
                        const scale = new THREE.Matrix4().makeScale(...(visual.geometry.scale || [1, 1, 1]));
                        const placeholder = primitive(THREE, { type: 'box', size: [0.03, 0.03, 0.03] });
                        addPart(link.name, placeholder, matrix.clone().multiply(scale), material);
                        if (meshes) {
                            pending.push(meshes.load(THREE, visual.geometry.filename).then(object => {
                                if (!object || token !== this.buildToken) return;
                                placeholder.parent.add(object);
                                placeholder.parent.remove(placeholder);
                                this._dress(object, groups.get(link.name), material, link.name);
                                this._requestRender();
                            }).catch(err => console.warn('mesh', visual.geometry.filename, err)));
                        }
                    } else {
                        const object = primitive(THREE, visual.geometry);
                        if (object) addPart(link.name, object, matrix, material);
                    }
                }
            }
            Promise.all(pending).then(() => {
                if (token !== this.buildToken) return;
                this.fit(this.rig.view, false);
                this.options.onGeometry?.();            // meshes loaded: colliders can be measured
            });
        }
        if (token !== this.buildToken) return;            // a newer robot arrived while building

        this._clearRobot();
        this.description = description;
        this.hierarchy = hierarchy;
        this.links = groups;
        for (const { group } of groups.values()) this.root.add(group);
        this._buildFrames();
        this._buildStatusRings();
        this.setPose(this.pose, { force: true });
        this._applyFlags();
        this._applySelection();
        if (reframe) this.fit(this.rig.view, false);
        this._requestRender();
        this.options.onGeometry?.();
    }

    // Collision capsules measured from the drawn geometry: one per mesh, in its own geometry
    // frame (so long parts stay long and thin), returned in the LINK frame in metres.
    // Tiny details (bolts, glands) are skipped.
    colliders({ minSize = 0.004 } = {}) {
        const THREE = this.THREE;
        this.root.updateMatrixWorld(true);
        const out = [];
        const inverse = new THREE.Matrix4();
        const rel = new THREE.Matrix4();
        const scale = new THREE.Vector3();
        for (const [link, entry] of this.links) {
            inverse.copy(entry.group.matrixWorld).invert();
            entry.group.traverse(node => {
                if (!node.isMesh || node.userData.isEdge || node.userData.noEdges || !node.geometry) return;
                if (!node.geometry.boundingBox) node.geometry.computeBoundingBox();
                const box = node.geometry.boundingBox;
                if (!box || box.isEmpty()) return;
                rel.multiplyMatrices(inverse, node.matrixWorld);
                rel.decompose(new THREE.Vector3(), new THREE.Quaternion(), scale);
                const size = box.getSize(new THREE.Vector3()).multiply(new THREE.Vector3(Math.abs(scale.x), Math.abs(scale.y), Math.abs(scale.z)));
                if (Math.max(size.x, size.y, size.z) < minSize) return;
                // capsule along the longest box side, in the mesh's own frame
                const half = [size.x / 2, size.y / 2, size.z / 2];
                const order = [0, 1, 2].sort((i, j) => half[j] - half[i]);
                const r = (half[order[1]] + half[order[2]]) / 2;
                const reach = Math.max(0, half[order[0]] - r);
                const center = box.getCenter(new THREE.Vector3());
                const dir = new THREE.Vector3().setComponent(order[0], 1);
                const s = [Math.abs(scale.x) || 1, Math.abs(scale.y) || 1, Math.abs(scale.z) || 1][order[0]];
                const a = center.clone().addScaledVector(dir, -reach / s).applyMatrix4(rel);
                const b = center.clone().addScaledVector(dir, reach / s).applyMatrix4(rel);
                out.push({ link, a: a.toArray(), b: b.toArray(), r });
            });
        }
        return out;
    }

    // Links drawn red (collisions); independent of the orange selection glow
    setAlertLinks(names) {
        this.alerts = new Set(names || []);
        this._applySelection();
    }

    // Reachable tool points (workspace): world positions in metres, coloured by height
    setPointCloud(points) {
        const THREE = this.THREE;
        if (this.cloud) {
            this.scene.remove(this.cloud);
            this.cloud.geometry.dispose();
            this.cloud.material.dispose();
            this.cloud = null;
        }
        if (points?.length) {
            const flat = new Float32Array(points.length * 3);
            const colors = new Float32Array(points.length * 3);
            const zs = points.map(p => p[2]);
            const z0 = Math.min(...zs);
            const z1 = Math.max(...zs);
            const low = new THREE.Color(0x3b82f6);
            const high = new THREE.Color(0xf97316);
            const c = new THREE.Color();
            points.forEach((p, i) => {
                flat.set(p, i * 3);
                c.copy(low).lerp(high, z1 > z0 ? (p[2] - z0) / (z1 - z0) : 0.5);
                colors.set([c.r, c.g, c.b], i * 3);
            });
            const geometry = new THREE.BufferGeometry();
            geometry.setAttribute('position', new THREE.BufferAttribute(flat, 3));
            geometry.setAttribute('color', new THREE.BufferAttribute(colors, 3));
            const material = new THREE.PointsMaterial({ size: Math.max(0.006, (this.sceneRadius || 0.5) * 0.02), vertexColors: true, transparent: true, opacity: 0.8, depthWrite: false });
            this.cloud = new THREE.Points(geometry, material);
            this.cloud.raycast = () => {};
            this.scene.add(this.cloud);
        }
        this._requestRender();
    }

    // materials, shadows, edges and picking info for every mesh of a part
    _dress(object, entry, fallbackMaterial, linkName) {
        const THREE = this.THREE;
        object.traverse(node => {
            if (!node.isMesh) return;
            const base = node.userData.mat ? this.materials.get(node.userData.mat) : (fallbackMaterial || (node.material && !Array.isArray(node.material) ? null : null));
            let material = base;
            if (!material) {
                // imported mesh with its own material: keep its colour, make it physically based
                const own = Array.isArray(node.material) ? node.material[0] : node.material;
                material = fallbackMaterial || this.materials.fromColor(own?.color ? [own.color.r, own.color.g, own.color.b, own.opacity ?? 1] : null);
            }
            node.material = cloneForLink(material, entry.store);
            entry.materials.add(node.material);
            node.castShadow = true;
            node.receiveShadow = true;
            node.userData.link = linkName;
            if (!node.userData.noEdges && node.geometry) {
                const triangles = node.geometry.index ? node.geometry.index.count / 3 : (node.geometry.attributes.position?.count || 0) / 3;
                if (triangles < 150000) {
                    const edges = new THREE.LineSegments(new THREE.EdgesGeometry(node.geometry, EDGE_ANGLE), this.materials.edge);
                    edges.userData.isEdge = true;
                    edges.raycast = () => {};
                    node.add(edges);
                }
            }
        });
    }

    _clearRobot() {
        for (const { group } of this.links.values()) {
            this.root.remove(group);
            group.traverse(node => {
                if (node.geometry) node.geometry.dispose();
            });
            for (const m of this._linkMaterials(group)) m.dispose();
        }
        this.links = new Map();
        this.helpers.clear();
        this.frameHelpers = [];
        this.statusRings = new Map();
    }

    _linkMaterials(group) {
        const set = new Set();
        group.traverse(node => {
            if (node.isMesh && node.material && node.material !== this.materials.edge) set.add(node.material);
        });
        return set;
    }

    // ------------------------------------------------------------ pose
    setPose(pose, { force = false } = {}) {
        this.pose = { ...pose };
        if (!this.description) return;
        const frames = linkTransforms(this.description, this.hierarchy, this.pose);
        this.frames = frames;
        const now = performance.now();
        for (const [name, entry] of this.links) {
            const T = frames.get(name);
            if (!T) continue;
            entry.group.matrix.copy(toMatrix4(this.THREE, T));
            const joint = this.hierarchy.parentJointOf.get(name);
            const started = joint ? this.appear.get(joint.name) : undefined;
            if (started !== undefined) {
                const k = Math.min(1, (now - started) / 650);
                const s = 1 + 2.70158 * Math.pow(k - 1, 3) + 1.70158 * Math.pow(k - 1, 2);
                entry.group.matrix.multiply(new this.THREE.Matrix4().makeScale(s, s, s));
                if (k >= 1) this.appear.delete(joint.name);
            }
            entry.group.matrixWorldNeedsUpdate = true;
        }
        this._updateFrames();
        this._updateStatusRings();
        if (force || true) this._requestRender();
    }

    toolMatrix() {
        return this.frames?.get(this.hierarchy?.tip) || null;
    }

    // ------------------------------------------------------------ selection, status, animation
    setSelected(jointName) {
        this.selected = jointName;
        this._applySelection();
    }

    _applySelection() {
        const joint = this.selected ? this.hierarchy?.joints.get(this.selected) : null;
        const extra = this.highlighted || new Set();
        const alerts = this.alerts || new Set();
        for (const [name, entry] of this.links) {
            if (alerts.has(name)) setGlow(entry.materials, true, 0xef4444, 0.55);
            else setGlow(entry.materials, (!!joint && joint.child === name) || extra.has(name));
        }
        this._requestRender();
    }

    // Glow whole links (base, tool, fingers...) independently of the joint selection
    setHighlightLinks(names) {
        this.highlighted = new Set(names || []);
        this._applySelection();
    }

    // Slow turntable rotation (Robot Builder preview); stops while the user drags
    setAutoRotate(on, speed = 1.2) {
        this.rig.controls.autoRotate = !!on;
        this.rig.controls.autoRotateSpeed = speed;
        this._requestRender();
    }

    setStatus(statusMap) {
        this.status = new Map(Object.entries(statusMap || {}));
        this._updateStatusRings();
    }

    markAdded(jointName) {
        this.appear.set(jointName, performance.now());
    }

    // ------------------------------------------------------------ helpers: frames, status rings
    _jointRadius(joint) {
        if (this.description?.dh) {
            const index = this.hierarchy.movable.indexOf(joint);
            return dhRadius(this.description.dh, Math.max(0, index));
        }
        return Math.max(0.02, this.sceneRadius * 0.06 || 0.04);
    }

    _buildFrames() {
        const THREE = this.THREE;
        this.frameHelpers = [];
        const size = Math.max(0.03, (this.sceneRadius || 0.5) * 0.09);
        const make = () => {
            const g = new THREE.Group();
            g.matrixAutoUpdate = false;
            for (const [color, dir] of [[0xef4444, [1, 0, 0]], [0x22c55e, [0, 1, 0]], [0x3b82f6, [0, 0, 1]]]) {
                g.add(new THREE.ArrowHelper(new THREE.Vector3(...dir), new THREE.Vector3(), size, color, size * 0.25, size * 0.14));
            }
            this.helpers.add(g);
            return g;
        };
        for (const link of this.description.links) this.frameHelpers.push({ link: link.name, object: make() });
    }

    _updateFrames() {
        if (!this.frameHelpers || !this.frames) return;
        for (const { link, object } of this.frameHelpers) {
            const T = this.frames.get(link);
            object.visible = this.flags.frames && !!T;
            if (T) object.matrix.copy(toMatrix4(this.THREE, T));
            object.matrixWorldNeedsUpdate = true;
        }
    }

    _buildStatusRings() {
        const THREE = this.THREE;
        this.statusRings = new Map();
        for (const joint of this.hierarchy.movable) {
            const r = this._jointRadius(joint) * 1.25;
            const ring = new THREE.Mesh(new THREE.TorusGeometry(r, r * 0.06, 10, 64), new THREE.MeshBasicMaterial({ color: 0x22c55e }));
            ring.matrixAutoUpdate = false;
            ring.visible = false;
            this.helpers.add(ring);
            this.statusRings.set(joint.name, ring);
        }
    }

    _updateStatusRings() {
        if (!this.statusRings || !this.description) return;
        const jf = jointFrames(this.description, this.hierarchy, this.pose, this.frames);
        for (const [name, ring] of this.statusRings) {
            const status = this.status.get(name);
            const F = jf.get(name);
            const joint = this.hierarchy.joints.get(name);
            ring.visible = !!status && !!F && this.selected !== name;
            if (!ring.visible) continue;
            ring.material.color.setHex(status === 'fault' ? 0xef4444 : 0x22c55e);
            const THREE = this.THREE;
            const m = toMatrix4(THREE, F);
            const axis = new THREE.Vector3(...(joint.axis || [0, 0, 1])).normalize();
            const q = new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(0, 0, 1), axis);
            ring.matrix.copy(m.multiply(new THREE.Matrix4().makeRotationFromQuaternion(q)));
            ring.matrixWorldNeedsUpdate = true;
        }
        this._requestRender();
    }

    // ------------------------------------------------------------ display options
    setFlag(name, value) {
        this.flags[name] = value;
        this._applyFlags();
    }

    _applyFlags() {
        for (const { group } of this.links.values()) {
            group.traverse(node => {
                if (node.userData.isEdge) node.visible = this.flags.edges;
            });
        }
        this.renderer.shadowMap.enabled = this.flags.shadows;
        this.lights.key.castShadow = this.flags.shadows;
        this.floor.setShadows(this.flags.shadows);
        this.floor.group.children.forEach(c => {
            if (c.isLineSegments || c.type === 'GridHelper') c.visible = this.flags.grid;
        });
        this._updateFrames();
        this.scene.traverse(node => {
            if (node.material && 'needsUpdate' in node.material) node.material.needsUpdate = true;
        });
        this._requestRender();
    }

    setView(view) {
        this.rig.setView(view, true);
    }

    setProjection(kind) {
        this.rig.setProjection(kind);
        this.targetControls?.camera && (this.targetControls.camera = this.rig.camera);
        this._requestRender();
    }

    // Frame the robot (bounding sphere of every link at the current pose)
    fit(view = this.rig.view, animate = true) {
        const THREE = this.THREE;
        this.root.updateMatrixWorld(true);
        const box = new THREE.Box3().setFromObject(this.root, true);
        if (box.isEmpty()) return;
        const sphere = box.getBoundingSphere(new THREE.Sphere());
        this.sceneRadius = sphere.radius;
        this.rig.fit(sphere.center, sphere.radius, view, animate);
        this.lights.place(sphere.center, sphere.radius);
        fitShadow(this.lights.key, sphere.center, sphere.radius);
        const step = sphere.radius > 1.5 ? 0.25 : sphere.radius > 0.6 ? 0.1 : 0.05;
        this.floor.build(Math.max(1, Math.ceil(sphere.radius * 4 / step) * step), step, this._isDark());
        this._applyFlags();
    }

    // ------------------------------------------------------------ IK target gizmo and tool trace
    async enableTarget(onMove) {
        const THREE = this.THREE;
        const { TransformControls } = await import('three/addons/controls/TransformControls.js');
        const r = Math.max(0.012, (this.sceneRadius || 0.5) * 0.025);
        this.target = new THREE.Mesh(new THREE.SphereGeometry(r, 24, 12), new THREE.MeshStandardMaterial({ color: 0xf97316, emissive: 0x7c2d12, transparent: true, opacity: 0.85 }));
        this.target.visible = false;
        this.scene.add(this.target);
        const controls = new TransformControls(this.rig.camera, this.renderer.domElement);
        controls.setSize(0.8);
        controls.attach(this.target);
        controls.visible = false;
        controls.enabled = false;
        controls.addEventListener('dragging-changed', ev => {
            this.rig.controls.enabled = !ev.value;
        });
        controls.addEventListener('objectChange', () => {
            onMove?.(this.target.position.toArray());
            this._requestRender();
        });
        controls.addEventListener('change', () => this._requestRender());
        this.scene.add(controls);
        this.targetControls = controls;
    }

    showTarget(show, position = null) {
        if (!this.target) return;
        if (position) this.target.position.set(...position);
        this.target.visible = show;
        this.targetControls.visible = show;
        this.targetControls.enabled = show;
        this._requestRender();
    }

    setTrace(points) {
        const THREE = this.THREE;
        if (!this.trace) {
            this.trace = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: 0xf97316 }));
            this.trace.frustumCulled = false;
            this.scene.add(this.trace);
        }
        const flat = new Float32Array(points.length * 3);
        points.forEach((p, i) => flat.set(p, i * 3));
        this.trace.geometry.setAttribute('position', new THREE.BufferAttribute(flat, 3));
        this.trace.geometry.setDrawRange(0, points.length);
        this.trace.visible = points.length > 1;
        this._requestRender();
    }

    screenshot() {
        this._render();
        return this.renderer.domElement.toDataURL('image/png');
    }

    // ------------------------------------------------------------ picking
    // What is under a screen point: {joint (movable joint name or null), link} or null
    pickAt(clientX, clientY) {
        const rect = this.renderer.domElement.getBoundingClientRect();
        const pointer = new this.THREE.Vector2(((clientX - rect.left) / rect.width) * 2 - 1, -((clientY - rect.top) / rect.height) * 2 + 1);
        this.raycaster.setFromCamera(pointer, this.rig.camera);
        const hits = this.raycaster.intersectObjects([...this.links.values()].map(e => e.group), true).filter(h => h.object.isMesh);
        const link = hits[0]?.object.userData.link;
        if (!link) return null;
        // a link belongs to the joint that moves it (walk up through fixed joints)
        let joint = this.hierarchy.parentJointOf.get(link);
        while (joint && !isMovable(joint)) joint = this.hierarchy.parentJointOf.get(joint.parent);
        return { joint: joint ? joint.name : null, link };
    }

    // Orbit / pan / zoom with the mouse on or off (e.g. while dragging a joint)
    setCameraControls(enabled) {
        this.rig.controls.enabled = enabled;
    }

    _pick(ev) {
        if (!this.downAt || Math.hypot(ev.clientX - this.downAt[0], ev.clientY - this.downAt[1]) > 5) return;
        if (this.targetControls?.dragging) return;
        const hit = this.pickAt(ev.clientX, ev.clientY);
        if (hit) this.options.onPick?.(hit.joint, hit.link);
    }

    // ------------------------------------------------------------ loop
    _isDark() {
        return document.documentElement.classList.contains('dark');
    }

    _applyTheme() {
        const dark = this._isDark();
        this.container.classList.toggle('cad-dark', dark);
        this.materials.setTheme(dark);
        this.lights?.setTheme(dark);
        this.floor?.setTheme(dark);
        if (this.floor && this.sceneRadius) this.fit(this.rig.view, false);
        this._requestRender();
    }

    _resize() {
        const width = Math.max(10, this.container.clientWidth);
        const height = Math.max(10, this.container.clientHeight);
        this.renderer.setSize(width, height, false);
        this.renderer.domElement.style.width = '100%';
        this.renderer.domElement.style.height = '100%';
        this.rig.resize(width, height);
        this._requestRender();
    }

    _requestRender() {
        this.dirty = true;
    }

    _render() {
        this.renderer.render(this.scene, this.rig.camera);
    }

    _loop(now) {
        if (this.disposed) return;
        requestAnimationFrame(this._loop);
        if (!this.container.isConnected || this.container.offsetParent === null) return;
        const moving = this.rig.update(now) || this.rig.controls.autoRotate;
        if (this.appear.size) this.setPose(this.pose);
        if (moving || this.dirty) {
            this.dirty = false;
            this._render();
        }
    }

    dispose() {
        this.disposed = true;
        this.resizeObserver?.disconnect();
        this.themeObserver?.disconnect();
        this._clearRobot();
        this.renderer.dispose();
    }
}
