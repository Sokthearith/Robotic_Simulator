// Simplified 3D robot built from D-H frames (Three.js r160, loaded through the import map).
// Every joint i is a cylinder (revolute) or a sleeve (prismatic) on axis z(i-1); every link
// is drawn as its two D-H segments: d along z(i-1), then a along x(i).

import { forwardKinematics, column } from './kinematics.js';

const MM_TO_UNITS = 0.01;   // 100 mm = 1 scene unit
const COLORS = {
    link: 0x64748b,
    joint: 0x3b82f6,
    prismatic: 0xa855f7,
    selected: 0xf97316,
    base: 0x334155,
    tool: 0x22c55e,
    x: 0xef4444,
    y: 0x22c55e,
    z: 0x3b82f6,
};

export async function createViewer(container, { onPick } = {}) {
    const THREE = await import('three');
    const { OrbitControls } = await import('three/addons/controls/OrbitControls.js');
    return new RobotViewer(THREE, OrbitControls, container, onPick);
}

class RobotViewer {
    constructor(THREE, OrbitControls, container, onPick) {
        this.THREE = THREE;
        this.container = container;
        this.onPick = onPick;
        this.model = null;
        this.q = [];
        this.selected = null;
        this.showFrames = true;
        this.appear = new Map();     // joint index -> start time of the "added" animation
        this.status = [];            // per joint: 'online' | 'fault' | null
        this.parts = [];

        const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
        renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
        container.appendChild(renderer.domElement);
        this.renderer = renderer;

        this.scene = new THREE.Scene();
        this.camera = new THREE.PerspectiveCamera(40, 1, 0.05, 200);
        this.camera.up.set(0, 0, 1);              // z-up, like the D-H base frame
        this.camera.position.set(9, -9, 7);
        this.controls = new OrbitControls(this.camera, renderer.domElement);
        this.controls.enableDamping = true;
        this.controls.target.set(0, 0, 2);

        this.scene.add(new THREE.HemisphereLight(0xffffff, 0x334155, 1.6));
        const sun = new THREE.DirectionalLight(0xffffff, 1.4);
        sun.position.set(6, -4, 10);
        this.scene.add(sun);

        const grid = new THREE.GridHelper(12, 24, 0x475569, 0x1e293b);
        grid.rotation.x = Math.PI / 2;           // grid in the XY plane
        this.scene.add(grid);

        this.robot = new THREE.Group();
        this.robot.scale.setScalar(MM_TO_UNITS);
        this.scene.add(this.robot);

        this.unitCylinder = new THREE.CylinderGeometry(1, 1, 1, 24);
        this.raycaster = new THREE.Raycaster();
        renderer.domElement.addEventListener('pointerdown', ev => this._pointerDown(ev));
        renderer.domElement.addEventListener('pointerup', ev => this._pointerUp(ev));

        this.resizeObserver = new ResizeObserver(() => this._resize());
        this.resizeObserver.observe(container);
        this._resize();
        this.clock = performance.now();
        this._loop = this._loop.bind(this);
        requestAnimationFrame(this._loop);
    }

    // ------------------------------------------------------------ public API
    setModel(model, { reframe = false } = {}) {
        const topology = model.joints.map(j => j.type).join('');
        const changed = !this.model || topology !== this.model.joints.map(j => j.type).join('');
        this.model = model;
        if (changed) this._build();
        if (changed || reframe) this.frameRobot();
    }

    setPose(q) {
        this.q = q.slice();
    }

    setSelected(index) {
        this.selected = index;
    }

    setShowFrames(show) {
        this.showFrames = show;
    }

    setStatus(status) {
        this.status = status;
    }

    markAdded(index) {
        this.appear.set(index, performance.now());
    }

    frameRobot() {
        if (!this.model) return;
        const fk = forwardKinematics(this.model, this.model.joints.map(() => 0));
        const pts = [...fk.frames.map(T => column(T, 3)), ...fk.knees];
        let reach = 200;
        let top = 0;
        for (const p of pts) {
            reach = Math.max(reach, Math.hypot(p[0], p[1]), Math.abs(p[2]));
            top = Math.max(top, p[2]);
        }
        const r = reach * MM_TO_UNITS;
        this.controls.target.set(0, 0, (top * MM_TO_UNITS) / 2);
        this.camera.position.set(r * 1.9, -r * 2.3, r * 1.5 + (top * MM_TO_UNITS) / 2);
        this.controls.update();
    }

    // ------------------------------------------------------------ scene building
    _material(color, extra = {}) {
        return new this.THREE.MeshStandardMaterial({ color, roughness: 0.45, metalness: 0.15, ...extra });
    }

    _textSprite(text, color = '#e2e8f0') {
        const THREE = this.THREE;
        const canvas = document.createElement('canvas');
        canvas.width = 128;
        canvas.height = 64;
        const ctx = canvas.getContext('2d');
        ctx.font = 'bold 34px ui-sans-serif, system-ui, sans-serif';
        ctx.textAlign = 'center';
        ctx.textBaseline = 'middle';
        ctx.fillStyle = 'rgba(2,6,23,0.65)';
        ctx.beginPath();
        ctx.roundRect(8, 8, 112, 48, 14);
        ctx.fill();
        ctx.fillStyle = color;
        ctx.fillText(text, 64, 33);
        const sprite = new THREE.Sprite(new THREE.SpriteMaterial({ map: new THREE.CanvasTexture(canvas), depthTest: false }));
        sprite.scale.set(70, 35, 1);
        sprite.renderOrder = 10;
        return sprite;
    }

    _axes(length) {
        const THREE = this.THREE;
        const group = new THREE.Group();
        const make = (color, dir) => {
            const arrow = new THREE.ArrowHelper(new THREE.Vector3(...dir), new THREE.Vector3(), length, color, length * 0.28, length * 0.16);
            arrow.line.material.linewidth = 2;
            group.add(arrow);
        };
        make(COLORS.x, [1, 0, 0]);
        make(COLORS.y, [0, 1, 0]);
        make(COLORS.z, [0, 0, 1]);
        group.matrixAutoUpdate = false;
        return group;
    }

    _clear() {
        for (const child of [...this.robot.children]) {
            this.robot.remove(child);
            child.traverse?.(obj => {
                if (obj.geometry && obj.geometry !== this.unitCylinder) obj.geometry.dispose();
                if (obj.material) {
                    if (obj.material.map) obj.material.map.dispose();
                    obj.material.dispose();
                }
            });
        }
        this.parts = [];
    }

    _build() {
        const THREE = this.THREE;
        this._clear();

        const base = new THREE.Mesh(new THREE.CylinderGeometry(70, 85, 24, 40), this._material(COLORS.base));
        base.rotation.x = Math.PI / 2;
        base.position.z = -12;
        this.robot.add(base);

        this.frame0 = this._axes(70);
        this.frame0Label = this._textSprite('{0}', '#94a3b8');
        this.robot.add(this.frame0, this.frame0Label);

        this.model.joints.forEach((joint, i) => {
            const prismatic = joint.type === 'P';
            const jointColor = prismatic ? COLORS.prismatic : COLORS.joint;
            const jointMesh = prismatic
                ? new THREE.Mesh(new THREE.BoxGeometry(46, 70, 46), this._material(jointColor, { transparent: true, opacity: 0.85 }))
                : new THREE.Mesh(new THREE.CylinderGeometry(24, 24, 64, 32), this._material(jointColor));
            jointMesh.userData.joint = i;
            const linkD = new THREE.Mesh(this.unitCylinder, this._material(COLORS.link));
            const linkA = new THREE.Mesh(this.unitCylinder, this._material(COLORS.link));
            linkD.userData.joint = i;
            linkA.userData.joint = i;
            const ring = new THREE.Mesh(new THREE.TorusGeometry(40, 4, 12, 48), new THREE.MeshBasicMaterial({ color: COLORS.selected }));
            ring.visible = false;
            const statusRing = new THREE.Mesh(new THREE.TorusGeometry(31, 2.5, 8, 40), new THREE.MeshBasicMaterial({ color: 0x22c55e }));
            statusRing.visible = false;
            const axes = this._axes(55);
            const frameLabel = this._textSprite(`{${i + 1}}`, '#94a3b8');
            const jointLabel = this._textSprite(`J${i + 1}`, prismatic ? '#d8b4fe' : '#93c5fd');
            this.robot.add(jointMesh, linkD, linkA, ring, statusRing, axes, frameLabel, jointLabel);
            this.parts.push({ jointMesh, linkD, linkA, ring, statusRing, axes, frameLabel, jointLabel, baseColor: jointColor });
        });

        this.tool = new THREE.Mesh(new THREE.SphereGeometry(16, 24, 16), this._material(COLORS.tool));
        this.toolTip = new THREE.Mesh(new THREE.ConeGeometry(10, 34, 20), this._material(COLORS.tool));
        this.robot.add(this.tool, this.toolTip);
    }

    // ------------------------------------------------------------ per frame
    _placeBetween(mesh, a, b, radius, grow = 1) {
        const THREE = this.THREE;
        const start = new THREE.Vector3(...a);
        const dir = new THREE.Vector3(...b).sub(start);
        const length = dir.length() * grow;
        if (length < 0.5) {
            mesh.visible = false;
            return;
        }
        mesh.visible = true;
        dir.normalize();
        mesh.position.copy(start).addScaledVector(dir, length / 2);
        mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir);
        mesh.scale.set(radius * grow, length, radius * grow);
    }

    _orient(mesh, origin, axis, scale = 1, upAxis = [0, 1, 0]) {
        const THREE = this.THREE;
        mesh.position.set(...origin);
        mesh.quaternion.setFromUnitVectors(new THREE.Vector3(...upAxis), new THREE.Vector3(...axis).normalize());
        mesh.scale.setScalar(scale);
    }

    _setMatrix(group, T) {
        group.matrix.set(
            T[0][0], T[0][1], T[0][2], T[0][3],
            T[1][0], T[1][1], T[1][2], T[1][3],
            T[2][0], T[2][1], T[2][2], T[2][3],
            0, 0, 0, 1,
        );
    }

    _update(now) {
        if (!this.model || !this.parts.length) return;
        const fk = forwardKinematics(this.model, this.q);
        const t = now / 1000;

        this.frame0.visible = this.showFrames;
        this.frame0Label.visible = this.showFrames;
        this.frame0Label.position.set(-40, -40, 30);

        this.model.joints.forEach((joint, i) => {
            const part = this.parts[i];
            const prev = fk.frames[i];
            const next = fk.frames[i + 1];
            const origin = column(prev, 3);
            const axis = column(prev, 2);

            let grow = 1;
            const started = this.appear.get(i);
            if (started !== undefined) {
                const k = Math.min(1, (now - started) / 700);
                grow = 1 + 2.70158 * Math.pow(k - 1, 3) + 1.70158 * Math.pow(k - 1, 2);   // ease-out-back
                if (k >= 1) this.appear.delete(i);
            }

            this._orient(part.jointMesh, origin, axis, grow);
            this._placeBetween(part.linkD, origin, fk.knees[i], 11, grow);
            this._placeBetween(part.linkA, fk.knees[i], column(next, 3), 11, grow);

            const selected = this.selected === i;
            part.jointMesh.material.color.setHex(selected ? COLORS.selected : part.baseColor);
            part.jointMesh.material.emissive.setHex(selected ? 0x7c2d12 : 0x000000);
            part.ring.visible = selected;
            if (selected) {
                this._orient(part.ring, origin, axis, 1 + 0.14 * Math.sin(t * 6), [0, 0, 1]);
            }
            const status = this.status[i];
            part.statusRing.visible = !!status && !selected;
            if (status) {
                part.statusRing.material.color.setHex(status === 'fault' ? 0xef4444 : 0x22c55e);
                this._orient(part.statusRing, origin, axis, 1, [0, 0, 1]);
            }

            part.axes.visible = this.showFrames;
            part.frameLabel.visible = this.showFrames;
            this._setMatrix(part.axes, next);
            const o = column(next, 3);
            part.frameLabel.position.set(o[0] + 28, o[1] + 28, o[2] + 30);
            part.jointLabel.visible = this.showFrames || selected;
            part.jointLabel.position.set(origin[0], origin[1], origin[2] + 70);
            part.jointLabel.scale.set(selected ? 90 : 70, selected ? 45 : 35, 1);
        });

        const toolOrigin = column(fk.tool, 3);
        const toolAxis = column(fk.tool, 2);
        this.tool.position.set(...toolOrigin);
        this._orient(this.toolTip, toolOrigin.map((v, k) => v + toolAxis[k] * 20), toolAxis);
    }

    _loop(now) {
        if (this.disposed) return;
        requestAnimationFrame(this._loop);
        if (!this.container.isConnected || this.container.offsetParent === null) return;
        this._update(now);
        this.controls.update();
        this.renderer.render(this.scene, this.camera);
    }

    _resize() {
        const width = Math.max(10, this.container.clientWidth);
        const height = Math.max(10, this.container.clientHeight);
        this.renderer.setSize(width, height, false);
        this.renderer.domElement.style.width = '100%';
        this.renderer.domElement.style.height = '100%';
        this.camera.aspect = width / height;
        this.camera.updateProjectionMatrix();
    }

    // ------------------------------------------------------------ picking
    _pointerDown(ev) {
        this.downAt = [ev.clientX, ev.clientY];
    }

    _pointerUp(ev) {
        if (!this.downAt || Math.hypot(ev.clientX - this.downAt[0], ev.clientY - this.downAt[1]) > 5) return;
        const rect = this.renderer.domElement.getBoundingClientRect();
        const pointer = new this.THREE.Vector2(
            ((ev.clientX - rect.left) / rect.width) * 2 - 1,
            -((ev.clientY - rect.top) / rect.height) * 2 + 1,
        );
        this.raycaster.setFromCamera(pointer, this.camera);
        const targets = this.parts.flatMap(p => [p.jointMesh, p.linkD, p.linkA]).filter(m => m.visible);
        const hit = this.raycaster.intersectObjects(targets, false)[0];
        if (hit && this.onPick) this.onPick(hit.object.userData.joint);
    }

    dispose() {
        this.disposed = true;
        this.resizeObserver.disconnect();
        this._clear();
        this.renderer.dispose();
    }
}
