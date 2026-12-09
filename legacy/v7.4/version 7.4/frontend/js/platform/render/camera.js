// Camera rig: perspective or orthographic projection, orbit controls, standard CAD views
// (iso, front, back, left, right, top) with a short animated transition, and "fit to robot".
// World is z-up (robot base frame).

const VIEWS = {
    iso: [1, -1.15, 0.85],
    front: [0, -1, 0.0001],
    back: [0, 1, 0.0001],
    right: [1, 0, 0.0001],
    left: [-1, 0, 0.0001],
    top: [0.0001, -0.0001, 1],
};

export class CameraRig {
    constructor(THREE, OrbitControls, dom) {
        this.THREE = THREE;
        this.dom = dom;
        this.perspective = new THREE.PerspectiveCamera(35, 1, 0.005, 200);
        this.ortho = new THREE.OrthographicCamera(-1, 1, 1, -1, -100, 200);
        for (const cam of [this.perspective, this.ortho]) cam.up.set(0, 0, 1);
        this.camera = this.perspective;
        this.controls = new OrbitControls(this.camera, dom);
        this.controls.enableDamping = true;
        this.controls.dampingFactor = 0.25;   // short settle, no long glide after releasing the mouse
        this.controls.screenSpacePanning = true;
        this.center = new THREE.Vector3(0, 0, 0.3);
        this.radius = 0.6;
        this.aspect = 1;
        this.tween = null;
        this.view = 'iso';
        this.listeners = [];
    }

    onChange(fn) {
        this.listeners.push(fn);
    }

    _emit() {
        this.listeners.forEach(fn => fn(this.camera));
    }

    resize(width, height) {
        this.aspect = width / Math.max(1, height);
        this.perspective.aspect = this.aspect;
        this.perspective.updateProjectionMatrix();
        this._updateOrtho();
    }

    _updateOrtho() {
        // keep the orthographic view the same size as the perspective view at the target distance
        const distance = this.perspective.position.distanceTo(this.controls.target);
        const h = distance * Math.tan((this.perspective.fov * Math.PI) / 360);
        this.ortho.left = -h * this.aspect;
        this.ortho.right = h * this.aspect;
        this.ortho.top = h;
        this.ortho.bottom = -h;
        this.ortho.zoom = 1;
        this.ortho.updateProjectionMatrix();
    }

    setProjection(kind) {
        const next = kind === 'ortho' ? this.ortho : this.perspective;
        if (next === this.camera) return;
        const from = this.camera;
        if (next === this.ortho) this._updateOrtho();
        next.position.copy(from.position);
        next.quaternion.copy(from.quaternion);
        this.camera = next;
        this.controls.object = next;
        this.controls.update();
        this._emit();
    }

    get projection() {
        return this.camera === this.ortho ? 'ortho' : 'perspective';
    }

    // Distance that shows a sphere of `radius` whole
    _distance(radius) {
        const fov = (this.perspective.fov * Math.PI) / 180;
        const fitH = radius / Math.sin(fov / 2);
        const fitW = fitH / Math.min(1, this.aspect);
        return Math.max(fitH, fitW) * 1.05;
    }

    fit(center, radius, view = this.view, animate = true) {
        this.center.copy(center);
        this.radius = Math.max(0.05, radius);
        this.setView(view, animate);
    }

    setView(view, animate = true) {
        const dir = VIEWS[view] || VIEWS.iso;
        this.view = view;
        const THREE = this.THREE;
        const d = new THREE.Vector3(...dir).normalize();
        const target = this.center.clone();
        const pos = target.clone().addScaledVector(d, this._distance(this.radius));
        const fromPos = this.perspective.position.clone();
        const fromTarget = this.controls.target.clone();
        const apply = (p, t) => {
            this.perspective.position.copy(p);
            this.controls.target.copy(t);
            this.perspective.lookAt(t);
            this._updateOrtho();
            this.ortho.position.copy(p);
            this.ortho.quaternion.copy(this.perspective.quaternion);
            this.controls.update();
            this._emit();
        };
        if (!animate) {
            apply(pos, target);
            return;
        }
        const start = performance.now();
        this.tween = now => {
            const k = Math.min(1, (now - start) / 380);
            const e = 1 - Math.pow(1 - k, 3);
            apply(fromPos.clone().lerp(pos, e), fromTarget.clone().lerp(target, e));
            return k < 1;
        };
    }

    // Called every frame; returns true while something moved
    update(now) {
        let moving = false;
        if (this.tween) {
            moving = this.tween(now);
            if (!moving) this.tween = null;
            moving = true;
        }
        if (this.camera === this.perspective) {
            moving = this.controls.update() || moving;
        } else {
            moving = this.controls.update() || moving;
            this.perspective.position.copy(this.ortho.position);
            this.perspective.quaternion.copy(this.ortho.quaternion);
        }
        return moving;
    }
}
