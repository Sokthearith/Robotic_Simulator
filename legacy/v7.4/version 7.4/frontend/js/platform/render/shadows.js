// Soft shadows on a shadow-catcher floor, and the floor grid.

export function enableShadows(THREE, renderer, key) {
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    key.castShadow = true;
    key.shadow.mapSize.set(2048, 2048);
    key.shadow.bias = -0.0004;
    key.shadow.normalBias = 0.02;
    key.shadow.radius = 4;
}

// Fit the shadow camera tightly around the robot so the shadow stays sharp
export function fitShadow(key, center, radius) {
    const cam = key.shadow.camera;
    const r = radius * 1.4;
    cam.left = -r;
    cam.right = r;
    cam.top = r;
    cam.bottom = -r;
    cam.near = 0.01;
    cam.far = radius * 8;
    cam.updateProjectionMatrix();
}

export function createFloor(THREE) {
    const group = new THREE.Group();
    const catcher = new THREE.Mesh(new THREE.PlaneGeometry(40, 40), new THREE.ShadowMaterial({ opacity: 0.22 }));
    catcher.receiveShadow = true;
    catcher.position.z = -0.0005;
    group.add(catcher);

    let grid = null;
    const build = (size, step, dark) => {
        if (grid) {
            group.remove(grid);
            grid.geometry.dispose();
            grid.material.dispose();
        }
        const divisions = Math.max(4, Math.round(size / step));
        grid = new THREE.GridHelper(size, divisions, dark ? 0x4b5563 : 0x9aa4b2, dark ? 0x263040 : 0xc3cad4);
        grid.rotation.x = Math.PI / 2;          // XY plane (z-up world)
        grid.material.transparent = true;
        grid.material.opacity = dark ? 0.55 : 0.6;
        grid.material.depthWrite = false;
        group.add(grid);
    };
    const shadowMaterial = catcher.material;
    return {
        group,
        build,
        setShadows: on => {
            catcher.visible = on;
        },
        setTheme: dark => {
            shadowMaterial.opacity = dark ? 0.35 : 0.22;
        },
    };
}
