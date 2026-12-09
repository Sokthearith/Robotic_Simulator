// Studio lighting: an environment map for metal reflections (RoomEnvironment through PMREM)
// plus a three-point light rig. The key light casts the shadows (see shadows.js).

export async function createLighting(THREE, renderer, scene) {
    const { RoomEnvironment } = await import('three/addons/environments/RoomEnvironment.js');
    const pmrem = new THREE.PMREMGenerator(renderer);
    const environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
    scene.environment = environment;
    pmrem.dispose();

    const hemi = new THREE.HemisphereLight(0xffffff, 0x3a4250, 0.35);
    const key = new THREE.DirectionalLight(0xffffff, 2.2);
    const fill = new THREE.DirectionalLight(0xdfe8ff, 0.55);
    const rim = new THREE.DirectionalLight(0xffffff, 0.9);
    scene.add(hemi, key, key.target, fill, rim);

    // Directions are relative to the robot's bounding sphere (set by place())
    const place = (center, radius) => {
        key.position.set(center.x + radius * 1.6, center.y - radius * 1.2, center.z + radius * 2.6);
        key.target.position.copy(center);
        fill.position.set(center.x - radius * 2.2, center.y - radius * 1.0, center.z + radius * 0.8);
        rim.position.set(center.x - radius * 0.6, center.y + radius * 2.4, center.z + radius * 1.6);
    };
    const setTheme = dark => {
        hemi.intensity = dark ? 0.25 : 0.4;
        scene.environmentIntensity = dark ? 0.8 : 1.0;   // r163+; harmless before
    };
    return { key, fill, rim, hemi, environment, place, setTheme };
}
