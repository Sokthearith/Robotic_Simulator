// CAD-style material library (physically based, lit by a studio environment map).
//
//   const lib = createMaterials(THREE);
//   lib.get('aluminium')            shared template; the renderer clones it per link (selection glow)
//   lib.fromColor([r, g, b, a])     painted part for URDF colours
//   lib.edge                        dark outline lines (the "CAD drawing" look)

export const MATERIAL_SPECS = {
    aluminium: { color: 0xc8cdd4, metalness: 0.88, roughness: 0.34, clearcoat: 0.15, clearcoatRoughness: 0.4 },
    machined: { color: 0xe3e6ea, metalness: 0.92, roughness: 0.22 },
    anodized: { color: 0x2f5f8f, metalness: 0.72, roughness: 0.36, clearcoat: 0.35, clearcoatRoughness: 0.3 },
    darkAnodized: { color: 0x2a2e35, metalness: 0.6, roughness: 0.42 },
    castIron: { color: 0x41464e, metalness: 0.45, roughness: 0.6 },
    steel: { color: 0x9aa1aa, metalness: 1.0, roughness: 0.26 },
    rubber: { color: 0x15171b, metalness: 0.0, roughness: 0.92 },
    plastic: { color: 0xd8dadd, metalness: 0.0, roughness: 0.55, clearcoat: 0.3 },
    accent: { color: 0xf97316, metalness: 0.3, roughness: 0.4 },
};

// Paint palette for the Robot Builder: keys "paint:<colour>:<finish>"
export const PAINT_COLOURS = {
    blue: 0x2f5f8f,
    orange: 0xe8590c,
    yellow: 0xf2b705,
    red: 0xc92a2a,
    green: 0x2b8a3e,
    teal: 0x0c8599,
    purple: 0x6741d9,
    white: 0xe9ecef,
    graphite: 0x3a3f47,
    black: 0x1f2227,
    silver: 0xc8cdd4,
};

export const PAINT_FINISHES = {
    metal: { metalness: 0.72, roughness: 0.36, clearcoat: 0.35, clearcoatRoughness: 0.3 },
    matte: { metalness: 0.05, roughness: 0.75, clearcoat: 0 },
    gloss: { metalness: 0.1, roughness: 0.22, clearcoat: 1, clearcoatRoughness: 0.08 },
};

export function paintSpec(key) {
    const [, colour = 'blue', finish = 'metal'] = String(key).split(':');
    if (colour === 'silver' && finish === 'metal') return MATERIAL_SPECS.aluminium;
    const hex = PAINT_COLOURS[colour] ?? (/^#?[0-9a-f]{6}$/i.test(colour) ? parseInt(colour.replace('#', ''), 16) : PAINT_COLOURS.blue);
    return { color: hex, ...(PAINT_FINISHES[finish] || PAINT_FINISHES.metal) };
}

export function createMaterials(THREE) {
    const cache = new Map();
    const make = spec => new THREE.MeshPhysicalMaterial({ envMapIntensity: 1.0, ...spec });
    const get = key => {
        if (!cache.has(key)) {
            const spec = String(key).startsWith('paint:') ? paintSpec(key) : MATERIAL_SPECS[key] || MATERIAL_SPECS.aluminium;
            cache.set(key, make(spec));
        }
        return cache.get(key);
    };
    const fromColor = (rgba, metallic = false) => {
        const [r, g, b, a = 1] = rgba || [0.8, 0.8, 0.8, 1];
        const k = `rgba:${r.toFixed(3)},${g.toFixed(3)},${b.toFixed(3)},${a.toFixed(2)},${metallic}`;
        if (!cache.has(k)) {
            const grey = Math.abs(r - g) < 0.06 && Math.abs(g - b) < 0.06;
            cache.set(k, make({
                color: new THREE.Color().setRGB(r, g, b, THREE.SRGBColorSpace),
                // light greys look like machined metal, colours like powder coat / anodizing
                metalness: metallic || (grey && r > 0.55) ? 0.8 : 0.25,
                roughness: grey ? 0.35 : 0.45,
                clearcoat: grey ? 0.1 : 0.3,
                transparent: a < 1,
                opacity: a,
                side: THREE.DoubleSide,
            }));
        }
        return cache.get(k);
    };
    const edge = new THREE.LineBasicMaterial({ color: 0x1b1f27, transparent: true, opacity: 0.55, depthWrite: false });
    const setTheme = dark => {
        edge.color.setHex(dark ? 0x05070a : 0x1b1f27);
        edge.opacity = dark ? 0.75 : 0.5;
    };
    return { get, fromColor, edge, setTheme };
}

// Per-link copy of a material, so one link can glow without touching the others
export function cloneForLink(material, store) {
    if (!store.has(material)) {
        const copy = material.clone();
        copy.userData.base = material;
        store.set(material, copy);
    }
    return store.get(material);
}

export function setGlow(materials, on, color = 0xf97316, intensity = 0.16) {
    for (const m of materials) {
        if (!m.emissive) continue;
        m.emissive.setHex(on ? color : 0x000000);
        m.emissiveIntensity = on ? intensity : 1;
    }
}
