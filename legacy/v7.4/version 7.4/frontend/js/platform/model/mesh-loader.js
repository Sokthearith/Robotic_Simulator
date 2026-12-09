// Mesh loader: STL, OBJ, Collada (.dae) and glTF / GLB meshes referenced by a URDF.
//
// URDF mesh paths look like "package://my_robot/meshes/link1.stl" or "meshes/link1.stl".
// The user picks the URDF together with its mesh files (or the whole folder); the paths are
// matched against those files: full relative path first, then the file name.
//
//   const library = new MeshLibrary(files);                 // File objects (or {name, data})
//   const object3d = await library.load(THREE, 'package://arm/meshes/base.stl');
//
// resolveMeshFile() and meshFormat() are pure (tested in Node); loading needs Three.js.

export const MESH_FORMATS = { stl: 'stl', obj: 'obj', dae: 'dae', glb: 'gltf', gltf: 'gltf' };

export function meshFormat(filename) {
    const ext = String(filename).split('?')[0].split('.').pop().toLowerCase();
    return MESH_FORMATS[ext] || null;
}

function normalizePath(path) {
    return String(path)
        .replace(/^package:\/\/[^/]+\//i, '')    // package://pkg/...  -> ...
        .replace(/^file:\/\//i, '')
        .replace(/\\/g, '/')
        .replace(/^\.\//, '')
        .toLowerCase();
}

// files: [{name, path?}] (path = webkitRelativePath when a folder was chosen)
export function resolveMeshFile(filename, files) {
    const wanted = normalizePath(filename);
    const base = wanted.split('/').pop();
    const candidates = files.map(file => ({ file, path: normalizePath(file.path || file.webkitRelativePath || file.name) }));
    // 1. a file whose path ends with the wanted relative path ("meshes/link1.stl")
    const bySuffix = candidates.filter(c => c.path === wanted || c.path.endsWith(`/${wanted}`) || wanted.endsWith(`/${c.path}`));
    if (bySuffix.length) return bySuffix[0].file;
    // 2. same file name anywhere
    const byName = candidates.filter(c => c.path.split('/').pop() === base);
    return byName.length ? byName[0].file : null;
}

async function readFile(file, asText) {
    if (file.data !== undefined) return file.data;
    return asText ? file.text() : file.arrayBuffer();
}

export class MeshLibrary {
    constructor(files = []) {
        this.files = [...files];
        this.cache = new Map();          // resolved file -> Promise<Object3D template>
        this.missing = new Set();
    }

    has(filename) {
        return !!resolveMeshFile(filename, this.files);
    }

    // Returns a fresh Object3D (a clone of the cached template), or null when the file is missing
    async load(THREE, filename) {
        const file = resolveMeshFile(filename, this.files);
        const format = meshFormat(filename);
        if (!file || !format) {
            this.missing.add(filename);
            return null;
        }
        if (!this.cache.has(file)) this.cache.set(file, this._load(THREE, file, format));
        const template = await this.cache.get(file);
        return template ? template.clone(true) : null;
    }

    async _load(THREE, file, format) {
        if (format === 'stl') {
            const { STLLoader } = await import('three/addons/loaders/STLLoader.js');
            const geometry = new STLLoader().parse(await readFile(file, false));
            geometry.computeVertexNormals();
            return new THREE.Mesh(geometry);
        }
        if (format === 'obj') {
            const { OBJLoader } = await import('three/addons/loaders/OBJLoader.js');
            return new OBJLoader().parse(await readFile(file, true));
        }
        if (format === 'dae') {
            const { ColladaLoader } = await import('three/addons/loaders/ColladaLoader.js');
            const collada = new ColladaLoader().parse(await readFile(file, true), '');
            const scene = collada.scene;
            // URDF frames are z-up; the Collada loader converts y-up files to y-up three.js space
            scene.rotation.set(0, 0, 0);
            scene.updateMatrix();
            return scene;
        }
        const { GLTFLoader } = await import('three/addons/loaders/GLTFLoader.js');
        const data = await readFile(file, false);
        const gltf = await new GLTFLoader().parseAsync(data, '');
        return gltf.scene;
    }
}
