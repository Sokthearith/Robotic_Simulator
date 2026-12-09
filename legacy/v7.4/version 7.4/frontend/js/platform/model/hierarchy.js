// Joint hierarchy: the tree of links connected by joints (serial or branched robots).
//
//   const h = buildHierarchy(description);
//   h.root                 'base_link'
//   h.order                joints parent-before-child (the order FK walks them)
//   h.chain('tool0')       joints from the root to that link
//   h.movable              joints with a variable (revolute, continuous, prismatic, not mimic)
//   h.tips                 links without children (end effectors)

export const MOVABLE_TYPES = new Set(['revolute', 'continuous', 'prismatic']);
export const SUPPORTED_TYPES = new Set(['revolute', 'continuous', 'prismatic', 'fixed']);

export function buildHierarchy(description) {
    const errors = [];
    const warnings = [];
    const links = new Map();
    for (const link of description.links || []) {
        if (links.has(link.name)) errors.push(`link "${link.name}" is defined twice`);
        links.set(link.name, link);
    }
    const joints = new Map();
    const parentJointOf = new Map();       // child link -> joint
    const childrenOf = new Map();          // link -> [joints]
    for (const joint of description.joints || []) {
        if (joints.has(joint.name)) errors.push(`joint "${joint.name}" is defined twice`);
        joints.set(joint.name, joint);
        if (!links.has(joint.parent)) errors.push(`joint "${joint.name}": parent link "${joint.parent}" does not exist`);
        if (!links.has(joint.child)) errors.push(`joint "${joint.name}": child link "${joint.child}" does not exist`);
        if (parentJointOf.has(joint.child)) errors.push(`link "${joint.child}" has two parent joints`);
        parentJointOf.set(joint.child, joint);
        if (!childrenOf.has(joint.parent)) childrenOf.set(joint.parent, []);
        childrenOf.get(joint.parent).push(joint);
        if (!SUPPORTED_TYPES.has(joint.type)) warnings.push(`joint "${joint.name}": type "${joint.type}" is shown as fixed`);
    }

    const roots = [...links.keys()].filter(name => !parentJointOf.has(name));
    if (roots.length === 0 && links.size) errors.push('no root link (the joints form a loop)');
    if (roots.length > 1) errors.push(`more than one root link: ${roots.join(', ')} (every link but one needs a parent joint)`);
    const root = description.root && roots.includes(description.root) ? description.root : roots[0] || null;

    // Breadth-first order from the root; anything not reached is part of a loop or detached
    const order = [];
    const depth = new Map(root ? [[root, 0]] : []);
    const queue = root ? [root] : [];
    while (queue.length) {
        const link = queue.shift();
        for (const joint of childrenOf.get(link) || []) {
            if (depth.has(joint.child)) {
                errors.push(`joint "${joint.name}" closes a loop`);
                continue;
            }
            depth.set(joint.child, depth.get(link) + 1);
            order.push(joint);
            queue.push(joint.child);
        }
    }
    for (const name of links.keys()) {
        if (!depth.has(name) && name !== root && roots.length <= 1) errors.push(`link "${name}" is not connected to the root`);
    }

    for (const joint of joints.values()) {
        if (joint.mimic && !joints.has(joint.mimic.joint)) {
            errors.push(`joint "${joint.name}" mimics unknown joint "${joint.mimic.joint}"`);
        }
    }
    const movable = order.filter(j => MOVABLE_TYPES.has(j.type) && !j.mimic);
    const tips = [...links.keys()].filter(name => !(childrenOf.get(name) || []).length);

    function chain(tipLink) {
        const path = [];
        let link = tipLink;
        const guard = new Set();
        while (parentJointOf.has(link) && !guard.has(link)) {
            guard.add(link);
            const joint = parentJointOf.get(link);
            path.unshift(joint);
            link = joint.parent;
        }
        return link === root ? path : [];
    }

    // Default end effector: the description's tip, else a tip named like a tool frame
    // (tool0, tcp, ee, end_effector, flange), else the deepest tip link
    let tip = description.tip && links.has(description.tip) ? description.tip : null;
    if (!tip) {
        const toolLike = /^(tool0|tool|tcp|ee|ee_link|end_effector|flange|tool_link)$/i;
        tip = tips.find(name => toolLike.test(name)) || [...links.keys()].find(name => toolLike.test(name)) || null;
    }
    if (!tip && tips.length) tip = tips.reduce((a, b) => ((depth.get(b) || 0) > (depth.get(a) || 0) ? b : a));

    return {
        root,
        tip,
        tips,
        order,
        movable,
        links,
        joints,
        parentJointOf,
        childrenOf: name => childrenOf.get(name) || [],
        depthOf: name => depth.get(name) ?? null,
        chain,
        errors,
        warnings,
        ok: errors.length === 0,
    };
}
