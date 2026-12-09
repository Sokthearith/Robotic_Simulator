"""Write the STEP import's test fixture: a tiny AP214 assembly of three boxes.

    python tools/make_step_fixture.py

writes ``frontend/tests/fixtures/step/two_link_arm.step`` (about 30 kB). It is
the built-in ``two_link_arm`` drawn as CAD, modelled in its zero pose and in
millimetres, Z-up, as a SOLIDWORKS user would export it:

- ``Base``: a 200 x 200 x 120 mm block (the pedestal), red;
- ``Upper_Link``: 300 x 60 x 30 mm, from the shoulder (z = 120 mm) along +X, cyan;
- ``Fore Link``: 250 x 50 x 25 mm, from the elbow (x = 300, z = 150 mm), no colour.

Each part is its own product, a box centred on the part's origin, placed in
the assembly by a translation (``ITEM_DEFINED_TRANSFORMATION``), so a reader
must apply the assembly's placements to get the boxes where they belong. The
names exercise the import's link guessing (``Base`` -> ``base``,
``Upper_Link`` -> ``upper_link``, ``Fore Link`` -> ``fore_link``).

The file is deterministic: the same bytes every run. Pure Python, no OCCT.
"""

from __future__ import annotations

from pathlib import Path

OUT = Path(__file__).resolve().parent.parent / "frontend/tests/fixtures/step/two_link_arm.step"

Vec = tuple[float, float, float]

# name, size (mm), where its centre sits in the assembly (mm), colour or None
PARTS: list[tuple[str, Vec, Vec, Vec | None]] = [
    ("Base", (200.0, 200.0, 120.0), (0.0, 0.0, 60.0), (0.85, 0.2, 0.2)),
    ("Upper_Link", (300.0, 60.0, 30.0), (150.0, 0.0, 135.0), (0.02, 0.71, 0.83)),
    ("Fore Link", (250.0, 50.0, 25.0), (425.0, 0.0, 162.5), None),
]


def num(x: float) -> str:
    """A STEP real: always with a dot."""
    text = repr(float(x))
    return text if "." in text or "E" in text or "e" in text else text + "."


def string(text: str) -> str:
    return "'" + text.replace("'", "''") + "'"


class Writer:
    def __init__(self) -> None:
        self.lines: list[str] = []

    def add(self, body: str) -> str:
        ref = f"#{len(self.lines) + 1}"
        self.lines.append(f"{ref}={body};")
        return ref

    def point(self, p: Vec) -> str:
        return self.add(f"CARTESIAN_POINT('',({','.join(num(v) for v in p)}))")

    def direction(self, d: Vec) -> str:
        return self.add(f"DIRECTION('',({','.join(num(v) for v in d)}))")

    def placement(self, at: Vec = (0.0, 0.0, 0.0), z: Vec = (0, 0, 1), x: Vec = (1, 0, 0)) -> str:
        return self.add(
            f"AXIS2_PLACEMENT_3D('',{self.point(at)},{self.direction(z)},{self.direction(x)})"
        )


def sub(a: Vec, b: Vec) -> Vec:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def cross(a: Vec, b: Vec) -> Vec:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def dot(a: Vec, b: Vec) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def box_brep(w: Writer, size: Vec) -> str:
    """A ``MANIFOLD_SOLID_BREP`` box centred on the origin: 8 vertices, 12 edges, 6 faces."""
    hx, hy, hz = (s / 2 for s in size)
    corners: list[Vec] = [
        (hx if i & 1 else -hx, hy if i & 2 else -hy, hz if i & 4 else -hz) for i in range(8)
    ]
    vertices = [w.add(f"VERTEX_POINT('',{w.point(c)})") for c in corners]
    edges: dict[tuple[int, int], str] = {}

    def edge(a: int, b: int) -> str:
        key = (min(a, b), max(a, b))
        if key not in edges:
            lo, hi = key
            d = sub(corners[hi], corners[lo])
            length = max(abs(v) for v in d)
            unit = tuple(v / length for v in d)
            vector = w.add(f"VECTOR('',{w.direction(unit)},{num(length)})")  # type: ignore[arg-type]
            line = w.add(f"LINE('',{w.point(corners[lo])},{vector})")
            edges[key] = w.add(f"EDGE_CURVE('',{vertices[lo]},{vertices[hi]},{line},.T.)")
        return f"ORIENTED_EDGE('',*,*,{edges[key]},{'.T.' if a < b else '.F.'})"

    faces = []
    # (axis, sign): the four corners on that side, in any order; sorted CCW below.
    for axis in range(3):
        for sign in (-1, 1):
            normal: Vec = tuple(float(sign) if k == axis else 0.0 for k in range(3))  # type: ignore[assignment]
            bit = 1 << axis
            ring = [i for i in range(8) if bool(i & bit) == (sign > 0)]
            # a square's corners in order: swap the last two of the bit-sorted four
            ring = [ring[0], ring[1], ring[3], ring[2]]
            turn = cross(
                sub(corners[ring[1]], corners[ring[0]]), sub(corners[ring[2]], corners[ring[1]])
            )
            if dot(turn, normal) < 0:
                ring.reverse()
            loop_edges = [w.add(edge(ring[k], ring[(k + 1) % 4])) for k in range(4)]
            loop = w.add(f"EDGE_LOOP('',({','.join(loop_edges)}))")
            bound = w.add(f"FACE_OUTER_BOUND('',{loop},.T.)")
            centre: Vec = tuple(normal[k] * size[k] / 2 for k in range(3))  # type: ignore[assignment]
            x_dir: Vec = (0.0, 1.0, 0.0) if axis == 0 else (1.0, 0.0, 0.0)
            plane = w.add(f"PLANE('',{w.placement(centre, normal, x_dir)})")
            faces.append(w.add(f"ADVANCED_FACE('',({bound}),{plane},.T.)"))
    shell = w.add(f"CLOSED_SHELL('',({','.join(faces)}))")
    return w.add(f"MANIFOLD_SOLID_BREP('',{shell})")


def build() -> str:
    w = Writer()
    app = w.add("APPLICATION_CONTEXT('core data for automotive mechanical design processes')")
    w.add(
        f"APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,{app})"
    )
    product_ctx = w.add(f"PRODUCT_CONTEXT('',{app},'mechanical')")
    def_ctx = w.add(f"PRODUCT_DEFINITION_CONTEXT('part definition',{app},'design')")
    length = w.add("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))")
    angle = w.add("(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))")
    solid = w.add("(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT())")
    tol = w.add(
        f"UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-07),{length},"
        "'distance_accuracy_value','confusion accuracy')"
    )
    ctx = w.add(
        f"(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT(({tol}))"
        f"GLOBAL_UNIT_ASSIGNED_CONTEXT(({length},{angle},{solid}))"
        "REPRESENTATION_CONTEXT('Context3D','3D Context with UNIT and UNCERTAINTY'))"
    )

    def product(name: str) -> tuple[str, str]:
        """(product definition, its product definition shape)."""
        prod = w.add(f"PRODUCT({string(name)},{string(name)},'',({product_ctx}))")
        w.add(f"PRODUCT_RELATED_PRODUCT_CATEGORY('part',$,({prod}))")
        formation = w.add(f"PRODUCT_DEFINITION_FORMATION('','',{prod})")
        definition = w.add(f"PRODUCT_DEFINITION('design','',{formation},{def_ctx})")
        return definition, w.add(f"PRODUCT_DEFINITION_SHAPE('','',{definition})")

    asm_def, asm_shape = product("two_link_arm")
    asm_origin = w.placement()
    component_origins = [w.placement(centre) for _, _, centre, _ in PARTS]
    asm_rep = w.add(
        f"SHAPE_REPRESENTATION('two_link_arm',({','.join([asm_origin, *component_origins])}),{ctx})"
    )
    w.add(f"SHAPE_DEFINITION_REPRESENTATION({asm_shape},{asm_rep})")

    styled: list[str] = []
    for index, (name, size, _centre, colour) in enumerate(PARTS):
        part_def, part_shape = product(name)
        brep = box_brep(w, size)
        part_origin = w.placement()
        part_rep = w.add(
            f"ADVANCED_BREP_SHAPE_REPRESENTATION({string(name)},({part_origin},{brep}),{ctx})"
        )
        w.add(f"SHAPE_DEFINITION_REPRESENTATION({part_shape},{part_rep})")
        if colour is not None:
            rgb = w.add(f"COLOUR_RGB('',{','.join(num(c) for c in colour)})")
            fill = w.add(f"FILL_AREA_STYLE_COLOUR('',{rgb})")
            area = w.add(f"FILL_AREA_STYLE('',({fill}))")
            surface = w.add(f"SURFACE_STYLE_FILL_AREA({area})")
            side = w.add(f"SURFACE_SIDE_STYLE('',({surface}))")
            usage = w.add(f"SURFACE_STYLE_USAGE(.BOTH.,{side})")
            style = w.add(f"PRESENTATION_STYLE_ASSIGNMENT(({usage}))")
            styled.append(w.add(f"STYLED_ITEM('color',({style}),{brep})"))
        usage_id = f"NAUO{index + 1}"
        nauo = w.add(
            f"NEXT_ASSEMBLY_USAGE_OCCURRENCE({string(usage_id)},{string(name)},'',"
            f"{asm_def},{part_def},$)"
        )
        nauo_shape = w.add(f"PRODUCT_DEFINITION_SHAPE('Placement','',{nauo})")
        transform = w.add(
            f"ITEM_DEFINED_TRANSFORMATION('','',{part_origin},{component_origins[index]})"
        )
        relation = w.add(
            f"(REPRESENTATION_RELATIONSHIP('','',{part_rep},{asm_rep})"
            f"REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION({transform})"
            "SHAPE_REPRESENTATION_RELATIONSHIP())"
        )
        w.add(f"CONTEXT_DEPENDENT_SHAPE_REPRESENTATION({relation},{nauo_shape})")
    w.add(f"MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION('',({','.join(styled)}),{ctx})")

    header = (
        "ISO-10303-21;\n"
        "HEADER;\n"
        "FILE_DESCRIPTION(('Robotic_Simulator STEP import fixture'),'2;1');\n"
        "FILE_NAME('two_link_arm.step','2026-12-09T00:00:00',(''),(''),"
        "'tools/make_step_fixture.py','Robotic_Simulator','');\n"
        "FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));\n"
        "ENDSEC;\n"
        "DATA;\n"
    )
    return header + "\n".join(w.lines) + "\nENDSEC;\nEND-ISO-10303-21;\n"


def main() -> None:
    OUT.parent.mkdir(parents=True, exist_ok=True)
    text = build()
    OUT.write_text(text, encoding="ascii", newline="\n")
    print(f"wrote {OUT} ({len(text)} bytes)")


if __name__ == "__main__":
    main()
