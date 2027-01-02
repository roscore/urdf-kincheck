"""Optional OpenUSD -> Kincheck URDF 1.1 bridge. No simulator, network, or asset resolver.
The pure snapshot conversion is dependency-free; .usda input requires user-installed pxr.
"""
import argparse
import json
import math
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET

SCHEMA = "kincheck-usd-rigid-v1"
MAX_BYTES = 5_000_000
IDENT = re.compile(r"/(?:[A-Za-z_][A-Za-z0-9_]*)(?:/[A-Za-z_][A-Za-z0-9_]*)*\Z")
IDENTITY = ((1.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0))


class BridgeError(ValueError):
    pass


def need(ok, message):
    if not ok:
        raise BridgeError(message)


def keys(obj, expected, where):
    need(isinstance(obj, dict) and set(obj) == set(expected.split()), f"{where}: unexpected or missing fields")


def number(x, where):
    need(type(x) in (int, float) and math.isfinite(x), f"{where}: not a finite number")
    return float(x)


def positive(x, where):
    x = number(x, where)
    need(x > 0, f"{where}: must be positive")
    return x


def vec(x, n, where):
    need(isinstance(x, (list, tuple)) and len(x) == n, f"{where}: expected {n} components")
    return tuple(number(v, where) for v in x)


def quat(x, where):
    q = vec(x, 4, where)
    norm = math.hypot(*q)
    need(abs(norm - 1.0) <= 1e-5, f"{where}: quaternion is not unit length")
    return tuple(v / norm for v in q)


def qm(a, b):
    w, x, y, z = a
    d, e, f, g = b
    return (w*d-x*e-y*f-z*g, w*e+x*d+y*g-z*f, w*f-x*g+y*d+z*e, w*g+x*f-y*e+z*d)


def qc(q):
    return (q[0], -q[1], -q[2], -q[3])


def rotate(q, v):
    return qm(qm(q, (0.0, *v)), qc(q))[1:]


def add(a, b):
    return tuple(x+y for x, y in zip(a, b))


def mul(tf, other):
    a, p = tf
    b, t = other
    return qm(a, b), add(p, rotate(a, t))


def inv(tf):
    q, p = tf
    qi = qc(q)
    return qi, rotate(qi, tuple(-x for x in p))


def tf(obj, unit, where):
    keys(obj, "translation rotation_wxyz", where)
    return quat(obj["rotation_wxyz"], where), tuple(number(x*unit, where) for x in vec(obj["translation"], 3, where))


def same_pose(a, b):
    pq, pt = mul(inv(a), b)
    # Absolute SI distance and sign-independent quaternion rotation tolerance.
    return math.hypot(*pt) <= 1e-6 and math.hypot(*pq[1:]) <= 5e-7


def path(s, where):
    need(isinstance(s, str) and len(s) <= 1024 and IDENT.fullmatch(s), f"{where}: invalid prim path")
    return s


def fmt(x):
    return format(number(x, "converted value"), ".17g")


def fmtv(x):
    return " ".join(fmt(v) for v in x)


def origin(parent, transform):
    q, t = transform
    q = quat(q, "converted rotation")
    return ET.SubElement(parent, "origin", xyz=fmtv(t), quat_xyzw=fmtv((*q[1:], q[0])))


def joint_name(prefix, prim, index):
    return f"{prefix}_{index}_{prim.rsplit('/', 1)[-1]}"


def emit(snapshot):
    """Strict stage-space snapshot -> SI, Z-up, frame-preserving URDF for analysis."""
    keys(snapshot, "schema meters_per_unit kilograms_per_unit up_axis bodies joints", "snapshot")
    need(snapshot["schema"] == SCHEMA, "unsupported snapshot schema")
    u = positive(snapshot["meters_per_unit"], "meters_per_unit")
    kg = positive(snapshot["kilograms_per_unit"], "kilograms_per_unit")
    scale_i = positive(kg*u*u, "inertia unit conversion")
    up = snapshot["up_axis"]
    need(up in ("Y", "Z"), "only Y-up or Z-up stages are supported")
    up_tf = ((math.sqrt(0.5), math.sqrt(0.5), 0.0, 0.0), (0.0, 0.0, 0.0)) if up == "Y" else IDENTITY
    need(isinstance(snapshot["bodies"], list) and 1 <= len(snapshot["bodies"]) <= 256, "expected 1..256 rigid bodies")
    need(isinstance(snapshot["joints"], list) and len(snapshot["joints"]) <= 255, "expected at most 255 joints")
    bodies = {}
    for i, b in enumerate(snapshot["bodies"]):
        keys(b, "path transform mass center_of_mass principal_axes_wxyz diagonal_inertia geometry", "body")
        p = path(b["path"], "body")
        need(p not in bodies, "duplicate body path")
        world = tf(b["transform"], u, p)
        mass = positive(positive(b["mass"], p)*kg, p)
        inertia = tuple(positive(x*scale_i, p) for x in vec(b["diagonal_inertia"], 3, p))
        longest = max(inertia)
        need(sum(x/longest for x in inertia) >= 2.0-1e-12, f"{p}: nonphysical principal inertia")
        it = (quat(b["principal_axes_wxyz"], p), tuple(number(x*u, p) for x in vec(b["center_of_mass"], 3, p)))
        need(isinstance(b["geometry"], list) and len(b["geometry"]) <= 256, f"{p}: geometry count unsupported")
        bodies[p] = {"name": joint_name("body", p, i), "world": world, "mass": mass, "inertia": inertia, "it": it, "geometry": b["geometry"], "link": IDENTITY}
    joints = []
    parent = {}
    seen = set()
    for i, j in enumerate(snapshot["joints"]):
        keys(j, "path type body0 body1 frame0 frame1 axis lower upper", "joint")
        p = path(j["path"], "joint")
        need(p not in seen and p not in bodies, "duplicate joint path")
        seen.add(p)
        a, b = path(j["body0"], p), path(j["body1"], p)
        need(a in bodies and b in bodies and a != b and b not in parent, f"{p}: missing body, self-loop or second parent")
        f0, f1 = tf(j["frame0"], u, p), tf(j["frame1"], u, p)
        need(same_pose(mul(bodies[a]["world"], f0), mul(bodies[b]["world"], f1)), f"{p}: authored zero joint frames do not coincide")
        kind = j["type"]
        need(kind in ("fixed", "revolute", "continuous", "prismatic"), f"{p}: unsupported joint type")
        axis = j["axis"]
        limit = None
        if kind == "fixed":
            need(axis is None and j["lower"] is None and j["upper"] is None, f"{p}: fixed joint cannot have axis/limits")
        else:
            need(axis in ("X", "Y", "Z"), f"{p}: invalid axis")
            if kind == "continuous":
                need(j["lower"] is None and j["upper"] is None, f"{p}: continuous joint cannot have bounds")
            else:
                lower, upper = number(j["lower"], p), number(j["upper"], p)
                factor = math.pi / 180 if kind == "revolute" else u
                lower, upper = number(lower*factor, p), number(upper*factor, p)
                need(lower <= 0.0 <= upper and lower < upper, f"{p}: bounds must contain zero and have positive span")
                limit = lower, upper
        parent[b] = a
        bodies[b]["link"] = f1
        joints.append((joint_name("joint", p, i), kind, a, b, f0, axis, limit))
    roots = set(bodies) - set(parent)
    need(len(roots) == 1 and len(joints) == len(bodies)-1, "expected one connected rigid-body tree")
    root = next(iter(roots))
    for p in bodies:
        visited = set()
        while p in parent:
            need(p not in visited, "joint cycle")
            visited.add(p)
            p = parent[p]
        need(p == root, "disconnected rigid body")
    robot = ET.Element("robot", name="usd_kincheck_snapshot", version="1.1")
    ET.SubElement(robot, "link", name="stage_world")
    for p, b in bodies.items():
        link = ET.SubElement(robot, "link", name=b["name"])
        link.append(ET.Comment(f" USD body {p} "))
        rebased = inv(b["link"])
        inertial = ET.SubElement(link, "inertial")
        origin(inertial, mul(rebased, b["it"]))
        ET.SubElement(inertial, "mass", value=fmt(b["mass"]))
        xx, yy, zz = b["inertia"]
        ET.SubElement(inertial, "inertia", ixx=fmt(xx), ixy="0", ixz="0", iyy=fmt(yy), iyz="0", izz=fmt(zz))
        for g in b["geometry"]:
            keys(g, "type dimensions transform visual collision", "geometry")
            kind = g["type"]
            need(kind in ("box", "sphere", "cylinder"), f"{p}: unsupported shape")
            need(type(g["visual"]) is bool and type(g["collision"]) is bool and (g["visual"] or g["collision"]), "geometry requires visual and/or collision")
            n = {"box": 3, "sphere": 1, "cylinder": 2}[kind]
            dims = tuple(positive(x*u, "geometry size") for x in vec(g["dimensions"], n, "geometry size"))
            pose = mul(rebased, tf(g["transform"], u, "geometry transform"))
            if kind == "box":
                attrs = {"size": fmtv(dims)}
            elif kind == "sphere":
                attrs = {"radius": fmt(dims[0])}
            else:
                attrs = {"radius": fmt(dims[0]), "length": fmt(dims[1])}
            for tag in ("visual", "collision"):
                if g[tag]:
                    geom = ET.SubElement(link, tag)
                    origin(geom, pose)
                    ET.SubElement(ET.SubElement(geom, "geometry"), kind, **attrs)
    root_joint = ET.SubElement(robot, "joint", name="stage_to_root", type="fixed")
    ET.SubElement(root_joint, "parent", link="stage_world")
    ET.SubElement(root_joint, "child", link=bodies[root]["name"])
    origin(root_joint, mul(up_tf, bodies[root]["world"]))
    for name, kind, a, b, f0, axis, limit in joints:
        j = ET.SubElement(robot, "joint", name=name, type=kind)
        ET.SubElement(j, "parent", link=bodies[a]["name"])
        ET.SubElement(j, "child", link=bodies[b]["name"])
        origin(j, mul(inv(bodies[a]["link"]), f0))
        if axis:
            ET.SubElement(j, "axis", xyz={"X": "1 0 0", "Y": "0 1 0", "Z": "0 0 1"}[axis])
        # USD standard joint has no equivalent generic effort/velocity rating.
        # Deliberately omit these instead of synthesizing validated drive limits.
        if limit:
            ET.SubElement(j, "limit", lower=fmt(limit[0]), upper=fmt(limit[1]))
    ET.indent(robot, space="  ")
    result = ET.tostring(robot, encoding="unicode") + "\n"
    need(len(result.encode("utf-8")) <= MAX_BYTES, "converted URDF exceeds 5 MB")
    return result


def read_input(filepath, suffix):
    raw_path = str(filepath)
    need(not raw_path.startswith(("\\\\", "//")) and "://" not in raw_path, "remote or UNC input is not supported")
    f = Path(filepath)
    need(f.suffix.lower() == suffix and not f.is_symlink() and f.is_file(), f"expected regular local {suffix} file")
    with f.open("rb") as source:
        raw = source.read(MAX_BYTES+1)
    need(len(raw) <= MAX_BYTES, "input exceeds 5 MB")
    return raw.decode("utf-8")


def preflight_usda(raw):
    need(raw.startswith("#usda 1.0\n") or raw.startswith("#usda 1.0\r\n"), "expected ASCII #usda 1.0; binary USD is unsupported")
    # Conservative lexical rejection before a stage or resolver exists; also
    # rejects such terms inside comments/strings (this is not a USDA parser).
    forbidden = r"\b(?:subLayers|references|payload|inherits|specializes|variantSet|variantSets|variants|relocates|clips|timeSamples|instanceable|over|class)\b"
    need("@" not in raw and not re.search(forbidden, raw), "composition, assets, instancing, overrides and time samples are unsupported")


def snapshot_json(raw):
    def unique(pairs):
        out = {}
        for k, v in pairs:
            need(k not in out, "duplicate snapshot field")
            out[k] = v
        return out
    return json.loads(raw, object_pairs_hook=unique)



def qdict(q, p):
    return {"rotation_wxyz": tuple(q), "translation": tuple(p)}


def pxr_quat(q):
    return (float(q.GetReal()), *(float(x) for x in q.GetImaginary()))


def extract_usda(raw):
    """Use official OpenUSD parsing, not ad-hoc parsing of USDA syntax."""
    preflight_usda(raw)
    try:
        from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics
    except ImportError as error:
        raise BridgeError("optional OpenUSD Python bindings (pxr) are unavailable; use a local official Isaac USD-to-URDF export or the documented JSON snapshot") from error
    layer = Sdf.Layer.CreateAnonymous("kincheck.usda")
    need(layer.ImportFromString(raw), "OpenUSD could not parse the USDA layer")
    need(not layer.subLayerPaths and not layer.GetExternalReferences(), "external composition is not supported")
    stage = Usd.Stage.Open(layer, load=Usd.Stage.LoadNone)
    need(stage and len(stage.GetUsedLayers()) <= 2, "expected one self-contained stage")
    for metadata in ("upAxis", "metersPerUnit", "kilogramsPerUnit"):
        need(stage.HasAuthoredMetadata(metadata), f"stage must explicitly author {metadata}")
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())

    def rigid_matrix_pose(m, where):
        p = tuple(float(x) for x in m.Transform(Gf.Vec3d(0)))
        cols = [tuple(float(x) for x in m.TransformDir(Gf.Vec3d(*v))) for v in ((1,0,0),(0,1,0),(0,0,1))]
        need(all(math.isfinite(x) for row in [p, *cols] for x in row), "non-finite transform")
        dot = lambda a,b: sum(x*y for x,y in zip(a,b))
        a,b,c = cols
        cross = (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])
        need(all(abs(dot(x,y)-(1 if i==j else 0)) <= 1e-7 for i,x in enumerate(cols) for j,y in enumerate(cols)) and abs(dot(cross,c)-1) <= 1e-7 and all(abs(m[i][3]) <= 1e-9 for i in range(3)) and abs(m[3][3]-1) <= 1e-9, f"{where}: scale, shear, reflection or projective transform unsupported")
        q = quat(pxr_quat(m.ExtractRotationQuat()), "world transform")
        return q, p

    def matrix_pose(prim):
        return rigid_matrix_pose(cache.GetLocalToWorldTransform(prim), prim.GetPath())

    def authored(attr, where):
        need(attr and attr.HasAuthoredValueOpinion() and attr.Get() is not None, f"{where}: explicit {attr.GetName()} required")
        return attr.Get()

    body_attrs = {"physics:rigidBodyEnabled", "physics:kinematicEnabled", "physics:mass", "physics:centerOfMass", "physics:diagonalInertia", "physics:principalAxes"}
    joint_attrs = {"physics:jointEnabled", "physics:collisionEnabled", "physics:excludeFromArticulation", "physics:localPos0", "physics:localRot0", "physics:localPos1", "physics:localRot1", "physics:axis", "physics:lowerLimit", "physics:upperLimit"}
    shape_attrs = {"size", "radius", "height", "axis", "physics:collisionEnabled"}
    supported = {"Xform", "Scope", "Cube", "Sphere", "Cylinder", "PhysicsFixedJoint", "PhysicsRevoluteJoint", "PhysicsPrismaticJoint"}
    schemas_allowed = {"PhysicsRigidBodyAPI", "PhysicsMassAPI", "PhysicsArticulationRootAPI", "PhysicsCollisionAPI"}
    prims = list(stage.TraverseAll())
    need(0 < len(prims) <= 1024, "unsupported prim count")
    for prim in prims:
        p = str(prim.GetPath()); path(p, "prim")
        kind = str(prim.GetTypeName())
        need(prim.IsDefined() and prim.IsActive() and not prim.IsInstance() and not prim.IsInstanceable(), f"{p}: inactive, undefined or instance prim unsupported")
        need(kind in supported, f"{p}: unsupported USD prim type {kind}")
        schemata = set(prim.GetAppliedSchemas())
        # GetAppliedSchemas omits unregistered API names (e.g. PhysX extensions
        # without Isaac); inspect authored metadata as well, fail closed.
        declared = prim.GetMetadata("apiSchemas")
        if declared is not None:
            schemata.update(str(name) for name in declared.GetAppliedItems())
        need(schemata <= schemas_allowed, f"{p}: unsupported API schemas {schemata - schemas_allowed}")
        need("PhysicsRigidBodyAPI" not in schemata or kind == "Xform", f"{p}: rigid body must be an Xform")
        need("PhysicsMassAPI" not in schemata or "PhysicsRigidBodyAPI" in schemata, f"{p}: mass must be authored on the rigid body")
        need("PhysicsCollisionAPI" not in schemata or kind in ("Cube", "Sphere", "Cylinder"), f"{p}: collider must be a supported primitive")
        for attr in prim.GetAuthoredAttributes():
            name = str(attr.GetName())
            allowed = {"visibility", "purpose", "xformOpOrder"}
            if "PhysicsRigidBodyAPI" in schemata:
                allowed |= body_attrs
            if kind.startswith("Physics"):
                allowed |= joint_attrs
            if kind in ("Cube", "Sphere", "Cylinder"):
                allowed |= shape_attrs
            need(name in allowed or name.startswith("xformOp:"), f"{p}: unsupported authored attribute {name}")
            need(not attr.GetNumTimeSamples() and not attr.GetConnections(), f"{p}: time-varying or connected attribute unsupported")
        for rel in prim.GetAuthoredRelationships():
            need(kind.startswith("Physics") and str(rel.GetName()) in ("physics:body0", "physics:body1"), f"{p}: unsupported authored relationship")
        # Check every authored local transform, not just the world product:
        # inverse scales on a parent and child must not silently cancel.
        if prim.IsA(UsdGeom.Xformable):
            rigid_matrix_pose(UsdGeom.Xformable(prim).GetLocalTransformation(), p)
        if prim.IsA(UsdGeom.Imageable):
            need(str(UsdGeom.Imageable(prim).ComputePurpose()) == "default", f"{p}: non-default purpose unsupported")
    art = [p for p in prims if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
    need(len(art) <= 1, "multiple articulations unsupported")
    bodies = {}
    worlds = {}
    for prim in prims:
        if not prim.HasAPI(UsdPhysics.RigidBodyAPI):
            continue
        where = str(prim.GetPath())
        rigid = UsdPhysics.RigidBodyAPI(prim)
        need(rigid.GetRigidBodyEnabledAttr().Get() and not rigid.GetKinematicEnabledAttr().Get(), f"{where}: disabled or kinematic rigid body unsupported")
        need(prim.HasAPI(UsdPhysics.MassAPI), f"{where}: explicit MassAPI required")
        mass = UsdPhysics.MassAPI(prim)
        w = matrix_pose(prim); worlds[where] = w
        bodies[where] = {"path": where, "transform": qdict(*w), "mass": float(authored(mass.GetMassAttr(), where)), "center_of_mass": tuple(authored(mass.GetCenterOfMassAttr(), where)), "principal_axes_wxyz": pxr_quat(authored(mass.GetPrincipalAxesAttr(), where)), "diagonal_inertia": tuple(authored(mass.GetDiagonalInertiaAttr(), where)), "geometry": []}
    for p in bodies:
        need(not any(p != other and p.startswith(other+"/") for other in bodies), "nested rigid bodies unsupported")
    for prim in prims:
        kind = str(prim.GetTypeName())
        if kind not in ("Cube", "Sphere", "Cylinder"):
            continue
        where = str(prim.GetPath())
        owners = [p for p in bodies if where.startswith(p+"/")]
        need(len(owners) == 1, f"{where}: geometry must belong to exactly one rigid body")
        owner = owners[0]
        world = matrix_pose(prim)
        local = mul(inv(worlds[owner]), world)
        visual = str(UsdGeom.Imageable(prim).ComputeVisibility()) != "invisible"
        collision = bool(prim.HasAPI(UsdPhysics.CollisionAPI) and UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get())
        if kind == "Cube":
            dims = [float(UsdGeom.Cube(prim).GetSizeAttr().Get())]*3; kind = "box"
        elif kind == "Sphere":
            dims = [float(UsdGeom.Sphere(prim).GetRadiusAttr().Get())]; kind = "sphere"
        else:
            cyl = UsdGeom.Cylinder(prim)
            dims = [float(cyl.GetRadiusAttr().Get()), float(cyl.GetHeightAttr().Get())]; kind = "cylinder"
            axis = str(cyl.GetAxisAttr().Get()); h = math.sqrt(0.5)
            correction = {"X": (h,0,h,0), "Y": (h,-h,0,0), "Z": IDENTITY[0]}
            need(axis in correction, "unsupported cylinder axis")
            local = mul(local, (correction[axis], IDENTITY[1]))
        bodies[owner]["geometry"].append({"type": kind, "dimensions": dims, "transform": qdict(*local), "visual": visual, "collision": collision})
    joints = []
    for prim in prims:
        kind = str(prim.GetTypeName())
        if not kind.startswith("Physics"):
            continue
        where = str(prim.GetPath()); j = UsdPhysics.Joint(prim)
        need(j.GetJointEnabledAttr().Get() and not j.GetExcludeFromArticulationAttr().Get() and not j.GetCollisionEnabledAttr().Get(), f"{where}: unsupported joint state or collision option")
        a, b = j.GetBody0Rel().GetTargets(), j.GetBody1Rel().GetTargets()
        need(len(a)==len(b)==1, f"{where}: joint must attach to two explicit rigid bodies")
        a,b = str(a[0]),str(b[0])
        need(a in bodies and b in bodies, f"{where}: attachments must target rigid bodies directly")
        f0 = qdict(pxr_quat(j.GetLocalRot0Attr().Get()), j.GetLocalPos0Attr().Get())
        f1 = qdict(pxr_quat(j.GetLocalRot1Attr().Get()), j.GetLocalPos1Attr().Get())
        axis = lower = upper = None
        if kind == "PhysicsFixedJoint":
            kind = "fixed"
        else:
            schema = UsdPhysics.RevoluteJoint(prim) if kind == "PhysicsRevoluteJoint" else UsdPhysics.PrismaticJoint(prim)
            kind = "revolute" if kind == "PhysicsRevoluteJoint" else "prismatic"
            axis = str(schema.GetAxisAttr().Get())
            lower, upper = float(schema.GetLowerLimitAttr().Get()), float(schema.GetUpperLimitAttr().Get())
            if kind == "revolute" and lower == -math.inf and upper == math.inf:
                kind, lower, upper = "continuous", None, None
        joints.append({"path": where, "type": kind, "body0": a, "body1": b, "frame0": f0, "frame1": f1, "axis": axis, "lower": lower, "upper": upper})
    return {"schema": SCHEMA, "meters_per_unit": float(UsdGeom.GetStageMetersPerUnit(stage)), "kilograms_per_unit": float(UsdPhysics.GetStageKilogramsPerUnit(stage)), "up_axis": str(UsdGeom.GetStageUpAxis(stage)), "bodies": list(bodies.values()), "joints": joints}


def main(argv=None):
    parser = argparse.ArgumentParser(description="Local, strict USD rigid tree to URDF for Kincheck analysis (not simulator-ready URDF)")
    parser.add_argument("input", help="local .usda (optional pxr needed) or versioned .json snapshot")
    args = parser.parse_args(argv)
    try:
        if Path(args.input).suffix.lower() == ".json":
            snapshot = snapshot_json(read_input(args.input, ".json"))
        elif Path(args.input).suffix.lower() == ".usda":
            raw = read_input(args.input, ".usda")
            preflight_usda(raw)
            snapshot = extract_usda(raw)
        else:
            raise BridgeError("only .usda and .json inputs are supported; use the official Isaac exporter for other assets")
        output = emit(snapshot)
    except (BridgeError, OSError, UnicodeError, ValueError, OverflowError, TypeError, RuntimeError, RecursionError) as error:
        print(f"usd-kincheck: {error}", file=sys.stderr)
        return 2
    print(output, end="")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
