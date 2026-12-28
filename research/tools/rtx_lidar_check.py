#!/usr/bin/env python3
"""
Does the RTX LiDAR of this Isaac Sim see instanced geometry, and what noise and timing does it give?

Standalone (no OmniLRS), in the simulator image:
  /isaac-sim/python.sh rtx_lidar_check.py --out /out/rtx_lidar_check.json

Scene: a flat ground slab and three 0.5 m cubes 4 m from the sensor, one per way of placing geometry:
  plain       an ordinary mesh prim;
  reference   an instanceable reference to a prototype (how OmniLRS places rocks with
              use_point_instancer: False);
  instancer   a UsdGeom.PointInstancer with its prototype under the instancer prim, as WorldBuilders'
              createInstancerAndCache does (use_point_instancer: True).
For each cube: RTX LiDAR returns inside its box, and whether a PhysX ray (what the navigation LiDAR of the
nav stream casts) hits it. Then the spread of RTX returns about the plain cube's front face and about the
ground (range noise), and the per-point time offsets within a frame.
"""
import argparse
import json

from isaacsim import SimulationApp

parser = argparse.ArgumentParser()
parser.add_argument("--out", required=True)
parser.add_argument("--frames", type=int, default=120)
parser.add_argument("--config", default="Example_Rotary")
parser.add_argument("--material", default="", help="MDL file bound to the ground and the plain cube: name=path")
parser.add_argument("--profile", default="", help="selected_lidar_rtx.json to apply (needs /omnilrs mounted)")
parser.add_argument("--noise", default="", help="noise level of the profile")
parser.add_argument("--set", action="append", default=[], help="noise override name=value")
parser.add_argument("--housing", default="", help="cylinder around the sensor origin: plain | single_sided | culled")
parser.add_argument("--late", action="store_true", help="create the sensor while the timeline is playing")
parser.add_argument("--parent", action="store_true", help="create the sensor under a translated parent Xform")
args, _ = parser.parse_known_args()

simulation_app = SimulationApp({"headless": True, "enable_motion_bvh": True})

import isaacsim.core.experimental.utils.app as app_utils  # noqa: E402
import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.sensors.experimental.rtx import Lidar, LidarSensor, parse_generic_model_output_data  # noqa: E402
from omni.physx import get_physx_scene_query_interface  # noqa: E402
from omni.replicator.core import Writer  # noqa: E402
from pxr import Gf, Sdf, UsdGeom, UsdPhysics  # noqa: E402

omni.usd.get_context().new_stage()
stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
UsdPhysics.Scene.Define(stage, "/physicsScene")

SIZE = 0.5
SENSOR = np.array([0.0, 0.0, 0.6])
TARGETS = {
    "plain": np.array([4.0, 0.0, SIZE / 2]),
    "reference": np.array([0.0, 4.0, SIZE / 2]),
    "instancer": np.array([-4.0, 0.0, SIZE / 2]),
}


def cube(path, position, size, collider=True):
    prim = UsdGeom.Cube.Define(stage, path)
    prim.CreateSizeAttr(1.0)
    xform = UsdGeom.Xformable(prim)
    xform.AddTranslateOp().Set(Gf.Vec3d(*map(float, position)))
    xform.AddScaleOp().Set(Gf.Vec3f(*map(float, size)))
    if collider:
        UsdPhysics.CollisionAPI.Apply(prim.GetPrim())
    return prim.GetPrim()


def instancer(path, prototype_path, position):
    prim = UsdGeom.PointInstancer.Define(stage, path)
    prim.CreatePrototypesRel().SetTargets([Sdf.Path(prototype_path)])
    prim.CreateProtoIndicesAttr([0])
    prim.CreatePositionsAttr([Gf.Vec3f(*map(float, position))])
    prim.CreateOrientationsAttr([Gf.Quath(1, 0, 0, 0)])
    prim.CreateScalesAttr([Gf.Vec3f(1, 1, 1)])


cube("/World/ground", (0, 0, -0.05), (40, 40, 0.1))
cube("/World/plain", TARGETS["plain"], (SIZE,) * 3)

# Instanceable reference to a prototype kept invisible (the OmniLRS CustomInstancer cache).
UsdGeom.Xform.Define(stage, "/World/cache")
UsdGeom.Xform.Define(stage, "/World/cache/proto")
cube("/World/cache/proto/mesh", (0, 0, 0), (SIZE,) * 3)
UsdGeom.Imageable(stage.GetPrimAtPath("/World/cache")).MakeInvisible()
ref = UsdGeom.Xform.Define(stage, "/World/reference")
ref.AddTranslateOp().Set(Gf.Vec3d(*map(float, TARGETS["reference"])))
ref.GetPrim().GetReferences().AddInternalReference("/World/cache/proto")
ref.GetPrim().SetInstanceable(True)
UsdGeom.Imageable(ref.GetPrim()).MakeVisible()

# Prototype root: an identity Xform under the instancer, the geometry below it.
UsdGeom.PointInstancer.Define(stage, "/World/instancer")
UsdGeom.Xform.Define(stage, "/World/instancer/proto")
cube("/World/instancer/proto/mesh", (0, 0, 0), (SIZE,) * 3)
instancer("/World/instancer", "/World/instancer/proto", TARGETS["instancer"])

if args.material:
    import omni.kit.commands
    from pxr import UsdShade

    name, mdl = args.material.split("=")
    omni.kit.commands.execute("CreateMdlMaterialPrimCommand", mtl_url=mdl, mtl_name=name, mtl_path="/World/Looks/" + name)
    for _ in range(10):
        simulation_app.update()
    material = UsdShade.Material(stage.GetPrimAtPath("/World/Looks/" + name))
    for path in ("/World/ground", "/World/plain"):
        UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(path)).Bind(material)

if args.late:
    app_utils.play()
    for _ in range(30):
        simulation_app.update()
lidar_path, lidar_translation = "/World/lidar", SENSOR
if args.parent:
    mount = UsdGeom.Xform.Define(stage, "/World/mount")
    mount.AddTranslateOp().Set(Gf.Vec3d(*map(float, SENSOR)))
    lidar_path, lidar_translation = "/World/mount/lidar", np.zeros(3)
lidar = Lidar.create(
    lidar_path,
    config=args.config,
    translations=lidar_translation,
    aux_output_level="BASIC",
    attributes={
        "omni:sensor:Core:elementsCoordsType": "CARTESIAN",
        "omni:sensor:Core:outputFrameOfReference": "WORLD",
    },
)
lidar_prim = stage.GetPrimAtPath(lidar.paths[0])
applied = None
if args.profile:
    import sys

    sys.path.insert(0, "/omnilrs/src/environments_wrappers/ros2")
    from rtx_lidar_profile import apply_profile, load_profile

    overrides = {k: float(v) for k, v in (item.split("=") for item in args.set)}
    applied = apply_profile(lidar_prim, load_profile(args.profile, args.noise or None, overrides))
if args.housing:
    housing = UsdGeom.Cylinder.Define(stage, "/World/housing")
    housing.CreateRadiusAttr(0.05)
    housing.CreateHeightAttr(0.08)
    housing.CreateAxisAttr("Z")
    housing.AddTranslateOp().Set(Gf.Vec3d(*map(float, SENSOR)))
    if args.housing in ("single_sided", "culled"):
        housing.CreateDoubleSidedAttr(False)
    if args.housing == "single_sided":
        from isaacsim.core.experimental.materials import NonVisualMaterial
        from pxr import UsdShade

        material = NonVisualMaterial("/World/housing_material", bases="plastic", coatings="none", attributes="single_sided")
        UsdShade.MaterialBindingAPI.Apply(housing.GetPrim()).Bind(material.materials[0])
sensor = LidarSensor(lidar, annotators=[])
attributes = {a.GetName(): str(a.Get()) for a in lidar_prim.GetAttributes()
              if a.GetName().startswith("omni:sensor:Core:") and a.Get() is not None
              and not hasattr(a.Get(), "__len__") or a.GetName().endswith("Type")}


class Collect(Writer):
    def __init__(self):
        self.data_structure = "renderProduct"
        self.annotators = [rep.annotators.get("GenericModelOutput")]
        self.frames = []

    def write(self, data):
        for rp_data in data.get("renderProducts", {}).values():
            raw = rp_data.get("GenericModelOutput")
            if isinstance(raw, dict):
                raw = raw.get("data")
            gmo = parse_generic_model_output_data(raw)
            if gmo.numElements > 0:
                n = gmo.numElements
                self.frames.append(dict(
                    points=np.column_stack((gmo.x, gmo.y, gmo.z)).astype(np.float64)[:n],
                    offsets_ns=np.asarray(gmo.timeOffsetNs)[:n].astype(np.int64),
                    stamp_ns=int(gmo.timestampNs)))


rep.WriterRegistry.register(Collect)
writer = sensor.attach_writer("Collect")
app_utils.play()
for _ in range(args.frames):
    simulation_app.update()

report = dict(housing=args.housing, profile=applied, material=args.material, late=args.late, parent=args.parent, isaac_config=args.config, lidar_attributes=attributes, frames=len(writer.frames), targets={})
if writer.frames:
    points = np.concatenate([f["points"] for f in writer.frames])
    counts = [len(f["points"]) for f in writer.frames]
    stamps = np.array([f["stamp_ns"] for f in writer.frames], dtype=np.int64)
    spans = [int(f["offsets_ns"].max() - f["offsets_ns"].min()) for f in writer.frames]
    report.update(points_total=int(len(points)), points_per_frame_median=float(np.median(counts)),
                  frame_period_ms_median=float(np.median(np.diff(stamps)) / 1e6) if len(stamps) > 1 else None,
                  offset_span_ms_median=float(np.median(spans) / 1e6),
                  distinct_offsets_in_a_frame=int(len(np.unique(writer.frames[-1]["offsets_ns"]))))
    for name, centre in TARGETS.items():
        inside = np.all(np.abs(points - centre) < SIZE / 2 + 0.08, axis=1)
        report["targets"][name] = dict(rtx_points=int(inside.sum()))
    # Range noise: the plain cube's face towards the sensor (x = 3.75) and the ground (z = 0).
    face = points[(np.abs(points[:, 0] - (4.0 - SIZE / 2)) < 0.08) & (np.abs(points[:, 1]) < SIZE / 2 - 0.03)
                  & (points[:, 2] > 0.03) & (points[:, 2] < SIZE - 0.03)]
    ground = points[(np.abs(points[:, 2]) < 0.08) & (np.linalg.norm(points[:, :2], axis=1) > 1.0)
                    & (np.linalg.norm(points[:, :2], axis=1) < 3.0)]
    if len(face) > 20:
        report["face_x_mean_error_m"] = float(face[:, 0].mean() - (4.0 - SIZE / 2))
        report["face_x_std_m"] = float(face[:, 0].std())
        report["face_points"] = int(len(face))
    report["ground_points_any"] = int(len(ground))
    if len(ground) > 20:
        ranges = np.linalg.norm(ground - SENSOR, axis=1)
        # A height error dz at grazing angle is a range error dz * range / sensor height.
        report["ground_z_std_m"] = float(ground[:, 2].std())
        report["ground_range_std_m"] = float((ground[:, 2] * ranges / SENSOR[2]).std())
        report["ground_points"] = int(len(ground))
    elevation = np.degrees(np.arctan2(points[:, 2] - SENSOR[2], np.linalg.norm(points[:, :2] - SENSOR[:2], axis=1)))
    report["elevation_deg_min_max"] = [float(elevation.min()), float(elevation.max())]
    last = writer.frames[-1]["points"]
    rings = np.degrees(np.arctan2(last[:, 2] - SENSOR[2], np.linalg.norm(last[:, :2] - SENSOR[:2], axis=1)))
    report["distinct_elevations_0p2deg"] = int(len(np.unique(np.round(rings / 0.2))))
    report["range_min_max_m"] = [float(np.linalg.norm(points - SENSOR, axis=1).min()),
                                 float(np.linalg.norm(points - SENSOR, axis=1).max())]

query = get_physx_scene_query_interface()
for name, centre in TARGETS.items():
    direction = centre - SENSOR
    distance = float(np.linalg.norm(direction))
    direction = direction / distance
    hits = []

    def collect(hit, hits=hits):
        hits.append((float(hit.distance), str(hit.collision)))
        return True

    query.raycast_all(tuple(map(float, SENSOR)), tuple(map(float, direction)), distance + 1.0, collect)
    hits.sort()
    expected = distance - SIZE / 2 * distance / abs(direction[np.argmax(np.abs(direction))] * distance)
    report["targets"].setdefault(name, {}).update(
        physx_hit=bool(hits and hits[0][0] < distance), physx_first_hit_m=hits[0][0] if hits else None,
        physx_first_collider=hits[0][1] if hits else None, expected_face_range_m=float(expected))

with open(args.out, "w") as stream:
    json.dump(report, stream, indent=2)
print("RTX_LIDAR_CHECK " + json.dumps(report))
app_utils.stop()
simulation_app.close()
