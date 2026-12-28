# Python Script, API Version = V261
import gc
import math
import os
import time

# --- SETTINGS ---
IN_DIR = r"C:\airbrakes_CFD\CAD_exports"
OUT_DIR = r"C:\airbrakes_CFD\PMDB_exports_WT"
LOG_CSV = os.path.join(OUT_DIR, "batch_prep_log.csv")
SKIP_EXISTING = False  # Flip to True to resume without regenerating existing PMDBs

Y_INLET_M = 2.0
Y_OUTLET_M = -6.0
R_ENC_M = 1.2
R_BODY_MM = 21.971
Y_NOSE_START_MM = 646.2066
Y_BAY_START_MM = 379.476
Y_BAY_END_MM = 431.39
Y_BASE_AFT_MM = 0.00

SHROUD_BB = [-5, 5, 515, 530, -30, -20]

NS_ORDER = (
    "inlet", "outlet", "walls", "symmetry-plane",
    "nosecone", "shroud", "airbrakes", "ubt", "fins", "base", "lbt"
)

if not os.path.exists(OUT_DIR):
    os.makedirs(OUT_DIR)


def sort_key(fname):
    stem = os.path.splitext(fname)[0]
    parts = stem.split("_")
    try:
        return (parts[0].lower(), int(parts[-1]))
    except Exception:
        return (stem.lower(), 0)


def get_bb_mm(obj):
    bb = obj.Shape.GetBoundingBox(Matrix.Identity)
    return (
        bb.MinCorner.X * 1000.0, bb.MaxCorner.X * 1000.0,
        bb.MinCorner.Y * 1000.0, bb.MaxCorner.Y * 1000.0,
        bb.MinCorner.Z * 1000.0, bb.MaxCorner.Z * 1000.0,
    )


def bb_inside(inner, outer, tol=1.5):
    return (
        inner[0] >= outer[0] - tol and inner[1] <= outer[1] + tol and
        inner[2] >= outer[2] - tol and inner[3] <= outer[3] + tol and
        inner[4] >= outer[4] - tol and inner[5] <= outer[5] + tol
    )


def face_rmax_mm(face):
    geom = face.Shape.Geometry
    if isinstance(geom, Cylinder):
        ax = geom.Axis.Direction
        orig = geom.Axis.Origin
        if abs(ax.Y) > 0.999 and math.hypot(orig.X, orig.Z) * 1000.0 < 2.0:
            return geom.Radius * 1000.0
    rmax = 0.0
    for e in face.Edges:
        for pt in (e.Shape.StartPoint, e.Shape.EndPoint):
            r = math.hypot(pt.X, pt.Z) * 1000.0
            if r > rmax:
                rmax = r
    return rmax


def is_coaxial_body_cyl(face, tol=0.5):
    geom = face.Shape.Geometry
    if not isinstance(geom, Cylinder):
        return False
    ax = geom.Axis.Direction
    orig = geom.Axis.Origin
    if abs(ax.Y) < 0.999 or math.hypot(orig.X, orig.Z) * 1000.0 > 2.0:
        return False
    return abs(geom.Radius * 1000.0 - R_BODY_MM) < tol


def create_ns(faces, name):
    sel = FaceSelection.Create(faces)
    res = NamedSelection.Create(sel, Selection.Empty())
    try:
        res.CreatedNamedSelection.SetName(name)
    except Exception:
        NamedSelection.Rename("Group1", name)


def classify_body(b):
    names = [b.GetName().strip().lower()]
    print(names[0])
    if b.Parent:
        names.append(b.Parent.GetName().strip().lower())
    for tag in ("forebody", "airbrakes", "fin can", "nosecone", "lower body"):
        for name in names:
            if tag in name:
                return tag

    # No fallback.
    return "unknown"


def process_one(xt_path, model_name):
    File.ResetProject()
    import_options = ImportOptions.Create()
    import_options.ImportNames = True
    File.Open(xt_path, import_options)
    gc.collect()

    root = GetRootPart()

    # 1. Validate body inventory before merging
    all_bodies = list(root.GetAllBodies())
    grouped = {
        "forebody": [],
        "airbrakes": [],
        "fin can": [],
        "nosecone": [],
        "lower body": [],
        "unknown": [],
    }
    for b in all_bodies:
        grouped[classify_body(b)].append(b)

    assert len(grouped["unknown"]) == 0, "Unrecognized body count=%d" % len(grouped["unknown"])

    is_zero = model_name.endswith("00")
    is_nocam = model_name.startswith("NoCam")
    ab_bbs = [get_bb_mm(b) for b in grouped["airbrakes"]]

    # 2. Merge rocket bodies into one solid (identical to prep_rocket_single.py)
    Combine.Merge(BodySelection.Create(all_bodies), False, 0.1) # merge with tolerance for fins
    merged_bodies = list(root.GetAllBodies())

    assert len(merged_bodies) == 1, "Rocket merge produced %d bodies" % len(merged_bodies)
    rocket_solid = merged_bodies[0]

    # 3. Create 3.0 m radius full cylinder enclosure
    cyl_res = CylinderBody.Create(
        Point.Create(0.0, Y_INLET_M, 0.0),
        Point.Create(0.0, Y_OUTLET_M, 0.0),
        Point.Create(R_ENC_M, Y_OUTLET_M, 0.0),
        ExtrudeType.ForceIndependent
    )
    enclosure = cyl_res.CreatedBodies[0]

    # 4. Subtract merged rocket from enclosure
    opts = MakeSolidsOptions()
    opts.KeepCutter = False
    Combine.Intersect(BodySelection.Create(enclosure), BodySelection.Create(rocket_solid), opts)

    enclosure = None
    scraps = []
    for b in list(root.GetAllBodies()):
        bb = get_bb_mm(b)
        if bb[2] < Y_OUTLET_M * 0.9 and bb[3] > Y_INLET_M * 0.9:
            enclosure = b
        else:
            scraps.append(b)
    assert enclosure is not None, "Fluid enclosure not found after rocket subtraction"
    if scraps:
        Delete.Execute(BodySelection.Create(scraps))

    # 5. Cut X >= 0 half-space to create X <= 0 symmetry domain
    cut_res = BlockBody.Create(
        Point.Create(0, Y_INLET_M + 1.0, -(R_ENC_M + 1.0)),
        Point.Create((R_ENC_M + 1.0), Y_OUTLET_M - 1.0, (R_ENC_M + 1.0)),
        ExtrudeType.ForceIndependent
    )
    half_cutter = cut_res.CreatedBodies[0]
    Combine.Intersect(BodySelection.Create(enclosure), BodySelection.Create(half_cutter), opts)

    fluid_half = None
    scraps = []
    for b in list(root.GetAllBodies()):
        bb = get_bb_mm(b)
        if bb[2] < Y_OUTLET_M * 0.9 and bb[3] > Y_INLET_M * 0.9 and bb[0] < -900.0 and bb[1] < 5.0:
            fluid_half = b
        else:
            scraps.append(b)
    assert fluid_half is not None, "Half-cylinder fluid body not found after symmetry split"
    if scraps:
        Delete.Execute(BodySelection.Create(scraps))

    fluid_half.SetName("enclosure")

    # 6. Classify every face into 11 mutually exclusive buckets (identical to prep_rocket_single.py)
    buckets = dict((k, []) for k in NS_ORDER)
    unassigned = []

    for f in fluid_half.Faces:
        geom = f.Shape.Geometry
        fbb = get_bb_mm(f)
        x0, x1, y0, y1, z0, z1 = fbb
        rmax = face_rmax_mm(f)

        if isinstance(geom, Plane) and y0 > (Y_INLET_M * 1000.0 - 10.0):
            buckets["inlet"].append(f)
        elif isinstance(geom, Plane) and y1 < (Y_OUTLET_M * 1000.0 + 10.0):
            buckets["outlet"].append(f)
        elif isinstance(geom, Cylinder) and (geom.Radius * 1000.0) > R_ENC_M * 1000.0 * 0.8:
            buckets["walls"].append(f)
        elif isinstance(geom, Plane) and abs(x0) < 5.0 and abs(x1) < 5.0 and abs(y1 - y0) > 5000.0:
            buckets["symmetry-plane"].append(f)
        elif y0 >= Y_NOSE_START_MM - 1.0:
            buckets["nosecone"].append(f)
        elif bb_inside(fbb, SHROUD_BB, tol=1.5) and not is_coaxial_body_cyl(f):
            buckets["shroud"].append(f)
        elif (not (is_coaxial_body_cyl(f) and (y0 < 385.0 or y1 > 425.0))) and (
            any(bb_inside(fbb, abb, tol=1.5) for abb in ab_bbs) or
            (y0 >= Y_BAY_START_MM - 1.5 and y1 <= Y_BAY_END_MM + 1.5)
        ):
            buckets["airbrakes"].append(f)
        elif y0 >= Y_BAY_START_MM - 2.0 and y1 <= Y_NOSE_START_MM + 5.0:
            buckets["ubt"].append(f)
        elif y1 <= Y_BAY_START_MM - 2.0 and rmax > R_BODY_MM + 1.2:
            buckets["fins"].append(f)
        elif (isinstance(geom, Plane) and y1 <= 1.0 and rmax < 23.0):
            buckets["base"].append(f)
        elif (y1 <= Y_BAY_START_MM + 2.0 or (is_coaxial_body_cyl(f) and y1 <= Y_BAY_START_MM + 2.0 and y0 > Y_BAY_END_MM - 10.0)) and rmax <= R_BODY_MM + 1.2:
            buckets["lbt"].append(f)
        else:
            unassigned.append((type(geom).__name__, fbb, rmax))

    if unassigned:
        raise Exception("%d unassigned faces: %s" % (len(unassigned), str(unassigned[0])))

    for k in NS_ORDER:
        if is_nocam and k == "shroud":
            continue
        assert len(buckets[k]) > 0, "Named Selection '%s' is empty" % k
        create_ns(buckets[k], k)

    # 7. Export PMDB
    out_pmdb = os.path.join(OUT_DIR, model_name + ".pmdb")
    if os.path.exists(out_pmdb):
        os.remove(out_pmdb)
    DocumentSave.Execute(out_pmdb, ExportOptions.Create())

    return dict((k, len(buckets[k])) for k in NS_ORDER)


# --- BATCH RUNNER ---
xt_files = sorted(
    [f for f in os.listdir(IN_DIR) if f.lower().endswith(".x_t")],
    key=sort_key
)
print("=== STARTING BATCH PREP: %d FILES ===" % len(xt_files))

t0_all = time.time()
passed = []
failed = []
log_lines = ["config,status," + ",".join(NS_ORDER) + ",elapsed_s,error"]

for idx, fname in enumerate(xt_files, 1):
    model_name = os.path.splitext(fname)[0]
    xt_path = os.path.join(IN_DIR, fname)
    out_pmdb = os.path.join(OUT_DIR, model_name + ".pmdb")

    if SKIP_EXISTING and os.path.exists(out_pmdb):
        print("[%2d/%d] SKIP  %s (exists)" % (idx, len(xt_files), model_name))
        continue

    t0 = time.time()
    try:
        counts = process_one(xt_path, model_name)
        dt = time.time() - t0
        passed.append(model_name)
        count_str = ",".join(str(counts[k]) for k in NS_ORDER)
        log_lines.append("%s,OK,%s,%.1f," % (model_name, count_str, dt))
        print("[%2d/%d] OK    %-12s (ab=%2d shroud=%2d base=%d lbt=%d) %.1fs" % (
            idx, len(xt_files), model_name,
            counts["airbrakes"], counts["shroud"], counts["base"], counts["lbt"], dt
        ))
    except Exception as e:
        dt = time.time() - t0
        err_msg = str(e).replace(",", ";").replace("\n", " ")
        failed.append((model_name, err_msg))
        zeros = ",".join(["0"] * len(NS_ORDER))
        log_lines.append("%s,FAIL,%s,%.1f,%s" % (model_name, zeros, dt, err_msg))
        print("[%2d/%d] FAIL  %-12s -> %s" % (idx, len(xt_files), model_name, err_msg))
        if idx == 1:
            print("Aborting early on file 1.")
            break

# File.ResetProject()

with open(LOG_CSV, "w") as fp:
    fp.write("\n".join(log_lines) + "\n")

total_dt = time.time() - t0_all
print("=== BATCH COMPLETE: %d PASSED, %d FAILED (%.1fs) ===" % (len(passed), len(failed), total_dt))
if failed:
    print("FAILED CONFIGS:")
    for name, msg in failed:
        print("  %s : %s" % (name, msg))
print("Log saved -> %s" % LOG_CSV)
