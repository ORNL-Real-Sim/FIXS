"""Vehicle previews: renders of a bundle's source model, in repaintable layers.

The manifest names the paint and plate materials, so a view is stored as layers - the car
with paint and plate in grey lighting, the paint mask, and the plate's coverage and texture
coordinates - and a new paint colour or plate text is a per-pixel blend, not a re-render.
The still (base.png, a 3/4 view) feeds the thumbnails; turntable/ holds TURN_FRAMES views
around the car at one scale. Renders live in ~/.fixs/vehicles/<id>/preview/, or ship in
the bundle's preview/ (prep_vehicle --pack makes it, for rig-only releases that carry no
source model). Renders stay where the mesh is: private bundle, private preview.

numpy + Pillow; pycollada for Collada sources, a small reader here for binary glTF.
"""
import json
import os
import struct

import numpy as np

VERSION = 3
SIZE = (960, 500)
TURN_SIZE = (720, 400)
TURN_FRAMES = 24
TURN_DIR = "turntable"
AZIMUTH, ELEVATION = -145.0, -62.0      # the still: from the front-left, above
SUPERSAMPLE = 2
PLATE_TEX_W = 1024
KIND_OPAQUE, KIND_PAINT, KIND_PLATE = 0, 1, 2


# ---------------------------------------------------------------- reading glTF

def _srgb(c):
    return [float(x) ** (1 / 2.2) for x in c[:3]] + [float(c[3]) if len(c) > 3 else 1.0]


def _mean_color(data):
    from PIL import Image
    import io
    try:
        im = Image.open(io.BytesIO(data)).convert("RGB").resize((16, 16))
        return [v / 255 for v in np.asarray(im).reshape(-1, 3).mean(0)] + [1.0]
    except Exception:
        return [0.8, 0.8, 0.8, 1.0]


def _quat_matrix(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def read_glb(path):
    """(chunks, materials) from a binary glTF, in Blender's axes (+Z up), as mesh.read_collada."""
    with open(path, "rb") as fh:
        blob = fh.read()
    if blob[:4] != b"glTF":
        raise ValueError(f"{path} is not a binary glTF")
    off, doc, binary = 12, None, b""
    while off < len(blob):
        length, kind = struct.unpack_from("<I4s", blob, off)
        data = blob[off + 8: off + 8 + length]
        if kind == b"JSON":
            doc = json.loads(data)
        elif kind == b"BIN\x00":
            binary = data
        off += 8 + length
    views = doc.get("bufferViews", [])
    ctype = {5126: np.float32, 5125: np.uint32, 5123: np.uint16, 5121: np.uint8}
    width = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4}

    def accessor(i):
        a = doc["accessors"][i]
        v = views[a["bufferView"]]
        dt, n = np.dtype(ctype[a["componentType"]]), width[a["type"]]
        start = v.get("byteOffset", 0) + a.get("byteOffset", 0)
        stride = v.get("byteStride") or dt.itemsize * n
        raw = np.frombuffer(binary, np.uint8, count=stride * (a["count"] - 1) + dt.itemsize * n, offset=start)
        rows = np.lib.stride_tricks.as_strided(raw, (a["count"], dt.itemsize * n), (stride, 1))
        return np.ascontiguousarray(rows).view(dt).reshape(a["count"], n)

    materials = {}
    for i, m in enumerate(doc.get("materials", [])):
        pbr = m.get("pbrMetallicRoughness", {})
        color = _srgb(pbr.get("baseColorFactor", [0.8, 0.8, 0.8, 1.0]))
        tex = pbr.get("baseColorTexture")
        if tex is not None:
            img = doc["images"][doc["textures"][tex["index"]]["source"]]
            if "bufferView" in img:
                v = views[img["bufferView"]]
                o = v.get("byteOffset", 0)
                color = _mean_color(binary[o:o + v["byteLength"]])
        materials[i] = {"name": m.get("name") or f"material_{i}", "color": color, "texture": None,
                        "double_sided": bool(m.get("doubleSided"))}

    chunks = []
    nodes = doc.get("nodes", [])

    def walk(i, M, path):
        n = nodes[i]
        if "matrix" in n:
            L = np.array(n["matrix"], float).reshape(4, 4).T
        else:
            L = np.eye(4)
            L[:3, :3] = _quat_matrix(n.get("rotation", [0, 0, 0, 1])) * np.array(n.get("scale", [1, 1, 1]))
            L[:3, 3] = n.get("translation", [0, 0, 0])
        W = M @ L
        name = n.get("name", f"node_{i}")
        if "mesh" in n:
            for prim in doc["meshes"][n["mesh"]]["primitives"]:
                if prim.get("mode", 4) != 4:
                    continue
                pos = accessor(prim["attributes"]["POSITION"]).astype(float)
                idx = (accessor(prim["indices"]).reshape(-1) if "indices" in prim
                       else np.arange(len(pos)))
                tri = pos[idx.reshape(-1, 3)] @ W[:3, :3].T + W[:3, 3]
                if "TEXCOORD_0" in prim["attributes"]:
                    uv = accessor(prim["attributes"]["TEXCOORD_0"]).astype(float)[idx.reshape(-1, 3)]
                    uv[..., 1] = 1 - uv[..., 1]         # glTF v runs down; Collada's (and ours) up
                else:
                    uv = np.zeros(tri.shape[:2] + (2,))
                if np.linalg.det(W[:3, :3]) < 0:
                    tri, uv = tri[:, ::-1], uv[:, ::-1]
                tri = tri[..., [0, 2, 1]] * np.array([1, -1, 1])   # glTF +Y up -> Blender +Z up
                chunks.append({"group": path[0] if path else name, "path": path + [name],
                               "material": prim.get("material", -1), "P": tri,
                               "N": np.zeros_like(tri), "UV": uv})
        for c in n.get("children", []):
            walk(c, W, path + [name])

    scene = doc.get("scenes", [{}])[doc.get("scene", 0)]
    for r in scene.get("nodes", range(len(nodes))):
        walk(r, np.eye(4), [])
    materials.setdefault(-1, {"name": "default", "color": [0.8, 0.8, 0.8, 1.0], "texture": None})
    return chunks, materials


# ---------------------------------------------------------------- scene

def preview_dir(bp_id):
    from . import catalog
    return os.path.join(catalog.vehicle_dir(bp_id), "preview")


def _stamp(v):
    src = v.get("model_file") or ""
    return {"version": VERSION, "source": os.path.normpath(src),
            "mtime": os.path.getmtime(src) if os.path.isfile(src) else None}


def _read_meta(path):
    try:
        with open(path, "r", encoding="utf-8") as fh:
            return json.load(fh)
    except (OSError, ValueError):
        return None


def _current(meta, v, oldest=VERSION):
    if not meta or not oldest <= meta.get("version", 0) <= VERSION:
        return False
    return all(meta.get(k) == val for k, val in _stamp(v).items() if k != "version")


def cached(v):
    """A usable preview dir for vehicle summary `v`: a local render of its model, else the one
    its bundle ships, else None. A still from before plate layers still counts."""
    d = preview_dir(v["id"])
    if _current(_read_meta(os.path.join(d, "meta.json")), v, oldest=2):
        return d
    shipped = os.path.join(v.get("bundle") or "", "preview")
    return shipped if os.path.isfile(os.path.join(shipped, "base.png")) else None


def turntable(v):
    """(preview dir, rendered frame indices, frame count) of `v`'s turntable, or None."""
    d = preview_dir(v["id"])
    meta = _read_meta(os.path.join(d, TURN_DIR, "meta.json"))
    if _current(meta, v) and meta.get("done"):
        return d, sorted(meta["done"]), meta["frames"]
    shipped = os.path.join(v.get("bundle") or "", "preview")
    meta = _read_meta(os.path.join(shipped, TURN_DIR, "meta.json"))
    if meta and meta.get("done") and len(meta["done"]) == meta.get("frames"):
        return shipped, sorted(meta["done"]), meta["frames"]
    return None


def needs_render(v):
    """Whether `v`'s local still is out of date or its turntable is incomplete."""
    if not _current(_read_meta(os.path.join(preview_dir(v["id"]), "meta.json")), v):
        return True
    t = turntable(v)
    return not t or t[0] != preview_dir(v["id"]) or len(t[1]) < t[2]


def can_render(v):
    return bool(v.get("model_file")) and os.path.isfile(v["model_file"]) and \
        v.get("model_format") in ("collada", "gltf")


def _texture_color(model_file, tex):
    if not tex:
        return None
    if "spec" in os.path.splitext(tex)[0].lower():
        return [0.11, 0.11, 0.12, 1.0]        # a specular map, not a colour: read as dark trim
    for root in (os.path.dirname(model_file), os.path.join(os.path.dirname(model_file), "model")):
        p = os.path.join(root, tex)
        if os.path.isfile(p):
            with open(p, "rb") as fh:
                return _mean_color(fh.read())
    return None


def _shade(C):
    return np.clip(C ** 0.8, 0, 1)


def plate_texture_file(v):
    """The bundle's licence plate image named in materials.plate.texture, or None."""
    tex = ((v.get("materials") or {}).get("plate") or {}).get("texture")
    p = os.path.join(v.get("bundle") or "", tex) if tex else ""
    return p if tex and os.path.isfile(p) else None


def load_scene(v):
    """The triangles of `v`'s source model in the vehicle frame, with what each is drawn as."""
    from . import mesh
    src = v.get("model_file")
    if not src or not os.path.isfile(src):
        raise FileNotFoundError(f"{v['id']}: no model file in its bundle")
    fmt = v.get("model_format")
    chunks, mats = (mesh.read_collada(src) if fmt == "collada" else read_glb(src))
    chunks = mesh.to_vehicle_frame(chunks, float(v.get("model_scale") or 1.0),
                                   v.get("model_forward") or "+x", v.get("model_up") or "+z")
    cfg = v.get("materials") or {}
    plate_cfg = cfg.get("plate") or {}
    plate_tex = plate_texture_file(v)
    twins = bool(v.get("model_dedupe"))
    P, C, K, UV, cull = [], [], [], [], []
    for ch in chunks:
        m = mats.get(ch["material"]) or {"name": str(ch["material"]), "color": [0.8] * 3 + [1.0]}
        name, role = m["name"], mesh.role_of(m["name"], cfg)
        rgb = np.array(m["color"][:3], float)
        tex = _texture_color(src, m.get("texture"))
        if tex is not None:
            rgb = np.array(tex[:3])
        look = mesh.look_for(name, cfg)
        if look.get("color"):                 # wheel_slots colours only the wheel part: not applied
            rgb = np.array(look["color"][:3]) / 255
        if role == "glass":
            rgb = np.array([0.07, 0.08, 0.10])
        elif role == "light_glass":
            rgb = np.array([0.55, 0.56, 0.58])
        p = ch["P"]
        kind = KIND_PAINT if role == "paint" else KIND_OPAQUE
        if role == "plate" and plate_tex:
            kind = KIND_PLATE
            if plate_cfg.get("size_m"):
                p = mesh.fit_plates(p, plate_cfg["size_m"])
        uv = ch.get("UV")
        P.append(p)
        C.append(np.tile(rgb, (len(p), 1)))
        K.append(np.full(len(p), kind, np.uint8))
        UV.append(uv if uv is not None and kind == KIND_PLATE else np.zeros(p.shape[:2] + (2,)))
        # SketchUp twins put a back face behind every face; glTF says when a face is one-sided
        one_sided = twins if fmt == "collada" else not m.get("double_sided", False)
        cull.append(np.full(len(p), one_sided))
    return {"id": v["id"], "P": np.concatenate(P), "C": np.concatenate(C), "kind": np.concatenate(K),
            "UV": np.concatenate(UV), "cull": np.concatenate(cull), "plate_texture": plate_tex}


# ---------------------------------------------------------------- rendering

def _view(az):
    """Rotation into view space for azimuth `az` (deg) at ELEVATION; the eye looks down -Z."""
    a, e = np.radians(az), np.radians(ELEVATION)
    Rz = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
    Rx = np.array([[1, 0, 0], [0, np.cos(e), -np.sin(e)], [0, np.sin(e), np.cos(e)]])
    return Rx @ Rz


def azimuths(frames=TURN_FRAMES):
    return [AZIMUTH + 360.0 * k / frames for k in range(frames)]


def turntable_fit(scene, frames=TURN_FRAMES):
    """One scale and centre for every turntable frame, so the car does not zoom as it turns."""
    pts = scene["P"][:, 0]
    W, H = TURN_SIZE[0] * SUPERSAMPLE, TURN_SIZE[1] * SUPERSAMPLE
    xmax, ylo, yhi = 0.0, np.inf, -np.inf
    for az in azimuths(frames):
        q = pts @ _view(az)[:2].T
        xmax = max(xmax, np.abs(q[:, 0]).max())      # the turning axis projects to x = 0
        ylo, yhi = min(ylo, q[:, 1].min()), max(yhi, q[:, 1].max())
    return {"scale": min(W * 0.94 / (2 * xmax), H * 0.94 / (yhi - ylo)), "cx": 0.0, "cy": (ylo + yhi) / 2}


def _bary(ax, ay, x, y):
    """Barycentric weights (m, 3) of points (x, y) in screen triangles ax, ay (m, 3)."""
    d = (ay[:, 1] - ay[:, 2]) * (ax[:, 0] - ax[:, 2]) + (ax[:, 2] - ax[:, 1]) * (ay[:, 0] - ay[:, 2])
    d = np.where(np.abs(d) < 1e-12, 1e-12, d)
    w0 = ((ay[:, 1] - ay[:, 2]) * (x - ax[:, 2]) + (ax[:, 2] - ax[:, 1]) * (y - ay[:, 2])) / d
    w1 = ((ay[:, 2] - ay[:, 0]) * (x - ax[:, 2]) + (ax[:, 0] - ax[:, 2]) * (y - ay[:, 2])) / d
    w = np.clip(np.stack([w0, w1, 1 - w0 - w1], 1), 0, 1)
    return w / (w.sum(1, keepdims=True) + 1e-12)


def _draw_ids(idx, sx, sy, depth, W, H, ox=0, oy=0):
    """Faces `idx` drawn back to front into a W x H id buffer whose corner is screen (ox, oy);
    each pixel holds its face index, -1 where empty."""
    from PIL import Image, ImageDraw
    idx = idx[np.argsort(depth[idx], kind="stable")]
    ids = Image.new("I", (max(1, W), max(1, H)), 0)
    draw = ImageDraw.Draw(ids)
    core = getattr(getattr(draw, "draw", None), "draw_polygon", None)
    if core is not None:                             # Pillow's C call, skipping the per-call checks
        fill = lambda tri, i: core(tri, i, 1)       # noqa: E731
    else:
        fill = lambda tri, i: draw.polygon(tri, fill=i)   # noqa: E731
    for i, tri in zip((idx + 1).tolist(), np.stack([sx[idx] - ox, sy[idx] - oy], -1).reshape(-1, 6).tolist()):
        fill(tri, i)
    return np.asarray(ids).astype(np.int64) - 1


def _raster(scene, az, size, fit=None):
    """(base RGBA, paint mask L, plate layer or None) of `scene` seen from azimuth `az`.

    Faces are drawn back to front into an id buffer; colours, the paint mask and the
    plate's texture coordinates are then looked up per pixel. The plate sits millimetres
    off big body faces that sorting by depth would draw over it, so it gets its own pass
    and a per-pixel depth test instead."""
    from PIL import Image
    Q = scene["P"] @ _view(az).T
    n = np.cross(Q[:, 1] - Q[:, 0], Q[:, 2] - Q[:, 0])
    kind = scene["kind"]
    is_plate = kind == KIND_PLATE
    out_x = np.sign(scene["P"][:, :, 0].mean(1)) * np.sign(np.cross(
        scene["P"][:, 1] - scene["P"][:, 0], scene["P"][:, 2] - scene["P"][:, 0])[:, 0])
    keep = ~is_plate & (~scene["cull"] | (n[:, 2] > 0))
    if keep.sum() < 0.25 * (~is_plate).sum():        # winding not to be trusted: draw both sides
        keep = ~is_plate
    plates = is_plate & (n[:, 2] * out_x > 0)       # a plate shows only its outward face
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    light = np.array([0.35, 0.55, 0.75]) / np.linalg.norm([0.35, 0.55, 0.75])
    lum = 0.62 + 0.6 * np.abs(n @ light)

    W, H = size[0] * SUPERSAMPLE, size[1] * SUPERSAMPLE
    xy = Q[:, :, :2]
    if fit is None:
        lo, hi = xy[keep].reshape(-1, 2).min(0), xy[keep].reshape(-1, 2).max(0)
        s = min((W * 0.94) / (hi[0] - lo[0]), (H * 0.94) / (hi[1] - lo[1]))
        cx, cy = (lo + hi) / 2
    else:
        s, cx, cy = fit["scale"] * size[0] / TURN_SIZE[0], fit["cx"], fit["cy"]
    sx = (xy[..., 0] - cx) * s + W / 2
    sy = H / 2 - (xy[..., 1] - cy) * s
    depth = Q[:, :, 2].mean(axis=1)

    fid = _draw_ids(np.flatnonzero(keep), sx, sy, depth, W, H)
    plate_uv = None
    if plates.any():
        pi = np.flatnonzero(plates)
        ox, oy = int(max(0, sx[pi].min() - 2)), int(max(0, sy[pi].min() - 2))
        pid = _draw_ids(pi, sx, sy, depth, int(min(W, sx[pi].max() + 3)) - ox,
                        int(min(H, sy[pi].max() + 3)) - oy, ox, oy)
        yy, xx = np.nonzero(pid >= 0)
        fp = pid[yy, xx]
        yy, xx = yy + oy, xx + ox
        fb = fid[yy, xx]
        zp = (_bary(sx[fp], sy[fp], xx, yy) * Q[fp, :, 2]).sum(1)
        g = np.maximum(fb, 0)
        zb = np.where(fb >= 0, (_bary(sx[g], sy[g], xx, yy) * Q[g, :, 2]).sum(1), -np.inf)
        front = zp >= zb - 0.01
        yy, xx, fp = yy[front], xx[front], fp[front]
        fid[yy, xx] = fp
        plate_uv = (yy, xx, (_bary(sx[fp], sy[fp], xx, yy)[:, :, None] * scene["UV"][fp]).sum(1))
    hit = fid >= 0
    f = np.where(hit, fid, 0)

    col = np.clip(_shade(scene["C"]) * lum[:, None] + 0.04, 0, 1)
    flat = kind != KIND_OPAQUE                       # paint and plate are stored as grey lighting
    col[flat] = np.clip(lum[flat] / 1.22, 0, 1)[:, None]
    rgba = np.zeros((H, W, 4), np.uint8)
    rgba[..., :3] = (col[f] * 255).astype(np.uint8)
    rgba[..., 3] = hit * 255
    rgba[~hit, :3] = 0
    base = Image.fromarray(rgba, "RGBA").resize(size, Image.LANCZOS)
    paint = (hit & (kind[f] == KIND_PAINT)).astype(np.uint8) * 255
    mask = Image.fromarray(paint, "L").resize(size, Image.LANCZOS)

    plate = None
    if plate_uv is not None and len(plate_uv[0]):
        yy, xx, uv = plate_uv
        on = np.zeros((H, W), bool)
        U, V = np.zeros((H, W)), np.zeros((H, W))
        on[yy, xx], U[yy, xx], V[yy, xx] = True, uv[:, 0], uv[:, 1]
        k = SUPERSAMPLE
        hits = on.reshape(size[1], k, size[0], k).sum((1, 3))
        u = U.reshape(size[1], k, size[0], k).sum((1, 3)) / np.maximum(hits, 1)
        v = V.reshape(size[1], k, size[0], k).sum((1, 3)) / np.maximum(hits, 1)
        r, c = np.nonzero(hits)
        r0, r1, c0, c1 = r.min(), r.max() + 1, c.min(), c.max() + 1
        plate = {"origin": np.array([r0, c0]), "u": u[r0:r1, c0:c1].astype(np.float32),
                 "v": v[r0:r1, c0:c1].astype(np.float32),
                 "cov": (hits[r0:r1, c0:c1] * 255 / (k * k)).round().astype(np.uint8)}
    return base, mask, plate


def _layer_paths(d, frame):
    """(base, paint mask, plate layer) file paths of the still (frame None) or a turntable frame."""
    if frame is None:
        return os.path.join(d, "base.png"), os.path.join(d, "paint_mask.png"), os.path.join(d, "plate.npz")
    stem = os.path.join(d, TURN_DIR, f"f{int(frame):02d}")
    return stem + ".png", stem + "_paint.png", stem + "_plate.npz"


def _save_layers(d, frame, base, mask, plate):
    pb, pm, pp = _layer_paths(d, frame)
    base.save(pb)
    mask.save(pm)
    if plate is not None:
        np.savez_compressed(pp, **plate)
    elif os.path.isfile(pp):
        os.remove(pp)


def _save_plate_texture(scene, d):
    from PIL import Image
    p = os.path.join(d, "plate.png")
    if not scene["plate_texture"]:
        if os.path.isfile(p):
            os.remove(p)
        return
    im = Image.open(scene["plate_texture"]).convert("RGB")
    if im.width > PLATE_TEX_W:
        im = im.resize((PLATE_TEX_W, round(im.height * PLATE_TEX_W / im.width)), Image.LANCZOS)
    im.save(p)


def render(v, log=None, out_dir=None, scene=None):
    """Render the still of vehicle summary `v` (from --list vehicles) into its preview dir;
    returns the dir."""
    scene = scene or load_scene(v)
    base, mask, plate = _raster(scene, AZIMUTH, SIZE)
    d = out_dir or preview_dir(v["id"])
    os.makedirs(d, exist_ok=True)
    _save_layers(d, None, base, mask, plate)
    _save_plate_texture(scene, d)
    with open(os.path.join(d, "meta.json"), "w", encoding="utf-8") as fh:
        json.dump(dict(_stamp(v), faces=int(len(scene["P"])),
                       paint_faces=int((scene["kind"] == KIND_PAINT).sum()),
                       plate=bool(scene["plate_texture"])), fh)
    if log:
        log(f"preview of {v['id']}: {len(scene['P'])} faces")
    return d


def frame_order(frames):
    """Frame 0 first, then outward both ways, so the views beside the first come soonest."""
    out = [0]
    for k in range(1, frames // 2 + 1):
        out += [k, frames - k] if k != frames - k else [k]
    return out


def render_turntable(v, log=None, out_dir=None, scene=None, progress=None, frames=TURN_FRAMES):
    """Render the missing turntable frames of `v`, front first; returns the preview dir.

    progress(done, total) is called after each frame. Frames already on disk are kept, so
    an interrupted render resumes."""
    d = out_dir or preview_dir(v["id"])
    td = os.path.join(d, TURN_DIR)
    os.makedirs(td, exist_ok=True)
    meta = _read_meta(os.path.join(td, "meta.json"))
    if not (_current(meta, v) and meta.get("frames") == frames and meta.get("size") == list(TURN_SIZE)):
        meta = dict(_stamp(v), frames=frames, size=list(TURN_SIZE), done=[])
    todo = [k for k in frame_order(frames) if k not in meta["done"]]
    if not todo:
        return d
    scene = scene or load_scene(v)
    if scene["plate_texture"] and not os.path.isfile(os.path.join(d, "plate.png")):
        _save_plate_texture(scene, d)
    fit = turntable_fit(scene, frames)
    az = azimuths(frames)
    for k in todo:
        _save_layers(d, k, *_raster(scene, az[k], TURN_SIZE, fit))
        meta["done"].append(k)
        tmp = os.path.join(td, "meta.json.tmp")
        with open(tmp, "w", encoding="utf-8") as fh:
            json.dump(meta, fh)
        os.replace(tmp, os.path.join(td, "meta.json"))
        if progress:
            progress(len(meta["done"]), frames)
    if log:
        log(f"turntable of {v['id']}: {frames} views")
    return d


def render_all(v, log=None, progress=None):
    """The still (unless current) and the missing turntable frames, reading the model once."""
    d = preview_dir(v["id"])
    scene = None
    if not _current(_read_meta(os.path.join(d, "meta.json")), v):
        scene = load_scene(v)
        render(v, log, scene=scene)
        if progress:
            progress(0, TURN_FRAMES)
    t = turntable(v)
    if t and t[0] == d and len(t[1]) == t[2]:
        return d
    return render_turntable(v, log, scene=scene, progress=progress)


# ---------------------------------------------------------------- licence plate

PLATE_CHARS = 8
PLATE_SIZE = (1024, 512)
DEFAULT_PLATE_TEXT = "FIXS 01"

# Plate looks: "generic" is drawn here; each state is a real plate from the vehicle library
# (plates/plates.json, fetched into catalog.plates_dir()) with the user's text lettered on.
PLATE_STYLES = {"generic": {"name": "Plain"}, "IL": {"name": "Illinois"}, "TN": {"name": "Tennessee"},
                "CA": {"name": "California"}, "VA": {"name": "Virginia"}, "GA": {"name": "Georgia"},
                "AZ": {"name": "Arizona"}}
_PLAIN = {"bg": (246, 246, 243), "ink": (22, 22, 26), "edge": (40, 40, 44)}


def plate_templates(folder=None):
    """{style: entry} of the state plates on this machine (entry["path"] is the image)."""
    if folder is None:
        from . import catalog
        folder = catalog.plates_dir()
    try:
        with open(os.path.join(folder, "plates.json"), encoding="utf-8") as fh:
            doc = json.load(fh)
    except (OSError, ValueError):
        return {}
    out = {}
    for key, e in ((doc or {}).get("plates") or {}).items():
        path = os.path.join(folder, str((e or {}).get("file") or ""))
        if key in PLATE_STYLES and key != "generic" and os.path.isfile(path) and len(e.get("box") or ()) == 4:
            out[key] = dict(e, path=path)
    return out


def available_styles(folder=None):
    """Style keys that can be drawn here: Plain, then the state plates that are on this machine."""
    have = plate_templates(folder)
    return ["generic"] + [k for k in PLATE_STYLES if k in have]


def clean_plate_text(text):
    """Plate characters as stamped: capitals, digits, single spaces and dashes, at most 8."""
    s = "".join(ch for ch in str(text or "").upper() if ch.isascii() and (ch.isalnum() or ch in " -"))
    return " ".join(s.split())[:PLATE_CHARS].strip() or None


def plate_spec(plate):
    """(text or None, style key or None) of a plate choice: None, a text, or {"text", "style"}.
    A None style is the car's own plate design."""
    if isinstance(plate, dict):
        style = plate.get("style")
        return clean_plate_text(plate.get("text")), style if style in PLATE_STYLES else None
    return clean_plate_text(plate), None


def _font(kind, size):
    from PIL import ImageFont
    fonts = os.path.join(os.environ.get("WINDIR", r"C:\Windows"), "Fonts")
    choices = {"plate": (("bahnschrift.ttf", b"Bold Condensed"), ("arialbd.ttf", None)),
               "stamped": (("bahnschrift.ttf", b"SemiBold Condensed"), ("arialbd.ttf", None)),
               "sans": (("bahnschrift.ttf", b"SemiBold"), ("arialbd.ttf", None)),
               "serif": (("georgia.ttf", None), ("times.ttf", None)),
               "script": (("segoesc.ttf", None), ("BRUSHSCI.TTF", None), ("georgiai.ttf", None))}[kind]
    for name, var in choices + (("DejaVuSans-Bold.ttf", None),):
        for path in (os.path.join(fonts, name), name):
            try:
                f = ImageFont.truetype(path, size)
            except OSError:
                continue
            if var:
                try:
                    f.set_variation_by_name(var)
                except (OSError, ValueError, AttributeError):
                    pass
            return f
    return ImageFont.load_default(size)


def _letter(out, box, text, ink, kind="plate", fill=0.86, condense=0.6):
    """Draw `text` into `out` (H, W, 3 uint8) centred in box (x0, y0, x1, y1), as tall as
    `fill` of the box, condensed down to `condense` and then shrunk if it is too wide."""
    from PIL import Image, ImageDraw
    x0, y0, x1, y1 = box
    bw, bh = x1 - x0, y1 - y0
    font = _font(kind, max(12, int(bh * 1.4)))
    left, top, right, bottom = font.getbbox(text)
    glyphs = Image.new("L", (right - left + 8, bottom - top + 8), 0)
    ImageDraw.Draw(glyphs).text((4 - left, 4 - top), text, font=font, fill=255)
    glyphs = glyphs.crop(glyphs.getbbox() or (0, 0, 1, 1))
    th, room = bh * fill, bw * 0.96
    tw = glyphs.width * th / glyphs.height
    if tw > room:
        tw *= max(condense, room / tw)
        if tw > room:
            th, tw = th * room / tw, room
    glyphs = glyphs.resize((max(1, round(tw)), max(1, round(th))), Image.LANCZOS)
    gx, gy = x0 + (bw - glyphs.width) // 2, y0 + (bh - glyphs.height) // 2
    a = np.asarray(glyphs, float)[..., None] / 255
    region = out[gy:gy + glyphs.height, gx:gx + glyphs.width].astype(float)
    out[gy:gy + glyphs.height, gx:gx + glyphs.width] = (region * (1 - a) + np.asarray(ink) * a).astype(np.uint8)


def _plain_plate(text):
    from PIL import Image, ImageDraw
    W, H = PLATE_SIZE
    im = Image.new("RGB", (W, H), _PLAIN["bg"])
    e = max(2, H // 60)
    ImageDraw.Draw(im).rounded_rectangle((e, e, W - 1 - e, H - 1 - e), radius=H // 12,
                                         outline=_PLAIN["edge"], width=e)
    out = np.asarray(im).copy()
    _letter(out, (int(0.06 * W), int(0.22 * H), int(0.94 * W), int(0.78 * H)),
            clean_plate_text(text) or DEFAULT_PLATE_TEXT, _PLAIN["ink"])
    return out


_TEMPLATES = {}


def _template_image(path):
    from PIL import Image
    key = (path, os.path.getmtime(path))
    if key not in _TEMPLATES:
        _TEMPLATES.clear()
        im = Image.open(path).convert("RGB")
        if im.width != PLATE_SIZE[0]:
            im = im.resize((PLATE_SIZE[0], round(im.height * PLATE_SIZE[0] / im.width)), Image.LANCZOS)
        _TEMPLATES[key] = np.asarray(im)
    return _TEMPLATES[key]


def template_plate(entry, text):
    """The state plate `entry` (from plate_templates) reading `text`, as (H, W, 3) uint8."""
    out = np.array(_template_image(entry["path"]))
    H, W = out.shape[:2]
    x0, y0, x1, y1 = (int(round(v * s)) for v, s in zip(entry["box"], (W, H, W, H)))
    ink = tuple(int(c) for c in entry.get("ink") or (20, 20, 20))
    text = clean_plate_text(text) or DEFAULT_PLATE_TEXT
    parts = [(x0, x1, text)]
    gap = entry.get("gap")
    if gap and " " in text:                      # e.g. Tennessee: letters | tri-star | digits
        left, right = text.split(" ", 1)
        g0, g1 = int(gap[0] * W), int(gap[1] * W)
        parts = [(x0, g0, left), (g1, x1, right)]
    elif gap:
        g0, g1 = int(gap[0] * W), int(gap[1] * W)
        parts = [(x0, g0, text)] if g0 - x0 >= x1 - g1 else [(g1, x1, text)]
    for a, b, t in parts:
        if entry.get("emboss"):                  # raised characters: a soft shadow below-right
            shade = tuple(int(c * 0.45) for c in ink)
            d = max(2, (y1 - y0) // 45)
            tmp = out.copy()
            _letter(tmp, (a + d, y0 + d, b + d, y1 + d), t, shade, "stamped", fill=1.0)
            out = (out * 0.55 + tmp * 0.45).astype(np.uint8)
        _letter(out, (a, y0, b, y1), t, ink, "stamped", fill=1.0)
    return out


def styled_plate(style, text=None, folder=None):
    """A plate in look `style` (a PLATE_STYLES key) reading `text`, as (H, W, 3) uint8. A state
    whose background is not on this machine falls back to Plain."""
    entry = plate_templates(folder).get(style) if style != "generic" else None
    return template_plate(entry, text) if entry else _plain_plate(text)


def _text_layout(tex):
    """(ink colour, (x0, y0, x1, y1) box of the plate's main characters) of a plate image.

    The characters are the non-background colour that fills most of the plate's middle band
    near its centre; the box is the run of rows that colour fills around its densest row."""
    a = tex.astype(np.int32)
    H, W = a.shape[:2]
    r0, r1, c0, c1 = int(0.24 * H), int(0.80 * H), int(0.04 * W), int(0.96 * W)
    reg = a[r0:r1, c0:c1]
    flat = reg.reshape(-1, 3)
    keys = (flat // 32) @ np.array([64, 8, 1])
    counts = np.bincount(keys, minlength=512)
    bg = flat[keys == counts.argmax()].mean(0)
    xs = (np.arange(flat.shape[0]) % reg.shape[1]) / reg.shape[1]
    best, ink = 0.0, None
    for k in np.argsort(counts)[::-1][:10]:
        if counts[k] < 0.01 * len(keys):
            break
        sel = keys == k
        col = flat[sel].mean(0)
        if np.abs(col - bg).sum() < 150:
            continue
        score = counts[k] * max(0.0, 1 - 2.5 * abs(xs[sel].mean() - 0.5))
        if score > best:
            best, ink = score, col
    if ink is None:
        ink = np.array([20, 20, 20]) if bg.mean() > 128 else np.array([240, 240, 240])
        return ink, (int(0.08 * W), int(0.3 * H), int(0.92 * W), int(0.74 * H))
    near = np.abs(reg - ink).sum(-1) < 120
    prof = near.sum(1)
    rows = prof > 0.02 * reg.shape[1]
    win = max(1, int(0.15 * H))                      # a band of letters, not one long rule line
    top = bottom = int(np.argmax(np.convolve(prof, np.ones(win), "same")))
    gap = max(2, int(0.03 * H))
    while top > 0 and rows[max(0, top - gap):top].any():
        top -= 1
    while bottom < len(rows) - 1 and rows[bottom + 1:bottom + 1 + gap].any():
        bottom += 1
    cols = np.flatnonzero(near[top:bottom + 1].any(0))
    pad = int(0.02 * H)
    return ink, (c0 + cols.min() - pad, r0 + top - pad, c0 + cols.max() + 1 + pad, r0 + bottom + 1 + pad)


def custom_plate(tex, text):
    """The car's own plate image `tex` (H, W, 3 uint8) with its main characters replaced by `text`."""
    text = clean_plate_text(text)
    out = np.array(tex[..., :3], np.uint8)
    if not text:
        return out
    ink, (x0, y0, x1, y1) = _text_layout(out)
    H, W = out.shape[:2]
    x0, y0, x1, y1 = max(0, x0), max(0, y0), min(W, x1), min(H, y1)
    box = out[y0:y1, x0:x1].astype(np.int32)
    letters = np.abs(box - ink).sum(-1) < 200
    for r in range(box.shape[0]):                    # each row filled with its own background
        rest = box[r][~letters[r]]
        box[r] = np.median(rest, 0) if len(rest) else box[r].mean(0)
    out[y0:y1, x0:x1] = box.astype(np.uint8)
    _letter(out, (x0, y0, x1, y1), text, ink)
    return out


def plate_texture(plate, own=None):
    """The plate image (H, W, 3 uint8) for choice `plate` (see plate_spec), lettered on `own` (the
    car's plate image, an array or a file) when it keeps the car's design; None when it asks for
    no change. Without `own`, new letters go on the plain style."""
    text, style = plate_spec(plate)
    if style:
        return styled_plate(style, text)
    if not text:
        return None
    if own is None:
        return styled_plate("generic", text)
    if not isinstance(own, np.ndarray):
        from PIL import Image
        own = np.asarray(Image.open(own).convert("RGB"))
    return custom_plate(own, text)


_PLATES = {}


def plate_image(d, plate=None):
    """The plate image for choice `plate` (see plate_spec) on the car whose preview dir is `d`,
    as (H, W, 3) uint8; None if the car has no plate."""
    from PIL import Image
    p = os.path.join(d, "plate.png")
    if not os.path.isfile(p):
        return None
    text, style = plate_spec(plate)
    key = (p, os.path.getmtime(p), text, style)
    if key not in _PLATES:
        if len(_PLATES) > 24:
            _PLATES.clear()
        tex = None if style else np.asarray(Image.open(p).convert("RGB"))
        img = plate_texture(plate, tex)
        _PLATES[key] = tex if img is None else img
    return _PLATES[key]


# ---------------------------------------------------------------- composing

_LAYERS = {}


def _layers(d, frame):
    from PIL import Image
    pb, pm, pp = _layer_paths(d, frame)
    key = (pb, os.path.getmtime(pb))
    if key not in _LAYERS:
        if len(_LAYERS) > 2 * TURN_FRAMES + 8:
            _LAYERS.pop(next(iter(_LAYERS)))
        base = np.asarray(Image.open(pb).convert("RGBA"))
        mask = np.asarray(Image.open(pm)) if os.path.isfile(pm) else None
        pl = None
        if os.path.isfile(pp):
            with np.load(pp) as z:
                pl = {k: z[k] for k in z.files}
        _LAYERS[key] = (base, mask, pl)
    return _LAYERS[key]


def _sample(tex, u, v, width):
    """Bilinear lookup of plate image `tex` at (u, v), v up, after scaling it to `width` px."""
    from PIL import Image
    h = max(2, round(tex.shape[0] * width / tex.shape[1]))
    t = np.asarray(Image.fromarray(tex).resize((max(2, width), h), Image.LANCZOS), float) / 255
    x = np.clip(u, 0, 1) * (t.shape[1] - 1)
    y = np.clip(1 - v, 0, 1) * (t.shape[0] - 1)
    x0, y0 = np.floor(x).astype(int), np.floor(y).astype(int)
    x1, y1 = np.minimum(x0 + 1, t.shape[1] - 1), np.minimum(y0 + 1, t.shape[0] - 1)
    fx, fy = (x - x0)[..., None], (y - y0)[..., None]
    return ((t[y0, x0] * (1 - fx) + t[y0, x1] * fx) * (1 - fy)
            + (t[y1, x0] * (1 - fx) + t[y1, x1] * fx) * fy)


def compose(d, rgb=None, plate=None, frame=None):
    """A cached view in `d` as RGBA uint8 - the still, or turntable frame `frame` - with the
    paint recoloured to `rgb` (0-255) and the plate as chosen by `plate` (see plate_spec)."""
    base, mask, pl = _layers(d, frame)
    tex = plate_image(d, plate) if pl is not None else None
    if rgb is None and tex is None:
        return base.copy()
    out = base.astype(float) / 255
    if rgb is not None and mask is not None:
        m = mask.astype(float)[..., None] / 255
        paint = np.clip(_shade(np.array(rgb[:3], float) / 255) * (out[..., :3] * 1.22) + 0.04, 0, 1)
        out[..., :3] = out[..., :3] * (1 - m) + paint * m
    if tex is not None:
        (r0, c0), u, v, cov = pl["origin"], pl["u"], pl["v"], pl["cov"]
        h, w = u.shape
        lit = base[r0:r0 + h, c0:c0 + w, :3].astype(float) / 255 * 1.22
        width = int(np.clip(2 * np.sqrt(2 * cov.sum() / 255), 8, tex.shape[1]))   # ~2x on-screen width
        col = np.clip(_shade(_sample(tex, u, v, width)) * lit + 0.04, 0, 1)
        c = cov.astype(float)[..., None] / 255
        out[r0:r0 + h, c0:c0 + w, :3] = out[r0:r0 + h, c0:c0 + w, :3] * (1 - c) + col * c
    return (out * 255).astype(np.uint8)
