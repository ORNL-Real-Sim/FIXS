"""Vehicle previews: a 3/4 render of a bundle's source model, in repaintable layers.

The manifest names the paint material, so a render is stored as two images - the car
with its paint in grey, and the paint mask - and a new paint colour is a per-pixel
blend, not a re-render. A render lives in ~/.fixs/vehicles/<id>/preview/, or ships in
the bundle's preview/ (prep_vehicle --pack makes it, for rig-only releases that carry
no source model). Renders stay where the mesh is: private bundle, private preview.

numpy + Pillow; pycollada for Collada sources, a small reader here for binary glTF.
"""
import json
import os
import struct

import numpy as np

VERSION = 2
SIZE = (960, 500)
SUPERSAMPLE = 2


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
        materials[i] = {"name": m.get("name") or f"material_{i}", "color": color, "texture": None}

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
                if np.linalg.det(W[:3, :3]) < 0:
                    tri = tri[:, ::-1]
                tri = tri[..., [0, 2, 1]] * np.array([1, -1, 1])   # glTF +Y up -> Blender +Z up
                chunks.append({"group": path[0] if path else name, "path": path + [name],
                               "material": prim.get("material", -1), "P": tri,
                               "N": np.zeros_like(tri)})
        for c in n.get("children", []):
            walk(c, W, path + [name])

    scene = doc.get("scenes", [{}])[doc.get("scene", 0)]
    for r in scene.get("nodes", range(len(nodes))):
        walk(r, np.eye(4), [])
    materials.setdefault(-1, {"name": "default", "color": [0.8, 0.8, 0.8, 1.0], "texture": None})
    return chunks, materials


# ---------------------------------------------------------------- rendering

def preview_dir(bp_id):
    from . import catalog
    return os.path.join(catalog.vehicle_dir(bp_id), "preview")


def _stamp(v):
    src = v.get("model_file") or ""
    return {"version": VERSION, "source": os.path.normpath(src),
            "mtime": os.path.getmtime(src) if os.path.isfile(src) else None}


def cached(v):
    """A usable preview dir for vehicle summary `v`: a current local render, else the one its
    bundle ships, else None."""
    d = preview_dir(v["id"])
    try:
        with open(os.path.join(d, "meta.json"), "r", encoding="utf-8") as fh:
            meta = json.load(fh)
        if all(meta.get(k) == val for k, val in _stamp(v).items()):
            return d
    except (OSError, ValueError):
        pass
    shipped = os.path.join(v.get("bundle") or "", "preview")
    return shipped if os.path.isfile(os.path.join(shipped, "base.png")) else None


def can_render(v):
    return bool(v.get("model_file")) and os.path.isfile(v["model_file"]) and         v.get("model_format") in ("collada", "gltf")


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


def render(v, log=None, out_dir=None):
    """Render vehicle summary `v` (from --list vehicles) into its preview dir; returns it."""
    from PIL import Image, ImageDraw
    from . import mesh
    src = v.get("model_file")
    if not src or not os.path.isfile(src):
        raise FileNotFoundError(f"{v['id']}: no model file in its bundle")
    fmt = v.get("model_format")
    chunks, mats = (mesh.read_collada(src) if fmt == "collada" else read_glb(src))
    chunks = mesh.to_vehicle_frame(chunks, float(v.get("model_scale") or 1.0),
                                   v.get("model_forward") or "+x", v.get("model_up") or "+z")
    cfg = v.get("materials") or {}
    P, C, paint = [], [], []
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
        P.append(ch["P"])
        C.append(np.tile(rgb, (len(ch["P"]), 1)))
        paint.append(np.full(len(ch["P"]), role == "paint"))
    P, C, paint = np.concatenate(P), np.concatenate(C), np.concatenate(paint)

    # 3/4 view from the front-left, above; vehicle frame is +X forward, +Y left, +Z up
    az, el = np.radians(-145), np.radians(-62)
    Rz = np.array([[np.cos(az), -np.sin(az), 0], [np.sin(az), np.cos(az), 0], [0, 0, 1]])
    Rx = np.array([[1, 0, 0], [0, np.cos(el), -np.sin(el)], [0, np.sin(el), np.cos(el)]])
    Q = P @ (Rx @ Rz).T
    n = np.cross(Q[:, 1] - Q[:, 0], Q[:, 2] - Q[:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    light = np.array([0.35, 0.55, 0.75]) / np.linalg.norm([0.35, 0.55, 0.75])
    lum = 0.62 + 0.6 * np.abs(n @ light)
    order = np.argsort(Q[:, :, 2].mean(axis=1))

    W, H = SIZE[0] * SUPERSAMPLE, SIZE[1] * SUPERSAMPLE
    xy = Q[:, :, :2]
    lo, hi = xy.reshape(-1, 2).min(0), xy.reshape(-1, 2).max(0)
    s = min((W * 0.94) / (hi[0] - lo[0]), (H * 0.94) / (hi[1] - lo[1]))
    cx, cy = (lo + hi) / 2
    px = (xy[..., 0] - cx) * s + W / 2
    py = H / 2 - (xy[..., 1] - cy) * s

    base = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    mask = Image.new("L", (W, H), 0)
    db, dm = ImageDraw.Draw(base), ImageDraw.Draw(mask)
    col = np.clip(_shade(C) * lum[:, None] + 0.04, 0, 1)
    grey = np.clip(lum / 1.22, 0, 1)
    for i in order:
        tri = [(px[i, 0], py[i, 0]), (px[i, 1], py[i, 1]), (px[i, 2], py[i, 2])]
        if paint[i]:
            g = int(grey[i] * 255)
            db.polygon(tri, fill=(g, g, g, 255))
            dm.polygon(tri, fill=255)
        else:
            r, g, b = (col[i] * 255).astype(int)
            db.polygon(tri, fill=(int(r), int(g), int(b), 255))
            dm.polygon(tri, fill=0)
    base = base.resize(SIZE, Image.LANCZOS)
    mask = mask.resize(SIZE, Image.LANCZOS)
    d = out_dir or preview_dir(v["id"])
    os.makedirs(d, exist_ok=True)
    base.save(os.path.join(d, "base.png"))
    mask.save(os.path.join(d, "paint_mask.png"))
    with open(os.path.join(d, "meta.json"), "w", encoding="utf-8") as fh:
        json.dump(dict(_stamp(v), faces=int(len(P)), paint_faces=int(paint.sum())), fh)
    if log:
        log(f"preview of {v['id']}: {len(P)} faces, {int(paint.sum())} paint")
    return d


def compose(d, rgb=None):
    """The cached preview in `d` with the paint recoloured to `rgb` (0-255), as RGBA uint8."""
    from PIL import Image
    base = np.asarray(Image.open(os.path.join(d, "base.png")).convert("RGBA"), float) / 255
    if rgb is None:
        return (base * 255).astype(np.uint8)
    m = np.asarray(Image.open(os.path.join(d, "paint_mask.png")), float)[..., None] / 255
    paint = np.clip(_shade(np.array(rgb[:3], float) / 255) * (base[..., :3] * 1.22) + 0.04, 0, 1)
    out = base.copy()
    out[..., :3] = base[..., :3] * (1 - m) + paint * m
    return (out * 255).astype(np.uint8)
