#!/usr/bin/env python3
"""hero.glb をドリームキャスト用のデータに変換する。

    python tools/convert.py [hero.glb] [--tris 4000]

必要なもの: Python 3 + Pillow、DreamSDK (gcc と pvrtex)
できるもの: romdisk/hero.mdl (形・ボーン・動き)、romdisk/hero.dt (VQ 圧縮テクスチャ)
"""
import argparse
import io
import json
import os
import struct
import subprocess
from pathlib import Path

from PIL import Image

ROOT = Path(__file__).resolve().parent.parent
BUILD = ROOT / "build"
FPS = 24
COMPONENT = {5120: "b", 5121: "B", 5122: "h", 5123: "H", 5125: "I", 5126: "f"}
WIDTH = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4, "MAT4": 16}
CLIPS = ("Idle", "Wave", "Walk")


class Glb:
    def __init__(self, path):
        data = Path(path).read_bytes()
        if data[:4] != b"glTF":
            raise SystemExit(f"GLB ではありません: {path}")
        n = struct.unpack_from("<I", data, 12)[0]
        self.json = json.loads(data[20:20 + n])
        self.bin = data[28 + n:]

    def view(self, i):
        v = self.json["bufferViews"][i]
        o = v.get("byteOffset", 0)
        return self.bin[o:o + v["byteLength"]]

    def raw(self, i):
        """隙間なく詰まったアクセサのバイト列"""
        a = self.json["accessors"][i]
        v = self.json["bufferViews"][a["bufferView"]]
        size = WIDTH[a["type"]] * struct.calcsize(COMPONENT[a["componentType"]])
        if v.get("byteStride", size) != size:
            raise SystemExit("未対応の並びです")
        o = a.get("byteOffset", 0)
        return self.view(a["bufferView"])[o:o + size * a["count"]]

    def values(self, i):
        a = self.json["accessors"][i]
        w = WIDTH[a["type"]]
        x = struct.unpack(f"<{a['count'] * w}{COMPONENT[a['componentType']]}", self.raw(i))
        return [x[k:k + w] for k in range(0, len(x), w)]

    def image(self, texture):
        src = self.json["textures"][texture["index"]]["source"]
        return Image.open(io.BytesIO(self.view(self.json["images"][src]["bufferView"]))).convert("RGB")


def kind(name):
    if name.startswith("Cape"):
        return 1
    if name == "Head":
        return 2
    if name.endswith(("Hand", "Fingers")):
        return 3
    return 0


def sample(times, values, t, step):
    i = 0
    while i + 1 < len(times) - 1 and times[i + 1][0] <= t:
        i += 1
    a, b = values[i], values[min(i + 1, len(values) - 1)]
    d = times[min(i + 1, len(times) - 1)][0] - times[i][0]
    u = 0 if step or d <= 0 else min(1, max(0, (t - times[i][0]) / d))
    if len(a) == 4 and sum(x * y for x, y in zip(a, b)) < 0:
        b = [-x for x in b]
    r = [x + (y - x) * u for x, y in zip(a, b)]
    if len(a) == 4:
        n = sum(x * x for x in r) ** 0.5
        r = [x / n for x in r]
    return r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("glb", nargs="?", default="C:/apps/DX12_Hero/assets/hero.glb")
    ap.add_argument("--tris", type=int, default=4000, help="目標のポリゴン数")
    ap.add_argument("--texture", type=int, default=1024, choices=(256, 512, 1024))
    ap.add_argument("--sdk", default="C:/DreamSDK")
    args = ap.parse_args()

    BUILD.mkdir(exist_ok=True)
    (ROOT / "romdisk").mkdir(exist_ok=True)
    env = dict(os.environ, PATH=f"{args.sdk}/mingw64/bin{os.pathsep}{os.environ['PATH']}")
    tool = BUILD / "reduce.exe"
    subprocess.run([f"{args.sdk}/mingw64/bin/gcc.exe", "-O2", "-Wall", "-Wextra", "-o", str(tool),
                    str(ROOT / "tools/reduce.c"), "-lm"], check=True, env=env)

    glb = Glb(args.glb)
    j = glb.json
    nodes = j["nodes"]
    joints = j["skins"][0]["joints"]
    parent = {c: i for i, n in enumerate(nodes) for c in n.get("children", ())}

    def depth(n):
        return 0 if n not in parent else 1 + depth(parent[n])

    order = sorted(range(len(joints)), key=lambda b: depth(joints[b]))   # 親が先に来る順
    where = {joints[b]: k for k, b in enumerate(order)}                  # ノード → 新しいボーン番号
    remap = bytes(where[joints[b]] if b < len(joints) else 0 for b in range(256))
    names = [nodes[joints[b]]["name"] for b in order]

    # ---- 形とテクスチャ ----
    prim = j["meshes"][0]["primitives"][0]
    at = prim["attributes"]
    mat = j["materials"][prim["material"]]
    base = glb.image(mat["pbrMetallicRoughness"]["baseColorTexture"]).resize((2048, 2048), Image.BOX)
    orm = glb.image(mat["pbrMetallicRoughness"]["metallicRoughnessTexture"]).resize((2048, 2048), Image.BOX)
    nv = j["accessors"][at["POSITION"]]["count"]
    nf = j["accessors"][prim["indices"]]["count"] // 3
    with open(BUILD / "source.bin", "wb") as f:
        f.write(struct.pack("<8i", nv, nf, 2048, 2048, len(joints), args.tris, args.texture, 0))
        f.write(struct.pack(f"<{len(names)}i", *map(kind, names)))
        for key in ("POSITION", "NORMAL", "TEXCOORD_0"):
            f.write(glb.raw(at[key]))
        f.write(glb.raw(at["JOINTS_0"]).translate(remap))
        f.write(glb.raw(at["WEIGHTS_0"]))
        f.write(glb.raw(prim["indices"]))
        f.write(base.tobytes())
        f.write(orm.tobytes())
    subprocess.run([str(tool), str(BUILD / "source.bin"), str(BUILD / "mesh.bin"), str(BUILD / "atlas.rgb")], check=True)
    size = (args.texture, args.texture)
    Image.frombytes("RGB", size, (BUILD / "atlas.rgb").read_bytes()).save(BUILD / "atlas.png")
    subprocess.run([f"{args.sdk}/opt/toolchains/dc/kos/utils/pvrtex/pvrtex.exe", "-i", str(BUILD / "atlas.png"),
                    "-o", str(ROOT / "romdisk/hero.dt"), "-f", "RGB565", "-c", "-m",
                    "-p", str(BUILD / "atlas_vq.png")], check=True, env=env)

    # ---- ボーン ----
    inverse = glb.values(j["skins"][0]["inverseBindMatrices"])
    bones = b""
    for b in order:
        n = nodes[joints[b]]
        if any(abs(s - 1) > 1e-3 for s in n.get("scale", (1, 1, 1))):
            raise SystemExit("拡大縮小のあるボーンには対応していません")
        m = inverse[b]
        bones += struct.pack("<16si3f12f", n["name"].encode(), where.get(parent.get(joints[b]), -1),
                             *n.get("translation", (0, 0, 0)),
                             *(m[c * 4 + r] for c in range(4) for r in range(3)))

    # ---- 動き: 24fps のコマにそろえる。回転は 16bit、移動は腰だけ ----
    clips = b""
    for name in CLIPS:
        a = next(x for x in j["animations"] if x["name"] == name)
        tracks = {}
        for ch in a["channels"]:
            s = a["samplers"][ch["sampler"]]
            tracks[ch["target"]["node"], ch["target"]["path"]] = (
                glb.values(s["input"]), glb.values(s["output"]), s.get("interpolation") == "STEP")
        start = min(t[0][0][0] for t in tracks.values())
        end = max(t[0][-1][0] for t in tracks.values())
        frames = round((end - start) * FPS) + 1
        body = b""
        for k in range(frames):
            t = start + k / FPS
            hip = tracks[joints[order[0]], "translation"]
            body += struct.pack("<3f", *sample(hip[0], hip[1], t, hip[2]))
            for b in order:
                r = tracks.get((joints[b], "rotation"))
                q = sample(r[0], r[1], t, r[2]) if r else nodes[joints[b]].get("rotation", (0, 0, 0, 1))
                body += struct.pack("<4h", *(round(x * 32767) for x in q))
        clips += struct.pack("<16si", name.encode(), frames) + body

    mesh = (BUILD / "mesh.bin").read_bytes()
    head = struct.pack("<4s7i", b"HERO", *struct.unpack_from("<4i", mesh), len(joints), len(CLIPS), nf)
    out = head + bones + clips + mesh[16:]
    (ROOT / "romdisk/hero.mdl").write_bytes(out)
    print(f"hero.mdl {len(out):,} bytes / hero.dt {(ROOT / 'romdisk/hero.dt').stat().st_size:,} bytes")


if __name__ == "__main__":
    main()
