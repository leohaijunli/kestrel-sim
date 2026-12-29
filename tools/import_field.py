"""Build local field assets from the four licensed Quixel ZIPs."""
import argparse
import io
import json
import tempfile
from pathlib import Path
from zipfile import ZipFile

import numpy as np
from PIL import Image
from import_megascans import ROOT


def surface(archive, name, ident):
    with ZipFile(archive) as z:
        def read(channel):
            raw = z.read(f"Textures/T_{ident}_2K_{channel}.png")
            im = Image.open(io.BytesIO(raw))
            if im.size != (2048, 2048):
                raise ValueError("Use the medium 2K glTF archive")
            return im.convert("RGB")

        normal, orm = read("N"), read("ORM")
        read("B").save(ROOT / f"{name}.png", compress_level=1)
        # glTF tangent XY, occlusion and perceptual roughness, all linear.
        Image.merge("RGBA", normal.split()[:2] + orm.split()[:2]).save(
            ROOT / f"{name}_detail.png", compress_level=1)


def willow(archive):
    with ZipFile(archive) as z:
        g = json.loads(z.read("standard/wknlfiuqx_tier_2_nonUE.gltf"))
        nodes = {n["name"]: i for i, n in enumerate(g["nodes"])}
        g["scenes"] = [{"nodes": [nodes["SM_wknlfiuqx_Var" + v]]}
                       for v in ("A_LOD2", "B_LOD1", "C_LOD1")]
        g["materials"][0].update(alphaMode="MASK", alphaCutoff=0.43)
        dest = ROOT / "willow"
        (dest / "Textures").mkdir(parents=True, exist_ok=True)
        for ref in g["buffers"] + g["images"]:
            path = ref["uri"].removeprefix("../")
            if path != "wknlfiuqx_tier_2.bin" and not (
                path.startswith("Textures/T_wknlfiuqx_2K_")
                and path.endswith(".png") and path.count("/") == 1 and "\\" not in path
            ):
                raise ValueError(path)
            (dest / path).write_bytes(z.read(path))
            ref["uri"] = path
        (dest / "scene.gltf").write_text(json.dumps(g), encoding="utf8")


def aspen(file, variant):
    import fast_simplification as fs
    import trimesh
    from pxr import Usd, UsdGeom

    stage = Usd.Stage.Open(str(file))
    rng = np.random.default_rng(437)
    parts = []

    def geometry(p, budget):
        mesh = UsdGeom.Mesh(p)
        vertices = np.asarray(mesh.GetPointsAttr().Get(), dtype=float)
        counts = np.asarray(mesh.GetFaceVertexCountsAttr().Get())
        indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get())
        offsets = counts.cumsum() - counts
        triangles = []
        for i in range(1, counts.max()-1):
            starts = offsets[counts > i+1]
            triangles.append(indices[starts[:, None] + [0, i, i+1]])
        vertices, remap = np.unique(vertices.round(5), axis=0, return_inverse=True)
        return fs.simplify(vertices, remap.reshape(-1)[np.vstack(triangles)].astype("i4"), target_count=budget)

    def instances(p):
        inst = UsdGeom.PointInstancer(p)
        targets = inst.GetPrototypesRel().GetTargets()
        transforms = inst.ComputeInstanceTransformsAtTime(0, 0)
        for index, mat in zip(inst.GetProtoIndicesAttr().Get(), transforms):
            yield stage.GetPrimAtPath(targets[index]), np.asarray(mat)

    def add(mesh, matrix, color):
        v, f = mesh
        xyz = v @ matrix[:3, :3] + matrix[3, :3]
        parts.append((xyz, f, np.broadcast_to(color, xyz.shape)))

    prims = list(stage.Traverse())
    trunk = max((p for p in prims if p.IsA(UsdGeom.Mesh)),
                key=lambda p: len(UsdGeom.Mesh(p).GetPointsAttr().Get()))
    add(geometry(trunk, 9000), np.eye(4), [125, 115, 91])
    tree = next(p for p in prims if p.IsA(UsdGeom.PointInstancer))
    cache = {}
    for branch, matrix in instances(tree):
        if branch not in cache:
            children = list(Usd.PrimRange(branch))
            twig = next(p for p in children if p.IsA(UsdGeom.Mesh)
                        and "Twig" in p.GetName())
            leaves = next((p for p in children if p.IsA(UsdGeom.PointInstancer)), None)
            cache[branch] = (geometry(twig, 24), list(instances(leaves)) if leaves else [])
        twig, leaves = cache[branch]
        add(twig, matrix, [93, 81, 52])
        # Group neighbouring leaves into larger folded blades for a static mid LOD.
        # Denser, tapered crowns. Shade the inner branches and keep sunlit
        # tips varied without baking a fixed world-space sun direction.
        radial = np.linalg.norm(matrix[3, [0, 2]])
        exposure = min(1., .26*radial + .043*matrix[3, 1])
        tone = rng.uniform(.91, 1.09)
        for leaf, local in leaves[::3]:
            if leaf not in cache:
                p = next(p for p in Usd.PrimRange(leaf) if p.IsA(UsdGeom.Mesh))
                v = np.asarray(UsdGeom.Mesh(p).GetPointsAttr().Get())
                length = np.ptp(v[:, 1])
                width = np.ptp(v[:, 0])
                # Folded lamina, anchored at the original USD petiole.
                shape = np.array([[0, 0, 0], [-.92, .51, .12], [-.75, 1.15, .22],
                                  [0, 1.63, -.24], [.78, 1.15, .18], [.96, .51, .12],
                                  [0, .73, -.34]])
                cache[leaf] = (shape * [width, length, width],
                               np.array([[6, i, (i+1) % 6] for i in range(6)]))
            shade = (.48 + .62*exposure) * tone * rng.uniform(.84, 1.15)
            add(cache[leaf], local @ matrix, np.array([83+27*exposure, 131, 53])*shade)

    vertices, faces, colors = zip(*parts)
    offsets = np.cumsum([0]+[len(v) for v in vertices[:-1]])
    tree_mesh = trimesh.Trimesh(np.vstack(vertices), np.vstack(
        [f+i for f, i in zip(faces, offsets)]), vertex_colors=np.vstack(colors).astype('u1'),
        process=False)
    def two_sided(g):
        g["materials"] = [{"doubleSided": True, "pbrMetallicRoughness": {"metallicFactor": 0}}]
        g["meshes"][0]["primitives"][0]["material"] = 0
    blob = trimesh.exchange.gltf.export_glb(tree_mesh, include_normals=True,
                                            tree_postprocessor=two_sided)
    (ROOT / f"aspen{variant}.glb").write_bytes(blob)
    print(variant, tree_mesh.bounds, len(tree_mesh.faces))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("meadow", "soil", "willow", "aspen"):
        parser.add_argument("--" + key, type=Path, required=True)
    args = parser.parse_args()
    ROOT.mkdir(parents=True, exist_ok=True)
    surface(args.meadow, "meadow", "oilpt20")
    surface(args.soil, "soil", "pjut20")
    willow(args.willow)
    with ZipFile(args.aspen) as z, tempfile.TemporaryDirectory() as folder:
        foliage = Path(folder) / "Tree_European_Aspen_01_Foliage.usd"
        foliage.write_bytes(z.read(foliage.name))
        for variant in "AB":
            file = Path(folder) / f"Tree_European_Aspen_01_{variant}.usd"
            file.write_bytes(z.read(file.name))
            aspen(file, variant)
