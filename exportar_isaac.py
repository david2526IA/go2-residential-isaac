"""Convierte los activos residenciales de G01 a USD Z-up en metros con Blender."""

from pathlib import Path

import bpy

root = Path(__file__).resolve().parent
out = root / "salidas/rtx"
out.mkdir(parents=True, exist_ok=True)
bpy.ops.wm.read_factory_settings(use_empty=True)
for path in ("barrio/barrio.glb", "vision/vision.glb"):
    bpy.ops.import_scene.gltf(filepath=str(root / "resultados" / path))
for ob in list(bpy.context.scene.objects):
    if ob.type in {"CAMERA", "LIGHT"}:
        bpy.data.objects.remove(ob, do_unlink=True)
for m in bpy.data.materials:
    if m.use_nodes:
        bs = m.node_tree.nodes.get("Principled BSDF")
        if bs and m.name in {"Aggregate", "Lawn", "Brick", "Asphalt", "Slate roof"}:
            bs.inputs["Roughness"].default_value = 0.89
bpy.ops.wm.usd_export(
    filepath=str(out / "Residencial.usdc"),
    root_prim_path="/Barrio",
    export_materials=True,
    export_textures=True,
    generate_preview_surface=True,
    export_animation=False,
    export_cameras=False,
    export_lights=False,
)
