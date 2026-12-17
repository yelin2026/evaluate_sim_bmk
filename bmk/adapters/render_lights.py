"""Lights for the pictures: replaces a scene's stand-in lights by lights where the real room has them.

Hotel room (12-17): the scene's key light stands for the small ceiling spot over the round table. A scanned (Gaussian) table
takes shadows but does not stop light, so everything on the table threw a second shadow on the floor under it, and on the
table the shadows pointed outwards in all directions. With the LED strip along the top of the TV wall (the room's other
real light near the table) as key light all shadows fall softly into the room and the spots on the floor are gone.

BMK_RENDER_LIGHTS = path of a json file: {"set": {"/World/Key": {"inputs:intensity": 0}},
  "rect": [{"name", "width", "height", "intensity", "color", "position", "target"}]}
  "mirror": [{"name", "outline": [[x, y, z], ...], "tint": [r, g, b]}]: a real reflecting pane. A scanned mirror only shows what
the scan saw in it (the reflected room, at the depth behind the glass), so nothing that moves ever appears in it.
  "clear": [{"material": "clear_PET", "color": [r, g, b], "opacity": 0.04}]: see-through plastic. The bottle's PET is written as
nearly white at 10 % opacity; four walls behind each other look like milk, drawn by chance per pixel (grain while it moves), and
its full shadow is a black patch inside it. Every object material of that name gets this colour and opacity, its meshes cast no shadow.
  "settings": {"/rtx/...": value}: renderer settings.
Session layer only, the scene file is not changed. Not set: nothing happens.
"""
from __future__ import annotations

import json
import os


def apply(stage, log=print, path=None) -> int:
    path = path or os.environ.get("BMK_RENDER_LIGHTS")
    if not path:
        return 0
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdShade
    cfg, n, clear = json.load(open(path)), 0, 0
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for p, attrs in (cfg.get("set") or {}).items():
            prim = stage.GetPrimAtPath(p)
            if not prim or not prim.IsValid():
                raise ValueError(f"render lights: no {p} in this scene")
            for k, v in attrs.items():
                a = prim.GetAttribute(k)
                a.Set(type(a.Get())(v) if a.Get() is not None else v)
        for r in cfg.get("rect") or []:
            q = f"/World/BmkRenderLights/{r['name']}"
            L = UsdLux.RectLight.Define(stage, q)
            L.CreateWidthAttr(float(r["width"])); L.CreateHeightAttr(float(r["height"]))
            L.CreateIntensityAttr(float(r["intensity"])); L.CreateColorAttr(Gf.Vec3f(*r.get("color", (1, 1, 1))))
            L.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*r["position"]), Gf.Vec3d(*r["target"]), Gf.Vec3d(0, 0, 1)).GetInverse())
            L.GetPrim().CreateAttribute("visibleInPrimaryRay", Sdf.ValueTypeNames.Bool).Set(False)      # the strip itself sits in its cove
            n += 1
        for r in cfg.get("mirror") or []:
            q = f"/World/BmkRenderLights/{r['name']}"
            m = UsdGeom.Mesh.Define(stage, q)
            P = [Gf.Vec3f(*p) for p in r["outline"]]
            m.CreatePointsAttr(P); m.CreateFaceVertexCountsAttr([len(P)]); m.CreateFaceVertexIndicesAttr(list(range(len(P))))
            m.CreateSubdivisionSchemeAttr("none"); m.CreateDoubleSidedAttr(True); m.CreateExtentAttr(UsdGeom.Mesh.ComputeExtent(P))
            mat = UsdShade.Material.Define(stage, q + "_Look"); sh = UsdShade.Shader.Define(stage, q + "_Look/Surface")
            sh.CreateIdAttr("UsdPreviewSurface")
            sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*r.get("tint", (0.9, 0.9, 0.9))))
            sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(1.0); sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.0)
            mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
            UsdShade.MaterialBindingAPI.Apply(m.GetPrim()).Bind(mat)
            n += 1
        for r in cfg.get("clear") or []:
            for p in list(stage.Traverse()):
                if p.IsA(UsdShade.Material) and p.GetName() == r["material"]:
                    for q in Usd.PrimRange(p):
                        sh = UsdShade.Shader(q)
                        if sh and sh.GetIdAttr().Get() == "UsdPreviewSurface":
                            sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*r["color"]))
                            sh.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(float(r["opacity"]))
                            clear += 1
                elif p.IsA(UsdGeom.Gprim):
                    m = UsdShade.MaterialBindingAPI(p).ComputeBoundMaterial()[0]
                    if m and m.GetPrim().GetName() == r["material"]:
                        UsdGeom.PrimvarsAPI(p).CreatePrimvar("doNotCastShadows", Sdf.ValueTypeNames.Bool).Set(True)
    if cfg.get("settings"):
        import carb
        for k, v in cfg["settings"].items():
            carb.settings.get_settings().set(k, v)
    log(f"render lights: {n} placed, {len(cfg.get('set') or {})} changed, {clear} clear materials ({os.path.basename(path)})")
    return n
