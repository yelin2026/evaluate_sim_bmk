import json, os, sys
import pytest
pytest.importorskip("pxr")
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))


def test_clear_plastic(tmp_path):
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade
    from bmk.adapters import render_lights
    st = Usd.Stage.CreateInMemory()
    g = UsdGeom.Mesh.Define(st, "/World/Objects/Bottle/Shell"); cap = UsdGeom.Mesh.Define(st, "/World/Objects/Bottle/Cap")
    for name, mesh in (("clear_PET", g), ("white", cap)):
        m = UsdShade.Material.Define(st, f"/World/Objects/Bottle/Looks/{name}"); s = UsdShade.Shader.Define(st, f"{m.GetPath()}/S")
        s.CreateIdAttr("UsdPreviewSurface"); s.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(0.1)
        UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(m)
    f = tmp_path / "c.json"; f.write_text(json.dumps({"clear": [{"material": "clear_PET", "color": [0, 0, 0], "opacity": 0.04}]}))
    root = st.GetRootLayer().ExportToString()
    render_lights.apply(st, lambda *_: None, str(f))
    op = lambda n: UsdShade.Shader(st.GetPrimAtPath(f"/World/Objects/Bottle/Looks/{n}/S")).GetInput("opacity").Get()
    off = lambda m: UsdGeom.PrimvarsAPI(m).HasPrimvar("doNotCastShadows")
    assert op("clear_PET") == pytest.approx(0.04) and op("white") == pytest.approx(0.1)
    assert off(g) and not off(cap)
    assert st.GetRootLayer().ExportToString() == root            # session layer only
