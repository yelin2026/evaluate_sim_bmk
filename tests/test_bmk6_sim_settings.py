"""BMK 6: canonical PhysX settings (pure python part)."""
import pytest

from bmk import sim_settings as S


def test_canonical_modes_differ_only_in_dt():
    f, fl = S.canonical("fixed"), S.canonical("floating")
    assert f["physics_dt"] == pytest.approx(1 / 120) and fl["physics_dt"] == pytest.approx(1 / 200)
    assert {k for k in f if f[k] != fl[k]} == {"physics_dt", "rendering_dt"}
    assert f["device"] == "cpu" and f["enhanced_determinism"] is True


def test_scene_attributes_dt_optional():
    a = S.scene_attributes(S.canonical("floating"))
    assert a["physxScene:timeStepsPerSecond"] == (200, "UInt")
    assert a["physxScene:enableGPUDynamics"] == (False, "Bool")
    assert a["physxScene:broadphaseType"] == ("MBP", "Token")
    assert "physxScene:timeStepsPerSecond" not in S.scene_attributes(S.canonical(), set_dt=False)


def test_none_means_untouched():
    a = S.scene_attributes(S.DEFAULTS_ISAAC, set_dt=False)
    assert a == {}


def test_settings_rejects_unknown():
    with pytest.raises(KeyError):
        S.settings(bogus=1)
