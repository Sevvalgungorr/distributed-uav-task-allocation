"""Hız rampası (swarm_core/motion.py, Grøntved Eq. 7) ve parametrelerin tek kaynaktan okunması (A1.1).

Beklenen değerler Eq. 7'den ELLE hesaplanmıştır (v_max = 3 m/s, a_max = 1 m/s², G §V):

    d_a = v_max² / a_max = 3² / 1 = 9 m

    d = 4,5 m  (< d_a, kısa kol):  τ = sqrt(4·d / a_max) = sqrt(4·4,5 / 1) = sqrt(18) = 4,2426... s
    d = 20 m   (≥ d_a, uzun kol):  τ = d / v_max + v_max / a_max = 20/3 + 3/1 = 6,6667 + 3 = 9,6667... s
    d = 9 m    (= d_a, sınır):     kısa kol  sqrt(4·9 / 1) = sqrt(36) = 6 s
                                   uzun kol  9/3 + 3/1     = 3 + 3    = 6 s   -> iki formül aynı
    d = 0 m:                        τ = sqrt(0) = 0 s
"""

import math

import pytest

from swarm_core import params
from swarm_core.motion import ramp_distance, ramp_time


def test_ramp_distance_is_9_m():
    assert ramp_distance() == pytest.approx(9.0)          # 3² / 1


def test_short_leg_4_5_m():
    assert ramp_time(4.5) == pytest.approx(4.243, abs=5e-4)   # sqrt(18)
    assert ramp_time(4.5) == pytest.approx(math.sqrt(18))


def test_long_leg_20_m():
    assert ramp_time(20.0) == pytest.approx(9.667, abs=5e-4)  # 20/3 + 3
    assert ramp_time(20.0) == pytest.approx(20 / 3 + 3)


def test_both_formulas_agree_at_d_a():
    d_a = ramp_distance()
    short = math.sqrt(4 * d_a / params.A_MAX_MS2)                 # sqrt(36) = 6
    long = d_a / params.V_MAX_MS + params.V_MAX_MS / params.A_MAX_MS2  # 3 + 3 = 6
    assert short == pytest.approx(6.0) and long == pytest.approx(6.0)
    assert ramp_time(d_a) == pytest.approx(6.0)
    assert ramp_time(d_a - 1e-9) == pytest.approx(6.0)            # kısa kol, sınırın hemen altı


def test_zero_and_negative():
    assert ramp_time(0.0) == 0.0
    with pytest.raises(ValueError):
        ramp_time(-1.0)


def test_time_increases_with_distance():
    ds = [0, 0.5, 1, 4.5, 8.9, 9, 9.1, 20, 100]
    ts = [ramp_time(d) for d in ds]
    assert all(a < b for a, b in zip(ts, ts[1:]))


def test_params_values_and_sources():
    assert (params.V_MAX_MS, params.A_MAX_MS2, params.LAMBDA, params.REWARD, params.OMEGA) == (3.0, 1.0, 0.95, 1.0, 15)
    assert params.CAPACITY_D1_S == 1200.0
    assert params.CAPACITY_SCALABILITY_S[2] == 1500.0 and params.CAPACITY_SCALABILITY_S[14] == 500.0


def test_fly_task_reads_speed_limits_from_params():
    from swarm_sim import fly_task
    assert fly_task.V_MAX == params.V_MAX_MS
    assert fly_task.A_MAX == params.A_MAX_MS2


def test_swarm_core_motion_and_params_have_no_sim_imports():
    import ast
    from pathlib import Path
    for name in ("motion.py", "params.py", "scoring.py", "cbba.py", "network.py", "allocation.py"):
        tree = ast.parse((Path(__file__).resolve().parent.parent / "swarm_core" / name).read_text())
        mods = {a.name for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names}
        mods |= {n.module for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)}
        assert not any(m and m.split(".")[0] in ("mavsdk", "gz", "swarm_sim", "swarm_viz") for m in mods)
