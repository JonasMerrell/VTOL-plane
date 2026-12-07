"""Sanity tests:  cd sim && python3 -m pytest -q test_sim.py"""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from vtol_model import G, Config, Vehicle, euler_to_quat, quat_to_euler, tdir  # noqa: E402
from controller import Controller, Sim  # noqa: E402
import hover_analysis as ha  # noqa: E402


@pytest.fixture(scope="module")
def veh():
    return Vehicle(Config(mass=2.6))


def test_quaternion_roundtrip():
    for e in [(0.1, -0.2, 0.3), (-1.0, 0.5, 3.0)]:
        assert np.allclose(quat_to_euler(euler_to_quat(*e)), e, atol=1e-9)


def test_tilt_direction_convention():
    assert np.allclose(tdir(0), [1, 0, 0])          # forward
    assert np.allclose(tdir(90), [0, 0, -1], atol=1e-12)  # up (FRD z down)


def test_prop_static_matches_apc(veh):
    # APC table static Ct at 8000 rpm x 0.9 static correction -> T = Ct rho n^2 D^4
    n = 8000 / 60
    _, T = veh.q_prop(n, 0.0)
    ct0 = np.interp(8000, veh.prop.rpms, veh.prop.CT[:, 0])
    assert T == pytest.approx(0.9 * ct0 * 1.225 * n ** 2 * veh.D ** 4, rel=0.01)


def test_hover_trim_force_and_moment_balance(veh):
    """Static trim from the allocation must give zero net force/moment in the full model."""
    tr = ha.hover_trim(veh)
    d = tr["delta_yaw_trim_deg"]
    nL = veh.n_for_thrust(tr["T_front"], 0.0)
    nB = veh.n_for_thrust(tr["T_rear"], 0.0, key="rear")
    x = np.zeros(13); x[6] = 1.0
    act = dict(n=np.array([nL, nL, nB]), tilt=np.array([90 + d, 90 - d]), tilt_rate=np.zeros(2),
               surf=np.zeros(3), ndot=np.zeros(3))
    F, M, aux = veh.forces_moments(x, act, np.zeros(3))
    W = veh.m * G
    assert F[2] == pytest.approx(-W, rel=0.02)           # lift = weight
    assert abs(F[0]) < 0.02 * W and abs(F[1]) < 1e-6 * W
    assert np.all(np.abs(M) < 0.03)                      # N m, includes rear-torque cancellation


def test_closed_loop_hover_equilibrium(veh):
    c = Controller(veh)
    s = Sim(veh, c)
    s.init_hover(alt=10.0)
    L = s.run(6.0)
    m = L["t"] > 4
    assert np.abs(-L["pos"][m, 2] - 10).max() < 0.1
    assert np.abs(np.degrees(L["euler"][m, :2])).max() < 3.0
    assert L["T"][m].sum(1).mean() == pytest.approx(veh.m * G, rel=0.03)


def test_power_balance_hover(veh):
    """Electrical power >= ideal induced power (momentum theory) and FOM-plausible."""
    c = Controller(veh)
    s = Sim(veh, c)
    s.init_hover(alt=10.0)
    L = s.run(3.0)
    T = L["T"][-1]
    P_ind = sum(t ** 1.5 / np.sqrt(2 * 1.225 * a) for t, a in zip(T, (veh.A_disc, veh.A_disc, veh.A_disc_rear)))
    P_el = L["I_batt"][-1] * L["Vbat"][-1]
    assert 1.4 < P_el / P_ind < 3.5


def test_level_flight_energy_balance():
    """In steady 22 m/s level flight, propulsive power ~ drag x V (within prop efficiency)."""
    v = Vehicle(Config(mass=2.6))
    c = Controller(v)
    s = Sim(v, c)
    s.init_fw(22.0, alt=100.0)
    c.V_t = 22.0
    L = s.run(14.0)
    m = L["t"] > 11
    assert abs(L["airspeed"][m].mean() - 22.0) < 1.0
    assert abs(-L["pos"][m, 2].mean() - 100.0) < 1.5
    Tsum = L["T"][m, :2].sum(1).mean()
    # CL ~ W/(qS) consistent with the aero table
    q = 0.5 * 1.225 * 22 ** 2
    assert 1.0 < Tsum < 0.12 * q * v.geom["S"]
