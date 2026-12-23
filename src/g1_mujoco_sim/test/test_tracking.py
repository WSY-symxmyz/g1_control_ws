import numpy as np
import pytest

from g1_mujoco_sim.core import ArmSimulation


@pytest.fixture(scope="module")
def sim():
    return ArmSimulation("both")


def test_interpolation_and_hold(sim):
    sim.hold()
    start = sim.q
    sim.command(start + .01)
    for _ in range(17):
        prev = sim.target
        vel = sim.velocity.copy()
        sim.advance_reference()
        assert np.allclose(sim.target-prev, .01/17)
        assert np.max(abs(sim.velocity-vel)) <= .04000001
    np.testing.assert_allclose(sim.target, start+.01)
    sim.command(start+.02)
    assert sim.feed_enabled.all()
    sim.hold()
    sim.advance_reference()
    assert not sim.feed_enabled.any()
    assert not sim.velocity.any()
    np.testing.assert_allclose(sim.target, sim.q)


def test_limits_and_independent_enable(sim):
    sim.hold()
    sim.command([.01]*5 + [0.]*5)
    sim.command([.02]*5 + [.01]*5)
    assert sim.feed_enabled[:5].all() and not sim.feed_enabled[5:].any()
    sim.command([10.]*10)
    assert np.all(sim.goal <= sim.limits[1])
    for _ in range(50):
        last = sim.target
        sim.advance_reference()
        assert np.max(abs(sim.target-last)) <= .00400001
        assert np.max(abs(sim.velocity)) <= 1.
    with pytest.raises(ValueError):
        sim.command([np.nan]*10)
    with pytest.raises(ValueError):
        sim.command([0.]*9)


def test_single_shoulder_step(sim):
    sim.hold()
    sim.command([-.3]+[0.]*9)
    response = []
    for _ in range(1000):
        sim.step()
        response.append(-sim.q[0])
    assert max(response) < .315
    assert abs(response[-1]-.3) < .001
