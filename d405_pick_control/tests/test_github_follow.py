import numpy as np
import pytest

from capture_sim.github_follow import GithubFollow


def test_github_core_waits_for_both_alignment_and_velocity():
    core = GithubFollow(.08)
    face = np.zeros(3)
    normal = np.array([0., -1., 0.])
    origin = .08 * normal
    for _ in range(20):
        core.step(face, face, normal, .007, origin, [.08, 0., 0.], 1., .02)
    assert core.phase == "MATCH_SPEED"
    for _ in range(13):
        core.step(face, face, normal, .007, origin, face, .95, .02)
    assert core.phase == "VELOCITY_SYNCHRONIZED"
    for _ in range(13):
        result = core.step(face, face, normal, .007, origin, face, 1., .02)
    assert core.phase == "SYNC_READY"
    assert result == pytest.approx(origin)
