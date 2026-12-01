#!/usr/bin/env python3
"""Verify the compensation chain against URDF's origin-then-motion convention."""
import argparse
from pathlib import Path

import PyKDL
import numpy as np

from base_compensator import Compensator, chain_between, frame_from, parse_urdf


def direct_urdf(joints, tip, positions):
    if tip == 'world':
        return PyKDL.Frame.Identity()
    name, parent, xyz, rpy, axis, kind = joints[tip]
    frame = direct_urdf(joints, parent, positions) * frame_from(xyz, rpy)
    if kind == 'fixed':
        return frame
    vector = PyKDL.Vector(*axis)
    if kind == 'prismatic':
        return frame * PyKDL.Frame(vector * positions[name])
    return frame * PyKDL.Frame(PyKDL.Rotation.Rot(vector, positions[name]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('urdf', type=Path, nargs='+')
    rng = np.random.default_rng(13)
    for filename in parser.parse_args().urdf:
        joints = parse_urdf(filename.read_text())
        platform, platform_names = chain_between(joints, 'world', 'base_link')
        arm, arm_names = chain_between(joints, 'base_link', 'tool0')
        platform_fk = PyKDL.ChainFkSolverPos_recursive(platform)
        arm_fk = PyKDL.ChainFkSolverPos_recursive(arm)
        for position in rng.uniform(-.3, .3, (24, 9)):
            actual = (Compensator.fk(None, platform_fk, 3, position[:3]) *
                      Compensator.fk(None, arm_fk, 6, position[3:]))
            expected = direct_urdf(joints, 'tool0', dict(zip(platform_names+arm_names, position)))
            delta = PyKDL.diff(expected, actual)
            assert delta.vel.Norm() < 1e-10 and delta.rot.Norm() < 1e-10, (filename, delta)
        print(f'{filename.name}: 24 URDF/KDL pose comparisons passed')


if __name__ == '__main__':
    main()
