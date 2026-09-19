"""Regenerate parity evidence from an explicit TrussMe checkout.

Usage: python scripts/generate_trussme_fixtures.py /path/to/TrussMe
Requires TrussMe's runtime dependencies. No reference checkout is modified.
"""

import json
import math
from pathlib import Path
import subprocess
import sys

reference = Path(sys.argv[1]).resolve()
sys.path.insert(0, str(reference))
import trussme  # noqa: E402
import numpy as np  # noqa: E402
import scipy  # noqa: E402
from tests.helpers import build_reference_truss, build_triangle_truss  # noqa: E402


def finite_or_none(value):
    return float(value) if math.isfinite(value) else None


def record(name, truss):
    truss.analyze()
    # TrussMe's stored reaction is K*u at restrained DOFs. Actual reaction is
    # K*u-f, including applied loads and nodalized self-weight at each support.
    physical_reactions = []
    for joint in truss.joints:
        total_load = np.array(joint.loads, dtype=float)
        total_load[1] -= sum(member.mass / 2 * scipy.constants.g for member in joint.members)
        physical_reactions.append([
            float(joint.reactions[axis] - total_load[axis]) if joint.translation_restricted[axis] else 0.0
            for axis in range(3)
        ])
    return {
        "name": name,
        "model": json.loads(truss.to_json()),
        "expected": {
            "mass": float(truss.mass),
            "deflection": float(truss.deflection),
            "fos_yielding": finite_or_none(truss.fos_yielding),
            "fos_buckling": finite_or_none(truss.fos_buckling),
            "joint_displacements": [list(map(float, j.deflections)) for j in truss.joints],
            "physical_reactions": physical_reactions,
            "member_forces": [float(m.force) for m in truss.members],
            "member_yielding": [finite_or_none(m.fos_yielding) for m in truss.members],
            "member_buckling": [finite_or_none(m.fos_buckling) for m in truss.members],
        },
    }


cases = [record("reference_11_joints", build_reference_truss())]
for name, shape in [
    ("pipe", lambda: trussme.Pipe(r=0.02, t=0.002)),
    ("bar", lambda: trussme.Bar(r=0.012)),
    ("rectangle", lambda: trussme.Square(w=0.02, h=0.04)),
    ("box", lambda: trussme.Box(w=0.03, h=0.05, t=0.002)),
]:
    cases.append(record("triangle_" + name, build_triangle_truss(shape)))

mixed = build_triangle_truss()
for m, material in zip(mixed.members, trussme.MATERIAL_LIBRARY[2:5]):
    m.material = material
mixed.set_load(0, [300.0, -400.0, 500.0])  # Loads directly on restrained DOFs.
cases.append(record("mixed_materials_support_loads", mixed))

space = trussme.Truss()
for xyz in [[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [0.0, 0.0, 2.0]]:
    space.add_pinned_joint(xyz)
top = space.add_free_joint([0.5, 2.0, 0.6])
for i in range(3):
    space.add_member(i, top, trussme.MATERIAL_LIBRARY[i], trussme.Pipe(r=0.02, t=0.002))
space.set_load(top, [1000.0, -5000.0, 800.0])
cases.append(record("space_tripod", space))

out = Path(__file__).resolve().parents[1] / "tests/fixtures/trussme.json"
out.write_text(json.dumps({
    "source": "https://github.com/cmccomb/TrussMe",
    "commit": subprocess.check_output(["git", "-C", str(reference), "rev-parse", "HEAD"], text=True).strip(),
    "numpy_version": np.__version__,
    "scipy_version": scipy.__version__,
    "notes": "Self-weight enabled. TrussMe uses strong-axis inertia. Reactions corrected to K*u-f. Null safety denotes infinity.",
    "cases": cases,
}, indent=2, allow_nan=False) + "\n")
print(f"Wrote {len(cases)} parity cases to {out}")
(out.parent / "trussme-example.trs").write_text((reference / "tests/example.trs").read_text())
