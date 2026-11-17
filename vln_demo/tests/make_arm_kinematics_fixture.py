"""Regenerate the fixture that pins the Python and C++ arm kinematics to the same numbers.

Run after any change to g1_arm_model.json, then rebuild navigation_bridge so that
test_arm_kinematics (C++) checks the outlet's implementation against the new values:
  cd vln_demo && PYTHONPATH=. .venv-codex/bin/python tests/make_arm_kinematics_fixture.py
"""
import json
from pathlib import Path
import numpy as np
from agent_harness.arm_kinematics import ArmModel, JOINTS, MODEL_PATH, SIDES

path = MODEL_PATH.parents[1] / 'test/fixtures/arm_kinematics_cases.json'
path.parent.mkdir(parents=True, exist_ok=True)
rng = np.random.default_rng(20261113)
cases = []
for end_effector in ('rubber_hand', 'dex3', 'inspire_dfq'):
    model = ArmModel.load(end_effector)
    poses = [np.zeros(JOINTS)]
    bent = np.zeros(JOINTS); bent[3], bent[4], bent[6] = 0.35, 0.18, 0.87; bent[10], bent[11], bent[13] = 0.35, -0.18, 0.87
    poses.append(bent)
    live = np.zeros(JOINTS); live[:3] = [-0.097, 0.023, -0.027]
    live[3:10] = [0.115, 0.084, -0.083, 1.353, 0.037, 0.198, 0.143]
    live[10:17] = [0.076, -0.088, 0.148, 1.365, -0.08, 0.21, -0.282]
    poses.append(live)
    chest = np.zeros(JOINTS); chest[5], chest[6] = -1.3, -0.6          # left forearm across the chest
    poses.append(chest)
    together = np.zeros(JOINTS); together[5], together[12] = -0.8, 0.8  # hands meeting in front
    poses.append(together)
    poses += [rng.uniform(model.lower, model.upper) for _ in range(12)]
    for q in poses:
        entry = {'end_effector': end_effector, 'q': [round(float(v), 6) for v in q]}
        q = np.array(entry['q'])
        for side in SIDES:
            arm = model.arm(q, side)
            entry[side] = {name: [float(v) for v in arm[name]] for name in ('shoulder', 'elbow', 'wrist', 'tool', 'tip')}
        entry['clearances'] = {name: float(value) for name, value in model.clearances(q).items()}
        cases.append(entry)
path.write_text(json.dumps({
    'description': 'Arm forward kinematics and body clearances computed by vln_demo/agent_harness/arm_kinematics.py '
                   'from g1_arm_model.json; test_arm_kinematics.cpp and test_arm_kinematics.py must both reproduce them. '
                   'Regenerate with vln_demo/tests/make_arm_kinematics_fixture.py after changing the model file.',
    'cases': cases}, indent=1) + '\n', encoding='utf-8')
print(len(cases), 'cases written to', path)
