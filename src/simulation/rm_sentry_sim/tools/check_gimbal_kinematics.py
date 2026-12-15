#!/usr/bin/env python3
"""Compare ideal linkage geometry to 16 source Isaac endpoint samples."""
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from gimbal_kinematics import GimbalKinematics

reference = Path(__file__).resolve().parents[1] / 'gimbal_preview/gimbal_reference_samples.json'
ref = json.loads(reference.read_text())
model = GimbalKinematics()
max_position = max_rotation = max_closure = 0.0
for sample in ref['samples']:
    transforms = model.solve(sample['yaw_output_deg'], sample['fold_deg'], sample['elevation_deg'],
                             motor_yaw=sample['yaw_input_deg'], enforce_limits=False)
    positions = model.origin_positions(transforms)
    max_closure = max(max_closure, max(model.joint_residuals(transforms).values()))
    for index, body in enumerate(ref['body_order']):
        max_position = max(max_position, float(np.linalg.norm(positions[body] - sample['positions_m'][index])))
        w,x,y,z = sample['quaternions_wxyz'][index]
        actual = Rotation.from_quat([x,y,z,w])
        ideal = Rotation.from_matrix(transforms[body][:3,:3])
        max_rotation = max(max_rotation, (ideal.inv() * actual).magnitude())
print(f"Samples: {len(ref['samples'])}, bodies: {len(ref['body_order'])}")
print(f'Max source position difference: {max_position*1000:.6f} mm')
print(f'Max source orientation difference: {np.degrees(max_rotation):.6f} deg')
print(f'Max ideal joint closure residual: {max_closure*1000:.9f} mm')
if max_position > 0.0001 or np.degrees(max_rotation) > 0.1 or max_closure > 1e-6:
    raise SystemExit('FAIL: exceeds preliminary geometry comparison thresholds')
print('PASS: ideal linkage matches the 16 provided simulation endpoints within preliminary thresholds')
