"""Derive the single IMU-to-CG lever arm from config/vehicle_model.yaml.

spec/05 section 9: the KF-GINS nominal state is the IMU measurement centre and
the public navigation state is the centre of gravity, so the lever arm l_c must
be generated from the vehicle model instead of being hand-copied into a second
YAML or a source file. vehicle_model.yaml uses the CG as its body-frame origin,
so l_c = -imu_position_frd_m.

The generated header is committed because the firmware build has no Python
step. Re-run this script after changing the vehicle model.
"""
from pathlib import Path
import json

MODEL = Path(__file__).resolve().parent
ROOT = next(p for p in MODEL.parents if (p / 'SConstruct').is_file())
OUTPUT = MODEL.parent / 'quad_x4_estimator_geometry.h'

vehicle = json.loads((ROOT / 'config' / 'vehicle_model.yaml').read_text(encoding='utf-8'))
assert vehicle['status'] == 'SIM_ONLY', 'the SIM_ONLY vehicle model is the only estimator fixture'
position = vehicle['imu_position_frd_m']
assert len(position) == 3 and all(isinstance(v, (int, float)) for v in position)
lever = [-float(v) for v in position]


def literal(value):
    value = 0.0 if value == 0.0 else value  # avoid a distracting -0.0f
    text = format(value, '.9g')
    return text + ('f' if '.' in text or 'e' in text else '.0f')


text = '/* Generated from config/vehicle_model.yaml. Do not edit. */\n'
text += '#pragma once\n\n'
text += '/* IMU measurement centre -> CG in body FRD: l_c = -imu_position_frd_m. */\n'
for axis, name in enumerate(('X', 'Y', 'Z')):
    text += f'#define QUAD_X4_IMU_TO_CG_FRD_M_{name} {literal(lever[axis])}\n'
OUTPUT.write_text(text, encoding='utf-8')
print(f'wrote {OUTPUT.relative_to(ROOT)}: l_c = {lever}')
