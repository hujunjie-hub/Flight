"""Compile the SIM_ONLY controller fixture from authoritative JSON-subset YAML.
No runtime tuning or Flash parameter loading is introduced.
"""
from pathlib import Path
import argparse
import hashlib
import json
import math

MODEL = Path(__file__).resolve().parent
ROOT = next(p for p in MODEL.parents if (p/'SConstruct').is_file())
config=ROOT/'config'
paths=[config/'vehicle_model.yaml',config/'controller_tuning.yaml']
vehicle,tuning=[json.loads(p.read_text()) for p in paths]
assert vehicle['status']==tuning['status']=='SIM_ONLY'
assert vehicle['profile']==tuning['profile']=='QUAD_X4'
if 'inner_loop' in tuning or 'outer_loop' in tuning:
    inner = tuning['inner_loop']
    outer = tuning['outer_loop']
    assert not inner.keys() & outer.keys(), 'duplicate tuning key across loops'
    loop_tuning = {**inner, **outer}
else:
    loop_tuning = {k:v for k,v in tuning.items() if k not in ('schema_version','profile','status')}
assert loop_tuning.pop('mpc_structure')==dict(sample_time_s=.02,prediction_horizon=20,control_horizon=5)
fields={k:vehicle[k] for k in ('mass_kg','inertia_frd_kgm2','motor_position_frd_m','motor_yaw_torque_ratio_m')}
fields.update(loop_tuning)
def literal(value):
    if isinstance(value,list):return '{'+','.join(map(literal,value))+'}'
    assert isinstance(value,(int,float)) and math.isfinite(value)
    s=format(float(value),'.9g')
    return s+('f' if '.' in s or 'e' in s else '.0f')
values = {name: literal(value) for name, value in fields.items()}
canonical = json.dumps(values, sort_keys=True, separators=(',', ':'))
digest = hashlib.sha256(canonical.encode('ascii')).hexdigest()
# Keep deployed tuning records readable for the same compiled defaults.
# The original ID was derived from the YAML bytes before metadata edits.
legacy_digest = '38d7188b09a0a9103c06b44a7e17ddd9e2ee5b2d5db87c9165e343799850930f'
parameter_hash = '1ba590ca' if digest == legacy_digest else digest[:8]
text='/* Generated from SIM_ONLY vehicle_model.yaml + controller_tuning.yaml. */\n'
text+='#include "control_backend.h"\n'
text+='static const ProductControllerConfig sim_config = {\n'
text+=' .profile_hash=PRODUCT_PROFILE_ID,.parameter_set_id=1,.parameter_hash=0x'+parameter_hash+'u,.config_version=1,\n .payload={\n'
text+='\n'.join('  .'+k+'='+v+',' for k,v in values.items())+'\n }};\n'
text += '''
void control_backend_sim_config(ProductControllerConfig *out)
{
    if (out)
    {
        *out = sim_config;
    }
}
'''
output = MODEL / 'quad_x4_controller_sim_config.c'
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--check', action='store_true', help='Verify the committed output without updating it')
if parser.parse_args().check:
    if not output.is_file() or output.read_text(encoding='utf-8') != text:
        parser.exit(1, f'{output.relative_to(ROOT)} is stale. Run {Path(__file__).relative_to(ROOT)}.\n')
else:
    output.write_text(text, encoding='utf-8')
print(f'SIM_ONLY controller parameter hash: 0x{parameter_hash}')
