"""Collect the Flight source layers and BSP/package build inputs."""
import os
Import('env')
from building import *

objs = []

if GetDepend('FLIGHT_M5_ADVANCED_PLANNER') or os.environ.get('FLIGHT_M5_ADVANCED_PLANNER') == '1':
    if not GetDepend('GUIDANCE_ENABLE'):
        raise RuntimeError('The optional M5 planner requires GUIDANCE_ENABLE')
    env.AppendUnique(CPPDEFINES=['FLIGHT_M5_HOST_PLANNER'])

# Relative child scripts inherit the BSP build variant from PrepareBuilding.
for directory in ('board', 'sensor_device', 'middleware', 'applications'):
    objs.extend(SConscript(os.path.join(directory, 'SConscript')))
objs.extend(SConscript(os.path.join(GetCurrentDir(), 'packages', 'SConscript')))

Return('objs')
