import os
import re
import sys
import rtconfig
from build_support.check_rtt_package_tree import missing_generated_metadata

RTT_ROOT = os.getenv('RTT_ROOT') or 'rt-thread'

sys.path = sys.path + [os.path.join(RTT_ROOT, 'tools')]
try:
    from building import *
except ImportError:
    print('Cannot load RT-Thread build tools. Check RTT_ROOT.')
    print(RTT_ROOT)
    exit(-1)

def bsp_pkg_check():
    # Validate package revisions before PrepareBuilding loads the root
    # SConscript, which requires packages/SConscript to exist.
    missing = missing_generated_metadata(os.path.abspath("."))
    if missing:
        print("\n===============================================================================")
        print("RT-Thread locked package tree is missing or does not match the build lock:")
        for path in missing:
            print("  - " + path)
        print("Run: python tools/bootstrap_rtt_packages.py")
        print("===============================================================================")
        exit(1)

bsp_pkg_check()

TARGET = 'Flight.' + rtconfig.TARGET_EXT

DefaultEnvironment(tools=[])
env = Environment(tools = ['mingw'],
    AS = rtconfig.AS, ASFLAGS = rtconfig.AFLAGS,
    CC = rtconfig.CC, CFLAGS = rtconfig.CFLAGS,
    AR = rtconfig.AR, ARFLAGS = '-rc',
    CXX = rtconfig.CXX, CXXFLAGS = rtconfig.CXXFLAGS,
    LINK = rtconfig.LINK, LINKFLAGS = rtconfig.LFLAGS)
env.PrependENVPath('PATH', rtconfig.EXEC_PATH)
if 'SOURCE_DATE_EPOCH' in os.environ:
    env['ENV']['SOURCE_DATE_EPOCH'] = os.environ['SOURCE_DATE_EPOCH']

# Bench acceptance image opt-ins. Each env var is independent and only the
# explicit FLIGHT_BENCH_* variable defines its macro; a plain product build
# defines none of them, so the compiled behaviour is unchanged. The defines
# are appended to the global environment before PrepareBuilding() so every
# SConscript group (FlightApplication, FlightManagement, Control, Guidance,
# ActuatorOutput, FlightSensors, ...) sees them, matching how board/SConscript
# adds STM32H723xx.
bench_closed_loop = os.environ.get('FLIGHT_BENCH_CLOSED_LOOP') == '1'
bench_real_adapter = os.environ.get('FLIGHT_BENCH_DSHOT_REAL_ADAPTER') == '1'
bench_stop_waveform = os.environ.get('FLIGHT_BENCH_DSHOT_STOP_WAVEFORM') == '1'
if (bench_real_adapter or bench_stop_waveform) and not bench_closed_loop:
    raise RuntimeError('DShot acceptance requires FLIGHT_BENCH_CLOSED_LOOP=1')
if bench_real_adapter and bench_stop_waveform:
    raise RuntimeError('Select one DShot bench mode')
if bench_closed_loop:
    env.AppendUnique(CPPDEFINES=['FLIGHT_BENCH_CLOSED_LOOP'])
    env.AppendUnique(CPPDEFINES=['FLIGHT_BENCH_DSHOT_REAL_ADAPTER' if bench_real_adapter
                                 else 'FLIGHT_BENCH_ACTUATOR_DRYRUN'])
if bench_stop_waveform:
    env.AppendUnique(CPPDEFINES=['FLIGHT_BENCH_DSHOT_STOP_WAVEFORM'])
if os.environ.get('FLIGHT_BENCH_CPU_PROBE') == '1':
    # Idle scheduler intervals and ISR cycles, installed from main().
    env.AppendUnique(CPPDEFINES=['FLIGHT_BENCH_CPU_PROBE'])
if os.environ.get('FLIGHT_BENCH_MOUNT_ALIGN') == '1':
    # Measured bench IMU/mag mounting rotation; identity when undefined.
    env.AppendUnique(CPPDEFINES=['FLIGHT_BENCH_MOUNT_ALIGN'])

if rtconfig.PLATFORM in ['iccarm']:
    env.Replace(CCCOM = ['$CC $CFLAGS $CPPFLAGS $_CPPDEFFLAGS $_CPPINCFLAGS -o $TARGET $SOURCES'])
    env.Replace(ARFLAGS = [''])
    env.Replace(LINKCOM = env["LINKCOM"] + ' --map Flight.map')

Export('env')
Export('RTT_ROOT')
Export('rtconfig')

SDK_ROOT = os.path.abspath('./')

if os.path.exists(SDK_ROOT + '/libraries'):
    libraries_path_prefix = SDK_ROOT + '/libraries'
else:
    libraries_path_prefix = os.path.dirname(SDK_ROOT) + '/libraries'

# prepare building environment
objs = PrepareBuilding(env, RTT_ROOT, has_libcpu=False)

rtconfig.BSP_LIBRARY_TYPE = None

# include drivers
objs.extend(SConscript(os.path.join(libraries_path_prefix, 'HAL_Drivers', 'SConscript'),variant_dir='build/libraries/HAL_Drivers', duplicate=0))

# Keep the RTOS, Flight task owners, models and HIL stream at the default -O2.
if rtconfig.PLATFORM == 'gcc' and rtconfig.BUILD == 'release':
    size_optimized_groups = {
        'STM32H7-HAL', 'Finsh', 'UTest', 'Utilities', 'FlightBoardServices',
        'NorFlashStorage', 'SdmmcStorage', 'MavlinkProtocol', 'GnssProtocols',
        'FlightLogger', 'FlightNorLog',
    }
    for group in Projects:
        if group['name'] in size_optimized_groups:
            group['LOCAL_CFLAGS'] = group.get('LOCAL_CFLAGS', '') + ' -Os'

# The link step emits three artifacts: the ELF image plus the linker map and
# the raw binary produced by the post action. Register all of them on the
# program node so they are rebuilt when missing and dropped by 'scons -c',
# keeping every output under the single 'Flight.*' name.
# Both vendor assembly files have no enum parameters or storage.
def enum_neutral_assembly(target, source, env):
    from pathlib import Path
    original = Path(source[0].abspath).read_bytes()
    neutral, replacements = re.subn(
        rb'(?m)^([ \t]*\.eabi_attribute[ \t]+26,[ \t]*)2\b', rb'\g<1>0',
        original)
    if replacements != 1:
        raise RuntimeError('Review changed enum attribute in ' + str(source[0]))
    Path(target[0].abspath).write_bytes(neutral)
    return 0

def flight_outputs(target, source, env):
    enum_neutral_inputs = {
        'startup_stm32h723xx.o': 'h723_reset_enum_neutral',
        'context_gcc.o': 'cortex_m7_context_enum_neutral',
    }
    if rtconfig.PLATFORM == 'gcc':
        for index, obj in enumerate(source):
            object_path = str(obj).replace('\\', '/')
            label = enum_neutral_inputs.get(os.path.basename(object_path))
            if not label:
                continue
            if label.startswith('cortex_m7') and '/cortex-m7/' not in object_path:
                continue
            patched = env.Command('build/' + label + '.S',
                                  obj.sources[0].srcnode(), enum_neutral_assembly)
            source[index] = env.Object('build/' + label + '.o', patched)[0]
    return target + [env.File('Flight.bin'), env.File('Flight.map')], source

env.Append(PROGEMITTER=[flight_outputs])
if rtconfig.PLATFORM == 'gcc':
    env.Depends(TARGET, 'board/linker_scripts/link.lds')

# make a building
DoBuilding(TARGET, objs)
