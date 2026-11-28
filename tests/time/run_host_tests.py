"""Host regression runner for the GNSS time-base / origin-bootstrap fixes.

Targets (all Host GCC, no WSL/HAL/RTOS):
  GNSS-TIME-PAIR-01      PPS drain vs RECTIME pairing arithmetic
  GNSS-MAP-ADMIT-01      RECTIME anchor gate + mapping delivery admission
  GNSS-SAMPLE-TTL-01     GNSS 50 ms / IMU 5 ms / other 20 ms event TTL
  GNSS-INS-TTL-01        valid_until contract + source-specific uncertainty bound
  GNSS-DIAG-01           per-condition unmapped counters (six injected failures)
  GNSS-ORIGIN-01         M4 origin authorization TTL/quality path (M4 suite)

It also re-runs the pre-existing time/driver suites so a regression is visible in
the same evidence package. Static source guards pin the production settings that
cannot be observed from a single-threaded Host binary (PPS drain interval) and
prevent the private 20 ms gates from silently returning.

Host results are NOT H723, HIL or flight evidence.
"""
import json
import os
import re
import subprocess
import sys
from pathlib import Path

ROOT = next(p for p in Path(__file__).resolve().parents if (p / 'SConstruct').is_file())
OUT = Path(os.environ.get('FLIGHT_EVIDENCE_DIR', ROOT / 'build/host_time_tests'))
GCC = Path(os.environ.get('FLIGHT_HOST_GCC', r'D:\STM32CubeCLT\mingw64\bin\gcc.exe'))
if not GCC.is_file():
    GCC = Path('gcc')

BASE_INCLUDES = [
    'tests/runtime/stubs', 'middleware/contracts', 'middleware/sensor',
    'middleware/protocol', 'sensor_device/gnss', 'sensor_device/time_base',
    'sensor_device', 'board', 'tests/time',
]
GNSS_COMMON = [
    'tests/time/gnss_host_stubs.c', 'tests/time/gnss_host_fixture.c',
    'tests/time/unicore_frames.c',
    'sensor_device/time_base/systime.c',
    'middleware/protocol/unicore_ascii/unicore_ascii.c',
    'sensor_device/gnss/um982.c',
    'middleware/sensor/calibration/sensor_calibration.c',
    'middleware/sensor/measurement_filter/sensor_filter.c',
    'middleware/sensor/sample_normalization/sensor_sample.c',
    'middleware/sensor/sample_acquisition/sensor_gnss.c',
]
HOST_FLAGS = ['-std=c11', '-Wall', '-Wextra', '-Werror', '-DFLIGHT_HOST_TEST']

TARGETS = [
    {
        'id': 'GNSS-TIME-PAIR-01',
        'sources': GNSS_COMMON + ['tests/time/test_pps_pairing.c'],
        'includes': BASE_INCLUDES,
        'extra_flags': ['-lm'],
    },
    {
        'id': 'GNSS-MAP-ADMIT-01',
        'sources': GNSS_COMMON + ['tests/time/test_gnss_mapping_admit.c'],
        'includes': BASE_INCLUDES,
        'extra_flags': ['-lm'],
    },
    {
        'id': 'GNSS-DIAG-01',
        'sources': GNSS_COMMON + ['tests/time/test_gnss_diag.c'],
        'includes': BASE_INCLUDES,
        'extra_flags': ['-lm'],
    },
    {
        'id': 'GNSS-SAMPLE-TTL-01',
        'sources': GNSS_COMMON + ['tests/time/test_gnss_sample_ttl.c'],
        'includes': BASE_INCLUDES,
        'extra_flags': ['-lm'],
    },
    {
        'id': 'GNSS-INS-TTL-01',
        'sources': ['tests/time/test_gnss_ins_ttl.c'],
        'includes': BASE_INCLUDES,
        'extra_flags': ['-lm'],
    },
    {
        'id': 'GNSS-TIME-02(time_service_existing)',
        'sources': ['sensor_device/time_base/systime.c', 'tests/time/test_time_service.c'],
        'includes': ['middleware/contracts', 'sensor_device/time_base'],
        'extra_flags': [],
    },
    {
        'id': 'GNSS-MAP-02(gnss_outage_existing)',
        'sources': ['sensor_device/time_base/systime.c',
                    'middleware/sensor/calibration/sensor_calibration.c',
                    'middleware/sensor/measurement_filter/sensor_filter.c',
                    'middleware/sensor/sample_normalization/sensor_sample.c',
                    'tests/drivers/test_gnss_outage.c'],
        'includes': ['middleware/contracts', 'sensor_device/time_base', 'sensor_device',
                     'middleware/sensor'],
        'extra_flags': ['-lm'],
    },
    {
        'id': 'UM982-TRANSPORT(existing)',
        'sources': ['tests/drivers/test_um982_transport.c', 'sensor_device/gnss/um982.c',
                    'middleware/protocol/unicore_ascii/unicore_ascii.c'],
        'includes': ['tests/runtime/stubs', 'board', 'sensor_device/gnss',
                     'middleware/protocol', 'middleware/contracts'],
        'extra_flags': ['-lm'],
    },
    {
        'id': 'GNSS-ORIGIN-01(M4 suite)',
        'sources': ['middleware/model/fms/fms_interface.c',
                    'middleware/model/fms/geofence_geometry/geofence_geometry.c',
                    'middleware/model/fms/quad_x4/flight_state_machine/fms.c',
                    'middleware/model/fms/quad_x4/mission_lifecycle/mission_lifecycle.c',
                    'middleware/model/fms/quad_x4/operator_authority/operator_authority.c',
                    'middleware/model/fms/quad_x4/flight_safety/actuation_permit.c',
                    'middleware/model/fms/quad_x4/flight_safety/ground_stop_adapter.c',
                    'middleware/model/fms/quad_x4/flight_safety/fms_safety.c',
                    'middleware/model/fms/quad_x4/flight_policy/quad_x4_fms.c',
                    'middleware/model/fms/quad_x4/flight_policy/quad_x4_product_config.c',
                    'tests/flight_management/test_m4_main.c'],
        'includes': ['middleware/model/fms', 'middleware/model/fms/quad_x4',
                     'middleware/contracts', 'tests/flight_management'],
        'extra_flags': ['-DFLIGHT_HOST_TEST', '-lm'],
    },
]

STATIC_GUARDS = [
    {
        'id': 'F1-PPS-DRAIN-<=2MS',
        'path': 'sensor_device/time_base/systime_rtthread.c',
        'check': lambda text: _pps_drain_ok(text),
    },
    {
        'id': 'F2-ANCHOR-GATE',
        'path': 'middleware/sensor/sample_acquisition/sensor_gnss.c',
        'check': lambda text: ('++gnss_unmapped_reason[SENSOR_GNSS_RECTIME_ACCURACY]' in text
                               and 'GNSS_OBS_MAPPING_MAX_UNCERTAINTY_NS' in text),
    },
    {
        'id': 'F2-DEGRADED-NOT-LOCKED',
        'path': 'middleware/sensor/sample_acquisition/sensor_gnss.c',
        'check': lambda text: ('status->mapping_state != CLOCK_MAPPING_DEGRADED' in text
                               and 'CLOCK_MAPPING_DEGRADED)' in text),
    },
    {
        'id': 'F3-GNSS-TTL-50MS',
        'path': 'middleware/sensor/sample_acquisition/sensor_gnss.c',
        'check': lambda text: '10000.0, GNSS_EVENT_VALIDITY_US' in text,
    },
    {
        'id': 'F3-SAMPLE-TTL-BY-SOURCE',
        'path': 'middleware/sensor/sample_normalization/sensor_sample.c',
        'check': lambda text: 'source_event_validity_us' in text,
    },
    {
        'id': 'F3-HEADER-UNCERTAINTY-BY-SOURCE',
        'path': 'middleware/contracts/contract_checks/algorithm_checks.h',
        'check': lambda text: 'event_time_uncertainty_us <= source_event_uncertainty_limit_us' in text,
    },
    {
        'id': 'F4-FMS-NO-PRIVATE-20MS',
        'path': 'middleware/model/fms/quad_x4/flight_policy/quad_x4_fms.c',
        'check': lambda text: ('>20000' not in text
                               and 'candidate->valid_until_us' in text),
    },
    {
        'id': 'F5-DIAG-OUTPUT',
        'path': 'middleware/sensor/sample_acquisition/sensor_gnss.c',
        'check': lambda text: 'unmapped_reasons' in text,
    },
]


def _pps_drain_ok(text):
    match = re.search(r'#define\s+([A-Z0-9_]*PPS[A-Z0-9_]*DRAIN[A-Z0-9_]*)\s+(\d+)u?', text)
    if match:
        return int(match.group(2)) <= 2
    delays = [int(value) for value in re.findall(r'rt_thread_mdelay\((\d+)\)', text)]
    return bool(delays) and max(delays) <= 2


def run(command, log_path):
    result = subprocess.run([str(part) for part in command], cwd=ROOT, text=True,
                            capture_output=True)
    output = result.stdout + result.stderr
    log_path.write_text(output, encoding='utf-8')
    return result.returncode, output


def parse_counts(output):
    match = re.search(r'(\d+)\s+checks,\s+(\d+)\s+failures', output)
    if not match:
        match = re.search(r'checks=(\d+)\s+failures=(\d+)', output)
    if not match:
        return None, None
    return int(match.group(1)), int(match.group(2))


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    results = {'scope': 'HOST_ONLY (not H723/HIL/flight)',
               'gcc': str(GCC), 'targets': [], 'static_guards': []}
    failures = 0

    for guard in STATIC_GUARDS:
        text = (ROOT / guard['path']).read_text(encoding='utf-8')
        ok = bool(guard['check'](text))
        results['static_guards'].append({'id': guard['id'], 'path': guard['path'],
                                         'pass': ok})
        print(f"[{'PASS' if ok else 'FAIL'}] STATIC {guard['id']} ({guard['path']})")
        if not ok:
            failures += 1

    for target in TARGETS:
        name = target['id'].replace('/', '_').replace('(', '_').replace(')', '')
        exe = OUT / (name + ('.exe' if os.name == 'nt' else ''))
        command = [GCC, *HOST_FLAGS, *target.get('extra_flags', [])]
        command += ['-I' + include for include in target['includes']]
        command += [str(ROOT / source) for source in target['sources']]
        command += ['-o', str(exe)]
        build_code, build_output = run(command, OUT / (name + '_build.log'))
        entry = {'id': target['id'], 'build_command': [str(part) for part in command],
                 'build_exit_code': build_code}
        if build_code != 0:
            entry.update({'run_exit_code': None, 'checks': None, 'failures': None,
                          'pass': False})
            print(f"[FAIL] {target['id']}: build exit {build_code} "
                  f"({OUT / (name + '_build.log')})")
            failures += 1
            results['targets'].append(entry)
            continue
        run_code, run_output = run([exe], OUT / (name + '_test.log'))
        checks, fails = parse_counts(run_output)
        passed = run_code == 0 and fails == 0 and checks is not None
        entry.update({'run_command': [str(exe)], 'run_exit_code': run_code,
                      'checks': checks, 'failures': fails, 'pass': passed})
        print(f"[{'PASS' if passed else 'FAIL'}] {target['id']}: "
              f"{checks} checks, {fails} failures, exit {run_code} "
              f"({OUT / (name + '_test.log')})")
        if not passed:
            failures += 1
        results['targets'].append(entry)

    results['pass'] = failures == 0
    (OUT / 'summary.json').write_text(json.dumps(results, indent=2) + '\n', encoding='utf-8')
    print(f"\nHost time/GNSS suite: {'PASS' if failures == 0 else 'FAIL'} "
          f"({len(TARGETS)} targets, {len(STATIC_GUARDS)} static guards, "
          f"{failures} failing entries)\nlog dir: {OUT}")
    return 0 if failures == 0 else 1


if __name__ == '__main__':
    sys.exit(main())
