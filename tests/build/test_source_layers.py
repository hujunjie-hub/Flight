from pathlib import Path
import re
import unittest


ROOT = Path(__file__).resolve().parents[2]
INCLUDE = re.compile(r'^\s*#\s*include\s*[<"]([^>"]+)[>"]', re.MULTILINE)
SOURCE_EXTENSIONS = {'.c', '.cpp', '.h', '.hpp'}


class SourceLayerTests(unittest.TestCase):
    def check_includes(self, directory, disallowed, allowed=()):
        violations = []
        for source in sorted((ROOT / directory).rglob('*')):
            if source.suffix not in SOURCE_EXTENSIONS or {'upstream', 'vendor'}.intersection(source.parts):
                continue
            for include in INCLUDE.finditer(source.read_text(encoding='utf-8')):
                header = include[1].replace('\\', '/')
                relative = source.relative_to(ROOT).as_posix()
                if (relative, header) not in allowed and disallowed(header):
                    violations.append(f'{relative} includes {header}')
        self.assertFalse(violations, '\n'.join(violations))

    def test_runtime_uses_ports_for_chip_access(self):
        self.check_includes('applications', lambda header:
            header in {'board.h', 'bmp585.h', 'bmm350.h', 'adis16505.h', 'nmpc.h', 'fms_internal.h'} or
            header.startswith(('drv_', 'drivers/', 'stm32', 'pmu/', 'gnss/', 'time_base/',
                               'outer_loop/', 'inner_loop/', 'flight_state_machine/')),
            # The separately compiled target fixture directly pends a test interrupt.
            allowed={('applications/runtime/runtime_target_validation.c', 'stm32h723xx.h')})

    def test_core_math_is_independent_of_board_and_runtime(self):
        for directory in ('middleware/model', 'middleware/guidance'):
            self.check_includes(directory, lambda header:
                header.startswith(('rtthread', 'rtdevice', 'board', 'drv_', 'drivers/', 'stm32',
                                   'runtime', 'task_', 'sensor_device/')))

    def test_device_drivers_do_not_import_application_tasks(self):
        self.check_includes('sensor_device', lambda header:
            header.startswith(('runtime', 'task_', 'applications/')))

    def test_journals_use_storage_ports_and_neutral_encoding(self):
        self.check_includes('middleware/storage', lambda header:
            header.startswith(('drivers/', 'board', 'mavlink/', 'runtime', 'task_')))


if __name__ == '__main__':
    unittest.main()
