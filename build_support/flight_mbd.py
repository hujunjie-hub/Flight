"""Load the optional, host-verified Simulink bundle for a Flight build."""

from hashlib import sha256
import json
from pathlib import Path, PurePosixPath


# Each generated adapter keeps the owning task's C interface. Shared
# native functions stay in their original translation units.
PORTS = {
    'land_detector': ('FlightManagement', None, 'FLIGHT_MBD_LAND_DETECTOR'),
    'operator_authority': ('FlightManagement', None, 'FLIGHT_MBD_OPERATOR_AUTHORITY'),
    'x4_allocation': ('Control', 'control/inner_loop/quad_x4/control_allocation/control_allocation.c', None),
    'rate_adrc': ('Control', 'control/inner_loop/quad_x4/attitude_rate_control/rate_adrc.c', None),
    'control_reference': ('Control', None, 'FLIGHT_MBD_CONTROL_REFERENCE'),
}


class MbdBundle:
    def __init__(self, folder, firmware):
        self.root = Path(folder).resolve()
        data = json.loads((self.root / 'bundle.json').read_text(encoding='utf-8'))
        self.ports = data['ports']
        self.runtime = data['runtime']
        inventory = data['files']
        if data['schema'] != 1 or not self.ports or self.ports.keys() - PORTS.keys():
            raise ValueError('Unsupported Flight MBD bundle or port')
        sources = set(self.runtime)
        for name, files in self.ports.items():
            if not files or any(not path.startswith(f'flight_ports/{name}/') for path in files):
                raise ValueError(f'Invalid MBD source list for {name}')
            sources.update(files)
        if sources - inventory.keys() or any(not path.endswith('.c') for path in sources):
            raise ValueError('Incomplete MBD bundle source inventory')
        firmware = Path(firmware).resolve()
        for relative, digest in data['firmware_files'].items():
            reference = (firmware / relative).resolve()
            if (not relative.startswith('middleware/model/') or not reference.is_relative_to(firmware)
                    or sha256(reference.read_text(encoding='utf-8-sig').encode('utf-8')).hexdigest() != digest):
                raise ValueError(f'Firmware reference changed; rerun MBD parity: {relative}')
        for relative, digest in inventory.items():
            path = PurePosixPath(relative)
            source = (self.root / relative).resolve()
            if (len(path.parts) != 3 or path.parts[0] != 'flight_ports'
                    or path.parts[1] not in self.ports or path.suffix not in {'.c', '.h'}
                    or not source.is_relative_to(self.root)
                    or sha256(source.read_bytes()).hexdigest() != digest):
                raise ValueError(f'MBD bundle file failed verification: {relative}')

    def select(self, group, sources):
        sources = list(sources)
        generated = []
        defines = []
        for port, files in self.ports.items():
            owner, replaced, define = PORTS[port]
            if owner != group:
                continue
            if replaced:
                sources.remove(replaced)
            if define:
                defines.append(define)
            generated.extend(files)
        return sources, generated, defines
