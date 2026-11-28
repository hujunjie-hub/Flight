"""Sync QGroundControl's FlightVehicleModelCatalog vehicle specs from the Flight model.

Flight is the single source of truth for the synthetic QUAD_X4 airframe
(`config/vehicle_model.yaml`). QGC's parameter-center digital-twin panel renders
mass, inertia, wheelbase, thrust and motor count, so those derived values are
synced into the profile entry of the QGC catalog resource.

    python tools/sync_qgc_vehicle_specs.py --catalog ../Flight_GroundControl/src/FirmwarePlugin/Flight/FlightVehicleModelCatalog.json
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
VEHICLE_MODEL = ROOT / "config/vehicle_model.yaml"
DEFAULT_CATALOG_CANDIDATES = (
    ROOT.parent / "Flight_GroundControl/src/FirmwarePlugin/Flight/FlightVehicleModelCatalog.json",
    ROOT.parent / "FMT_GroundControl/src/FirmwarePlugin/Flight/FlightVehicleModelCatalog.json",
)


def _resolve_catalog(arguments: argparse.Namespace) -> Path:
    if arguments.catalog is not None:
        return arguments.catalog
    for candidate in DEFAULT_CATALOG_CANDIDATES:
        if candidate.is_file():
            return candidate
    raise SystemExit("QGC FlightVehicleModelCatalog.json not found; pass --catalog")


def _load_vehicle_model() -> dict:
    # The committed file uses the .yaml suffix but is a JSON document.
    return json.loads(VEHICLE_MODEL.read_text(encoding="utf-8"))


def _derive_specs(vehicle_model: dict, profile: dict) -> dict:
    mass_kg = float(vehicle_model["mass_kg"])
    inertia = [float(value) for value in vehicle_model["inertia_frd_kgm2"]]
    inertia_diag = [inertia[0], inertia[4], inertia[8]]
    motors = vehicle_model["motor_position_frd_m"]
    motor_count = len(motors)
    arm_length_m = max(math.hypot(float(position[0]), float(position[1])) for position in motors)
    wheelbase_m = 2.0 * arm_length_m
    motor_max_thrust_n = [float(value) for value in vehicle_model["motor_max_thrust_n"]]
    max_thrust_total_n = sum(motor_max_thrust_n)
    return {
        "source": "config/vehicle_model.yaml",
        "displayName": "多旋翼 · X 型四轴",
        "vehicleFamily": profile.get("vehicleFamily", "MULTIROTOR"),
        "massKg": mass_kg,
        "inertiaDiagKgm2": inertia_diag,
        "motorCount": motor_count,
        "armLengthM": round(arm_length_m, 6),
        "wheelbaseM": round(wheelbase_m, 6),
        "motorMaxThrustN": max(motor_max_thrust_n) if motor_max_thrust_n else 0.0,
        "maxThrustTotalN": round(max_thrust_total_n, 6),
        "maxThrustKgf": round(max_thrust_total_n / 9.80665, 6),
    }


def _insert_specs(profile: dict, specs: dict) -> dict:
    ordered: dict = {}
    inserted = False
    for key, value in profile.items():
        if key == "vehicleSpecs":
            continue
        ordered[key] = value
        if key == "hardwareThrustCurve":
            ordered["vehicleSpecs"] = specs
            inserted = True
    if not inserted:
        ordered["vehicleSpecs"] = specs
    return ordered


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--catalog", type=Path, default=None,
                        help="QGC FlightVehicleModelCatalog.json path (default: sibling repo)")
    arguments = parser.parse_args()

    catalog_path = _resolve_catalog(arguments)
    catalog = json.loads(catalog_path.read_text(encoding="utf-8"))
    if catalog.get("schema_version") != 2:
        raise SystemExit(f"unsupported QGC catalog schema: {catalog.get('schema_version')!r}")

    vehicle_model = _load_vehicle_model()
    profile_id = vehicle_model.get("profile", "")
    profiles = catalog.get("profiles", [])
    for index, profile in enumerate(profiles):
        if profile.get("id") != profile_id:
            continue
        specs = _derive_specs(vehicle_model, profile)
        profiles[index] = _insert_specs(profile, specs)
        catalog_path.write_text(
            json.dumps(catalog, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        print(f"synced vehicleSpecs for {profile_id} from {VEHICLE_MODEL.name} into {catalog_path}")
        return
    raise SystemExit(f"QGC catalog has no profile {profile_id!r}")


if __name__ == "__main__":
    main()
