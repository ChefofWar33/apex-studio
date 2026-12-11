"""Validate a copied Apex library, update its paths and preserve working vehicles."""
import argparse
import hashlib
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from apex_ai import v5_vehicle as vehicles
from apex_ai.v5_vehicle_saves import save_values


def rebased(value, mappings):
    if isinstance(value, str):
        candidate = value.replace("/", "\\")
        for old, new in mappings:
            if candidate.casefold() == old.casefold():
                return new
            if candidate.casefold().startswith(old.casefold() + "\\"):
                return new + candidate[len(old):]
        return value
    if isinstance(value, list):
        return [rebased(item, mappings) for item in value]
    if isinstance(value, dict):
        return {rebased(key, mappings): rebased(item, mappings) for key, item in value.items()}
    return value


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").digest()


def migrate(previous, installed, data, working):
    old_data = previous / "data"
    mappings = [(str(old_data), str(data)), (str(previous), str(installed))]
    files = 0
    for path in sorted(old_data.rglob("*")):
        if not path.is_file() or path.name == "setup.log":
            continue
        output = data / path.relative_to(old_data)
        if digest(path) != digest(output):
            raise RuntimeError(f"Copied data differs from the source: {path}")
        if path.suffix.lower() == ".json":
            try:
                record = json.loads(path.read_bytes())
            except (UnicodeError, ValueError):
                pass
            else:
                relocated = rebased(record, mappings)
                if relocated != record:
                    vehicles.atomic_json(output, relocated)
                    if json.loads(output.read_bytes()) != relocated:
                        raise RuntimeError(f"Relocated data failed verification: {output}")
        files += 1
    configuration = json.loads((data / "settings.json").read_bytes())
    reference = configuration.get("demonstration_file")
    if reference and not Path(reference).is_file():
        raise RuntimeError(f"The selected reference lap is missing: {reference}")
    for session in data.glob("sessions/*/session.json"):
        session_data = json.loads(session.read_bytes())
        for lap in session_data.get("laps", ()):
            old_path = rebased(lap["file"], [(str(data), str(old_data))])
            if Path(old_path).is_file() and not Path(lap["file"]).is_file():
                raise RuntimeError(f"A retained lap could not be relocated: {lap['file']}")

    saved = []
    if working:
        vehicles.VEHICLES = working
        for path in sorted(working.glob("*/online_limits.json")):
            metadata = json.loads((path.parent / "profile.json").read_bytes())
            car = tuple(metadata[field] for field in ("ordinal", "pi", "drivetrain"))
            current = vehicles.load_profile(*car)
            persistent = vehicles.PERSISTENT_VEHICLES / current["key"]
            active_path = persistent / "active_values.json"
            active = {}
            if active_path.is_file():
                identifier = json.loads(active_path.read_bytes()).get("id", "")
                preset = persistent / "saved_values" / f"{identifier}.json"
                if preset.is_file():
                    active = json.loads(preset.read_bytes())
            if (active.get("profile", {}).get("shift") == current["shift"]
                    and active.get("profile", {}).get("values") == current["values"]
                    and active.get("limits", {}).get("revision") == current["learning_revision"]):
                continue
            entry = save_values(car, "Migrated working learning")
            output = persistent / "saved_values" / (entry["id"] + ".json")
            if json.loads(output.read_bytes())["profile"]["shift"] != current["shift"]:
                raise RuntimeError(f"Vehicle learning failed verification: {current['key']}")
            saved.append(current["key"])
    print(json.dumps(dict(verified_data_files=files, migrated_working_profiles=saved,
                          reference_laps=len(list(data.glob("laps/reference/*.csv"))),
                          apex_recordings=len(list(data.glob("laps/apex/*.csv"))))))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("previous", type=Path)
    parser.add_argument("installed", type=Path)
    parser.add_argument("data", type=Path)
    parser.add_argument("--working-vehicles", type=Path)
    args = parser.parse_args()
    migrate(args.previous.resolve(), args.installed.resolve(), args.data.resolve(), args.working_vehicles)
