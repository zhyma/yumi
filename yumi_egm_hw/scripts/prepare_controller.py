#!/usr/bin/env python3
"""Archive original controller backup, then create an offline EGM derivative. No network IO."""
import argparse
import hashlib
import ipaddress
import json
from pathlib import Path
import shutil
import zipfile


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def prepare(source, destination, pc_ip, templates):
    source, destination = source.resolve(), destination.resolve()
    if not source.is_dir() or destination.exists():
        raise ValueError("source must exist and destination must not exist")
    if source == destination or source in destination.parents:
        raise ValueError("destination must be outside source")
    ipaddress.IPv4Address(pc_ip)
    required = ["SYSPAR/SIO.cfg", "SYSPAR/SYS.cfg", "BACKINFO/version.xml",
                "RAPID/TASK1/PROGMOD/ROS_motion_right.mod",
                "RAPID/TASK2/PROGMOD/ROS_motion_left.mod"]
    for name in required:
        if not (source / name).is_file():
            raise ValueError(f"missing backup file: {name}")
    if "6.12.00.00" not in (source / "BACKINFO/version.xml").read_text(encoding="latin1"):
        raise ValueError("expected RW 6.12.00.00")
    files = sorted(p for p in source.rglob("*") if p.is_file())
    if any(p.is_symlink() for p in source.rglob("*")):
        raise ValueError("backup contains symlinks")
    original = {p.relative_to(source).as_posix(): digest(p) for p in files}
    archive = destination.parent / f"{source.name}_before_{destination.name}.zip"
    # Exclusive create prevents overwriting a prior archival backup.
    with zipfile.ZipFile(archive, "x", compression=zipfile.ZIP_DEFLATED) as z:
        for p in files:
            z.write(p, f"{source.name}/{p.relative_to(source).as_posix()}")
    with zipfile.ZipFile(archive) as z:
        if z.testzip() is not None:
            raise ValueError("backup zip failed CRC validation")
        for name, sha in original.items():
            if hashlib.sha256(z.read(f"{source.name}/{name}")).hexdigest() != sha:
                raise ValueError(f"archive hash mismatch: {name}")
    # Only after ZIP validation create and modify a COPY.
    shutil.copytree(source, destination)
    install = destination / "EGM_INSTALL"
    install.mkdir()
    cfg = (templates / "SIO_EGM.cfg.in").read_text().replace("@PC_IP@", pc_ip)
    (install / "SIO_EGM.cfg").write_text(cfg, encoding="ascii")
    sio = destination / "SYSPAR/SIO.cfg"
    text = sio.read_text(encoding="latin1")
    if '"YUMI_EGM_L"' in text or '"YUMI_EGM_R"' in text:
        raise ValueError("EGM device names already exist")
    insert = cfg.split("COM_TRP:\n", 1)[1].split("#", 1)[0]
    text = text.replace("COM_TRP:\n", "COM_TRP:\n" + insert, 1)
    sio.write_text(text, encoding="latin1")
    template = (templates / "ROS_motion.mod.in").read_text()
    for task, side, arm in [("TASK1", "right", "R"), ("TASK2", "left", "L")]:
        text = template.replace("@SIDE@", side).replace("@ARM@", arm)
        name = f"ROS_motion_{side}.mod"
        (install / name).write_text(text, encoding="ascii")
        (destination / f"RAPID/{task}/PROGMOD/{name}").write_text(text, encoding="ascii")
        (destination / f"HOME/ROS/RWS/{name}").write_text(text, encoding="ascii")
    shutil.copy2(templates / "ROBOTSTUDIO_INSTALL.md", install)
    changes = []
    for name, sha in original.items():
        new = digest(destination / name)
        if new != sha:
            changes.append({"path": name, "before_sha256": sha, "after_sha256": new})
    if any(digest(source / name) != sha for name, sha in original.items()):
        raise ValueError("original backup changed during generation")
    manifest = {"robotware": "6.12.00.00", "pc_ip": pc_ip,
                "original_backup": str(source), "original_zip": str(archive),
                "original_zip_sha256": digest(archive), "changes": changes,
                "validation": "Offline generated; RAPID compilation and real hardware NOT validated"}
    (install / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(json.dumps({"backup_zip": str(archive), "output": str(destination),
                      "changed_files": len(changes), "source_files_verified": len(original)}, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--destination", type=Path, required=True)
    parser.add_argument("--pc-ip", required=True)
    parser.add_argument("--templates", type=Path)
    args = parser.parse_args()
    templates = args.templates or Path(__file__).resolve().parents[1] / "controller"
    if not templates.is_dir():
        from ament_index_python.packages import get_package_share_directory
        templates = Path(get_package_share_directory("yumi_egm_hw")) / "controller"
    prepare(args.source, args.destination, args.pc_ip, templates)


if __name__ == "__main__":
    main()
