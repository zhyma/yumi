#!/usr/bin/env python3
"""Prepare a reversible TCP/EGM overlay for the YuMi RW6.12 backup, offline."""
import argparse
import hashlib
import ipaddress
import json
from pathlib import Path
import re
import shutil
import zipfile

# Only transform the reviewed PROGMOD files, never the older HOME examples.
# A different RAPID revision needs a fresh review before merging its TCP code.
PROGRAMS = {
    "RAPID/TASK1/PROGMOD/ROS_motion_right.mod":
        "4e54ee1b8b974cec82989770aff9775ed68a155369808fba15b86b87c32e3b22",
    "RAPID/TASK2/PROGMOD/ROS_motion_left.mod":
        "bc1f7c6be5e6a0b3e9517bc7f0b530a692cdd1c9dfc180b0f291906d232f0df3",
    "RAPID/TASK3/PROGMOD/ROS_stateServer.mod":
        "a6c8a3c0b94338f405cbda4d70917c25ec2fbbe1a0deff1c991f6c7b19616284",
}


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def render_program(path, templates):
    """Keep the controller's TCP protocol, license, and task-specific joint mapping."""
    source = path.read_text(encoding="ascii")
    server = path.name == "ROS_stateServer.mod"
    side = path.stem.removeprefix("ROS_motion_")
    entry = "main" if server else f"main_{side}"
    header, body = source.split(f"PROC {entry}()", 1)
    mode = (templates / "mode.inc.in").read_text()
    mode = mode.replace("@INDEX@", "3" if server else {"right": "1", "left": "2"}[side])
    mode = mode.replace("@BEFORE_CHOICE@", "        yumiPrompt selected;" if server else "")
    mode = mode.replace("@AFTER_CHOICE@", "" if server else "        selected := yumiRequest;")
    if server:
        template = (templates / "ROS_stateServer.mod.in").read_text()
        send = body[body.index("LOCAL PROC send_joints()"):body.index("ENDMODULE")]
        template = template.replace("@SEND_JOINTS@", send.rstrip())
    else:
        template = (templates / "ROS_motion.mod.in").read_text()
        # The old ExitCycle restarts just one participant. Propagate faults instead.
        tcp = "LOCAL PROC yumiRunTCP()" + body[:body.index("LOCAL PROC abort_trajectory()")]
        tcp = tcp.replace("    abort_trajectory;", "    RAISE;")
        tcp += body[body.index("LOCAL PROC clear_path()"):body.index("!LOCAL TRAP")]
        template = template.replace("@TCP_ROUTINES@", tcp.rstrip())
        template = template.replace("@SIDE@", side).replace("@ARM@", side[0].upper())
    text = template.replace("@HEADER@", header.rstrip()).replace("@MODE@", mode.rstrip())
    if re.search(r"@[A-Z_]+@", text) or "ExitCycle;" in text:
        raise ValueError(f"invalid control flow or unresolved placeholder in {path.name}")
    return text.replace("\n", "\r\n").encode("ascii")


def prepare(source, destination, pc_ip, templates):
    source, destination = source.resolve(), destination.resolve()
    if not source.is_dir() or destination.exists():
        raise ValueError("source must exist and destination must not exist")
    if source == destination or source in destination.parents:
        raise ValueError("destination must be outside source")
    ipaddress.IPv4Address(pc_ip)
    required = ["SYSPAR/SIO.cfg", "SYSPAR/SYS.cfg", "BACKINFO/version.xml", *PROGRAMS]
    for name in required:
        if not (source / name).is_file():
            raise ValueError(f"missing backup file: {name}")
    if "6.12.00.00" not in (source / "BACKINFO/version.xml").read_text(encoding="latin1"):
        raise ValueError("expected RW 6.12.00.00")
    files = sorted(p for p in source.rglob("*") if p.is_file())
    if any(p.is_symlink() for p in source.rglob("*")):
        raise ValueError("backup contains symlinks")
    original = {p.relative_to(source).as_posix(): digest(p) for p in files}
    for name, sha in PROGRAMS.items():
        if original[name] != sha:
            raise ValueError(f"unexpected TCP program revision, review before merging: {name}")
    programs = {name: render_program(source / name, templates) for name in PROGRAMS}
    cfg = (templates / "SIO_EGM.cfg.in").read_text().replace("@PC_IP@", pc_ip)
    sio = (source / "SYSPAR/SIO.cfg").read_bytes()
    if sio.count(b"COM_TRP:") != 1 or b'"YUMI_EGM_' in sio.upper():
        raise ValueError("expected one COM_TRP section without existing EGM device names")
    newline = b"\r\n" if b"\r\n" in sio else b"\n"
    insert = cfg.split("COM_TRP:\n", 1)[1].split("#", 1)[0].strip("\n")
    insert = insert.encode("ascii").replace(b"\n", newline)
    sio = sio.replace(b"COM_TRP:", b"COM_TRP:" + newline + insert, 1)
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
    (install / "SIO_EGM.cfg").write_text(cfg, encoding="ascii")
    (destination / "SYSPAR/SIO.cfg").write_bytes(sio)
    for relative, program in programs.items():
        name = Path(relative).name
        (install / name).write_bytes(program)
        (destination / relative).write_bytes(program)
        (destination / "HOME/ROS/RWS" / name).write_bytes(program)
    shutil.copy2(templates / "ROBOTSTUDIO_INSTALL.md", install)
    changes = []
    for name, sha in original.items():
        new = digest(destination / name)
        if new != sha:
            changes.append({"path": name, "before_sha256": sha, "after_sha256": new})
    if any(digest(source / name) != sha for name, sha in original.items()):
        raise ValueError("original backup changed during generation")
    manifest = {"robotware": "6.12.00.00", "pc_ip": pc_ip, "modes": ["RWS/TCP", "EGM"],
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
