"""Offline generation and protocol checks. These do not run a RAPID controller."""
import importlib.util
import itertools
import json
from pathlib import Path
import re
import zipfile

import pytest

PACKAGE = Path(__file__).resolve().parents[1]
TEMPLATES = PACKAGE / 'controller'
BACKUP = PACKAGE.parents[1] / 'yumi-6.12rws_20260706-test'
spec = importlib.util.spec_from_file_location('prepare_controller', PACKAGE / 'scripts/prepare_controller.py')
controller = importlib.util.module_from_spec(spec)
spec.loader.exec_module(controller)


@pytest.fixture
def programs(tmp_path):
    """Exercise the renderer even in a checkout without the private ABB backup."""
    result = []
    for relative, entry in zip(controller.PROGRAMS, ('main_right', 'main_left', 'main')):
        path = tmp_path / Path(relative).name
        if entry == 'main':
            body = 'ENDPROC\nLOCAL PROC send_joints()\nENDPROC'
        else:
            body = ('ERROR\n    abort_trajectory;\nENDPROC\n'
                    'LOCAL PROC abort_trajectory()\n    ExitCycle;\nENDPROC\n'
                    'LOCAL PROC clear_path()\nENDPROC\n!LOCAL TRAP')
        path.write_text(f'MODULE {path.stem}\nPROC {entry}()\n{body}\nENDMODULE\n')
        result.append(controller.render_program(path, TEMPLATES).decode('ascii').replace('\r\n', '\n'))
    return result


def test_one_menu_and_exclusive_routing(programs):
    right, left, server = programs
    assert ''.join(programs).count('TPReadFK ') == 1
    assert '"RWS/TCP","EGM",stEmpty,stEmpty,"Cancel"\\MaxTime:=60\\BreakFlag:=reason' in server
    assert 'IF reason = 0 AND (answer = yumiTCP OR answer = yumiEGM) THEN' in server
    assert server.index('SocketClose server_socket') < server.index('yumiSelect selected;')
    assert server.index('IF selected = yumiTCP THEN', server.index('PROC main()')) < server.index('ROS_init_socket')
    assert server.index('send_joints;') < server.index('ELSEIF selected = yumiEGM THEN')
    for arm, side in ((right, 'R'), (left, 'L')):
        assert f'EGMSetupUC ROB_{side},yumi_egm_id,"default","YUMI_EGM_{side}"' in arm
        assert arm.index('EGMReset ') < arm.index('yumiSelect selected;') < arm.index('MoveAbsJ ')
        assert re.search(r'IF selected = yumiTCP THEN\s+yumiRunTCP;\s+'
                         r'ELSEIF selected = yumiEGM THEN\s+yumiRunEGM;\s+ENDIF\s+yumiHold;', arm)


def test_shared_barriers_and_fresh_votes(programs):
    for index, code in enumerate(programs, 1):
        assert 'PERS tasks yumiTasks{3} := [["T_ROB_R"],["T_ROB_L"],["ROS_StateServer"]];' in code
        assert code.count('WaitSyncTask yumi') == 4
        sequence = [
            'selected := 0;', 'yumiRequest := 0;', 'yumiAck := [0,0,0];',
            'WaitSyncTask yumiCleared,', f'yumiAck{{{index}}} := -1;', 'WaitSyncTask yumiReady,',
            *(['yumiPrompt selected;'] if index == 3 else []),
            'WaitSyncTask yumiChosen,',
            *(['selected := yumiRequest;'] if index != 3 else []),
            f'yumiAck{{{index}}} := selected;', 'WaitSyncTask yumiChecked,',
            'selected <> yumiTCP AND selected <> yumiEGM',
            'yumiAck{1} <> selected OR yumiAck{2} <> selected OR yumiAck{3} <> selected',
            'yumiHold;',
        ]
        offsets = [code.index(item, code.index("LOCAL PROC yumiSelect")) for item in sequence]
        assert offsets == sorted(offsets)
        assert 'WHILE TRUE DO\n            Stop;\n        ENDWHILE' in code
        assert 'ExitCycle;' not in code


def test_selection_model():
    # Model the four barriers above. A deselected task may be skipped by ABB.
    for present, key, timeout, stale in itertools.product(
            itertools.product([False, True], repeat=3), (0, 1, 2, 5), (False, True), (1, 2)):
        votes = [stale] * 3
        request = stale
        for active in present:
            if active:
                votes, request = [0] * 3, 0
        for i, active in enumerate(present):
            if active:
                votes[i] = -1
        if present[2] and votes == [-1] * 3 and not timeout and key in (1, 2):
            request = key
        for i, active in enumerate(present):
            if active:
                votes[i] = request
        allowed = [v for v, active in zip(votes, present)
                   if active and v in (1, 2) and votes == [v] * 3]
        assert allowed == ([key] * 3 if all(present) and key in (1, 2) and not timeout else [])


@pytest.mark.skipif(not BACKUP.exists(), reason='requires the local 6.12 TCP backup')
def test_local_backup_round_trip(tmp_path):
    dest = tmp_path / 'dual'
    controller.prepare(BACKUP, dest, '192.168.125.202', TEMPLATES)
    install = dest / 'EGM_INSTALL'
    manifest = json.loads((install / 'manifest.json').read_text())
    changed = set(controller.PROGRAMS) | {'SYSPAR/SIO.cfg'}
    with zipfile.ZipFile(manifest['original_zip']) as archive:
        for path in BACKUP.rglob('*'):
            if path.is_file():
                assert archive.read(path.relative_to(BACKUP.parent).as_posix()) == path.read_bytes()
    for relative in controller.PROGRAMS:
        original = (BACKUP / relative).read_text()
        name = Path(relative).name
        rendered = (install / name).read_text()
        home = 'HOME/ROS/RWS/' + name
        changed.add(home)
        assert (dest / relative).read_bytes() == (install / name).read_bytes() == (dest / home).read_bytes()
        if 'stateServer' in name:
            assert 'server_port := 11002;' in rendered
            assert original[original.index("LOCAL PROC send_joints()"):original.index("ENDMODULE")].rstrip() in rendered
        else:
            assert original[original.index('    VAR bool has_target'):original.index('\nERROR')] in rendered
            assert 'discard_pending_target := TRUE;' in rendered
    assert {item['path'] for item in manifest['changes']} == changed
    assert (dest / 'SYSPAR/SIO.cfg').read_text().count('192.168.125.202') == 2
    with pytest.raises(ValueError, match='destination must not exist'):
        controller.prepare(BACKUP, dest, '192.168.125.202', TEMPLATES)
    with pytest.raises(ValueError, match='unexpected TCP program revision'):
        controller.prepare(dest, tmp_path / 'bad', '192.168.125.202', TEMPLATES)
    assert not (tmp_path / 'bad').exists()
