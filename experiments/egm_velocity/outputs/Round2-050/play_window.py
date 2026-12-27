"""Display an operator cue only while the live supervisor is waiting for initial feedback."""
from pathlib import Path
import sys,subprocess as sp,time,os,re
base=Path(__file__).resolve().parents[2]/'work'/'round2-050'
assert re.fullmatch(r'session-[a-zA-Z0-9]{8}',sys.argv[1])
d=base/sys.argv[1]
assert d.is_dir() and not (d/'used').exists()
script=base.parent.parent/'outputs'/'Round2-050'/'lab.sh'
def watch():
    # The operator terminal is passed straight through to the existing supervisor.
    with sp.Popen(['/bin/bash',script,'listen',d.name],stdout=sp.PIPE,text=True,bufsize=1) as sup:
        for msg in sup.stdout:
            print(msg,end='',flush=True)
            if ('示教器实体 Stop' in msg or '立即按实体 Stop' in msg):
                sp.Popen(['/usr/bin/zenity','--warning','--timeout=25','--title=YuMi | 停止',
                          '--text=请立即按示教器实体 Stop（■），确认 Stopped 7/7。不要再按 Play。'])
            if msg.startswith("BOUND_VERIFIED |") and sup.poll() is None:
                def waiting():
                    return (sup.poll() is None and not (d/'summary.json').exists()
                            and (d/'egm.pcap').stat().st_size==24
                            and (d/'probe.log').read_text().strip().endswith("BOUND"))
                if not waiting():continue
                start=time.monotonic()
                with sp.Popen(['/usr/bin/zenity','--info','--title=YuMi  |  静止反馈','--width=480',
                               '--timeout=55','--ok-label=关闭提示','--text=<span size="xx-large"><b>现在按 Play ▶ 一次</b></span>\n\n确认现场条件仍满足，EGM 目标为 192.168.125.202。\n只按示教器 Play 一次，先保持静止。\n收到反馈后本窗口会关闭。若未按就关闭，请勿再按。\n运动另在聊天中确认。']) as cue:
                    try:
                        while cue.poll() is None and waiting() and time.monotonic()-start<55:
                            time.sleep(.08)
                    finally:
                        if cue.poll() is None:cue.terminate()
        return sup.wait()
sys.exit(watch())
