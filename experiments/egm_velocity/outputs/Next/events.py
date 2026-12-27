"""Independent event source. A, B, C can only request braking in their own segment."""
from pathlib import Path
import random,re,time

# Nanoseconds from the probe's arm marker; never transmit a motion setpoint.
class Events:
    schedule=[('event5',b'A',1350,1750),('event15',b'B',1310,1600),('event30',b'C',1230,1350)]
    def __init__(self,session,pipe,*,test=None):
        self.file=Path(session)/'events.csv'
        self.file.write_text('phase,armed_ns,due_ns,sent_ns\n')
        self.pipe=pipe
        self.test=test
        self.sent=0
        self.pending=None
    def update(self,log):
        markers=re.findall(r'^ARM (event[0-9]+) ([0-9]+)$',log,re.M)
        if len(markers)<=self.sent:return
        if len(markers)!=self.sent+1 or self.sent>=3:raise RuntimeError('out of order event markers')
        tag,code,lo,hi=self.schedule[self.sent]
        name,start=markers[-1];start=int(start)
        if name!=tag:raise RuntimeError('unexpected segment')
        if self.test=='missing' or (self.test=='fast_missing' and tag=='event30'):return
        if self.pending is None:
            ms=lo if self.test=='early_edge' else hi if self.test=='late_edge' else random.SystemRandom().randint(lo,hi)
            self.pending=start+ms*1000000
        now=time.monotonic_ns()
        if now<self.pending:return
        if now-self.pending>50_000_000:raise TimeoutError('late event producer')
        self.pipe.write(code if self.test!='duplicate' else code*2)
        self.pipe.flush()
        with self.file.open('a') as f:f.write(f'{tag},{start},{self.pending},{now}\n')
        self.sent+=1
        self.pending=None
