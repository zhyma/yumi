"""Bounded live speed/turn updates over a private pipe. No start command."""
import time,re
class Updates:
    def __init__(self,folder,pipe,test=None):
        self.pipe=pipe
        self.test=test
        self.start=None
        self.sent=0
        self.output=folder/'updates.csv'
        self.output.write_text('command,due_ns,sent_ns\n')
    def tick(self,log):
        if self.start is None:
            match=re.search(r'^STREAM (\d+)$',log,re.M)
            if not match:return
            self.start=int(match[1])
        if self.sent>=2:return
        code,ms=[(b'S',10250),(b'T',11750)][self.sent]
        if self.test=='missing' and self.sent==1:return
        if self.test=='early':ms-=200
        if self.test=='late':ms+=200
        if self.test=='edges':ms+=(-55 if self.sent==0 else 55)
        due=self.start+ms*1_000_000
        now=time.monotonic_ns()
        if now<due:return
        if now-due>50_000_000:raise TimeoutError('update late')
        self.pipe.write(code*2 if self.test=='duplicate' else code)
        self.pipe.flush()
        self.sent+=1
        with self.output.open('a') as f:f.write(f'{code.decode()},{due},{now}\n')
