"""Render the planned controls and measured FK from a completed simulation."""
from pathlib import Path
import sys,csv,json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
D=Path(__file__).resolve().parent
s=Path(sys.argv[1])
m=json.loads((s/'metrics.json').read_text())
assert m['source']=='simulation'
with (s/'trace.csv').open() as f:rows=list(csv.DictReader(f))
def x(k):return np.array([float(r[k]) for r in rows])
t=x('monotonic_s')-x('monotonic_s')[0]
start=t[next(i for i,r in enumerate(rows) if r['phase']=='left')]
ts,tt=np.array(m['received_s'])+start
font=FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
plt.rcParams.update({'font.size':10,'text.color':'#153447','axes.spines.top':False,'axes.spines.right':False,'axes.spines.left':False,'axes.edgecolor':'#d4dfe3','ytick.color':'#4b6577','xtick.color':'#4b6577','axes.unicode_minus':False})
fig,axs=plt.subplots(3,1,figsize=(11,6.2),sharex=True)
fig.subplots_adjust(left=.12,right=.965,bottom=.105,top=.795,hspace=.29)
fig.text(.055,.915,'第二轮双臂运动  /  正常仿真',fontproperties=font,fontsize=19)
fig.text(.055,.86,'T5   三轴往返       T6   单臂与异速运动       T7   运动中换速、转向',fontproperties=font,fontsize=11)
for ax,k,label in zip(axs,'xyz',['X  位移','Y  位移','Z  位移']):
    ax.set_axisbelow(True)
    ax.grid(axis='y',color='#e4eaee')
    ax.set_xlim(0,32)
    ax.axhline(0,color='#a4b6c2',lw=.8)
    for a,c,style,arm in [('L','#036777','-','左臂'),('R','#dc6b23','--','右臂')]:
        ax.plot(t,x(a+'_'+k),style,lw=2.1,color=c,label=arm)
    for event in (ts,tt):ax.axvline(event,color='#7153a9',lw=1,ls=':')
    ax.set_ylabel(label+'\n(mm)',rotation=0,labelpad=30,va='center',fontproperties=font)
    ax.tick_params(length=0,pad=5)
axs[0].legend(prop=font,frameon=False,loc='upper right',bbox_to_anchor=(1,1.65),ncol=2)
axs[0].text(ts-.13,27,'换速',color='#7153a9',ha='right',fontproperties=font)
axs[0].text(tt+.12,27,'转向',color='#7153a9',ha='left',fontproperties=font)
axs[-1].set_xlabel('授权后时间 (s)',fontproperties=font)
fig.savefig(D/'preview.png',dpi=130)
