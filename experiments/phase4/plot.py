import csv
from collections import Counter
import matplotlib.pyplot as plt
from experiments.phase4.bench import OUT,METHODS

with (OUT/'trials.csv').open() as file:
    data = list(csv.DictReader(file))
fig,(ax,bx) = plt.subplots(1,2,figsize=(11,4.4),gridspec_kw={'width_ratios':[1.45,1]})
fig.subplots_adjust(left=.15,right=.97,bottom=.19,top=.72,wspace=.38)
fig.text(.035,.91,'Crossing  |  1,200 matched scenarios',weight='bold',size=18,color='#17354a')
fig.text(.035,.82,'2–5 moving obstacles    /    Noisy observations    /    0–2 ticks of delay',size=11)
for i,(name,label) in enumerate(zip(METHODS,['No padding','One sigma','Two sigma'])):
    group = [r for r in data if r['method']==name]
    c = Counter(r['status'] for r in group)
    x = 0
    for cat,col,key in [('arrival','#147562','Arrival'),('contact','#ce5731','Contact'),('timeout','#344c7a','Timeout')]:
        n = c[cat] if cat!='contact' else c['moving_contact']+c['stationary_contact']
        ax.barh(2-i,n,left=x,color=col,height=.57,label=key if not i else None)
        if cat=='arrival':
            ax.text(x+23,2-i,f'{n:,} arrived',color='white',va='center',weight='bold')
        x += n
    if i==2:
        for lag in range(3):
            block = [r for r in group if int(r['lag'])==lag]
            pct = 100*sum(r['status'].endswith('contact') for r in block)/len(block)
            bx.bar(lag,pct,color='#ce5731',width=.55)
            bx.text(lag,pct+.08,f'{pct:.2f}%',ha='center',weight='bold')
ax.set_yticks([2,1,0],['No padding','One sigma','Two sigma'])
ax.set_xticks([])
ax.legend(loc='upper left',bbox_to_anchor=(-.03,0),ncol=3,frameon=False,fontsize=9)
ax.set_title('Outcome by uncertainty margin',loc='left',weight='bold')
bx.set_title('Contact rate with two sigma',loc='left',weight='bold')
bx.set_xticks([0,1,2],['No delay','1 tick','2 ticks'])
bx.set_ylim(0,3.85)
bx.set_yticks([])
for axis in (ax,bx):
    axis.spines[:].set_visible(False)
    axis.tick_params(length=0)
fig.savefig(OUT/'outcomes.png',dpi=130)
