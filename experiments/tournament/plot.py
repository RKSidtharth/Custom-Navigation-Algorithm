import csv
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from experiments.tournament.grid import OUT
rows=list(csv.DictReader((OUT/'confirmation_summary.csv').open()))
rows=[r for r in rows if r['event']=='cold' and r['planner']=='direct']
fig,ax=plt.subplots(figsize=(8,4),layout='constrained')
for i,r in enumerate(rows):
    x=float(r['paired_seed_difference_ms'])
    ax.errorbar(x,i,xerr=[[x-float(r['ci_low'])],[float(r['ci_high'])-x]],fmt='o',capsize=4,color='#17636c')
ax.set_yticks(range(len(rows)),[r['family'] for r in rows])
ax.axvline(0,color='gray',linewidth=1)
ax.set(xlabel='New minus original latency (ms), paired seed differences and 95% intervals',title='Cold starts on unseen 25 × 25 map schedules')
fig.savefig(OUT/'cold_start.png',dpi=150)
