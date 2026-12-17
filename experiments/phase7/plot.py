"""Paired contact-rate chart with the independent holdout separated."""
from experiments.phase7.report import OUT,load,HITS
import matplotlib.pyplot as plt
import numpy as np


def draw():
    fig,ax=plt.subplots(figsize=(10,4.8))
    fig.subplots_adjust(left=.245,right=.91,top=.73,bottom=.19)
    fig.text(.04,.9,'Where did Phase 7 reduce contact?',fontsize=20,weight='bold',color='#143048')
    fig.text(.04,.8,'Percentage of runs with a contact. Lower is better. Each row uses matched scenarios.',fontsize=11)
    labels=['Original warehouse','Injected faults','Fresh warehouse']
    for y,file in zip([2,1,0],['matched','stress','holdout']):
        rows=load(file)
        for j,m in enumerate(['phase6','scheduled' if file=='holdout' else 'guarded']):
            group=[r for r in rows if r['method']==m]
            v=100*sum(r['status'] in HITS for r in group)/len(group)
            height=y+.17-.34*j
            ax.barh(height,v,height=.28,color=['#536980','#00836f'][j],
                    label=('Phase 6','Phase 7')[j] if y==2 else None)
            ax.text(v+.32,height,f'{v:.2f}%',va='center',weight='bold',fontsize=10)
    ax.set_yticks([2,1,0],labels)
    ax.set_xticks([])
    ax.set_xlim(0,25)
    ax.spines[:].set_visible(False)
    ax.tick_params(length=0,pad=10)
    fig.legend(loc='lower left',bbox_to_anchor=(.028,.05),ncol=2,frameon=False)
    fig.text(.04,.025,'Fresh warehouse uses the scheduled variant. The first two rows use the full motion checks.',fontsize=10)
    fig.savefig(OUT/'Phase7-comparison.png',dpi=125)


if __name__=='__main__':
    draw()
