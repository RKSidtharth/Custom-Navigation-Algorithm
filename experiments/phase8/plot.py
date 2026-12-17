from experiments.phase8.report import OUT,all_methods,HITS
import matplotlib.pyplot as plt

def plot():
    tables=all_methods('unseen')
    fig,ax=plt.subplots(figsize=(11,5.4))
    fig.subplots_adjust(left=.248,right=.97,top=.74,bottom=.21)
    fig.text(.033,.905,'Warehouse test   /   Four unseen layouts',fontsize=20,weight='bold',color='#132d45')
    fig.text(.033,.825,'Each controller ran the same 2,400 cases. Labels show arrivals and contact counts.',fontsize=11)
    labels=['Pure pursuit','Standard MPC','Moderate MPC','Cautious MPC','Learned from start','Late learned switch','Late fixed switch']
    for i,key in enumerate(['pursuit','standard','moderate','cautious','learned','late_q','late_fixed']):
        rows=tables[key].values()
        count=sum(r['status']=='arrival' for r in rows)
        hits=sum(r['status'] in HITS for r in rows)
        other=len(rows)-count-hits
        x=0
        for w,c,l in [(count,'#087766','Arrived'),(hits,'#c54826','Contact'),(other,'#bdcbd8','Timeout')]:
            ax.barh(6-i,w,height=.65,left=x,color=c,label=l if not i else None)
            x+=w
        ax.text(26,6-i,f'{count:,}   ({count/24:.1f}%)',color='white',va='center',weight='bold')
        ax.text(2440,6-i,f'{hits} contacts',color='#953918',va='center',fontsize=10)
    ax.set_yticks(range(6,-1,-1),labels)
    ax.set_xticks([])
    ax.set_xlim(0,2900)
    ax.tick_params(length=0,pad=12)
    ax.spines[:].set_visible(False)
    fig.legend(loc='lower left',bbox_to_anchor=(.023,.067),frameon=False,ncol=3)
    fig.text(.033,.042,'Both late switches use cautious control for the first 36 seconds of a 60-second trial.',fontsize=10)
    fig.savefig(OUT/'Phase8-comparison.png',dpi=115)


if __name__=='__main__':
    plot()
