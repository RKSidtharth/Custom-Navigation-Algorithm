import matplotlib.pyplot as plt
from experiments.phase5.bench import scene,simulate,OUT
from experiments.phase5.report import load

tables=load()
fig,axes=plt.subplots(1,2,figsize=(11,4.9))
fig.subplots_adjust(top=.77,left=.04,right=.96,bottom=.14,wspace=.08)
fig.text(.04,.9,'Warehouse navigation   /   Seed 50003',fontsize=19,weight='bold',color='#142d3e')
fig.text(.04,.83,'Same warehouse and sensor readings. Each panel ends at its own final tick.',fontsize=11)
for ax,method in zip(axes,['cautious','integrated']):
    data=scene(50003)
    row,tr=simulate(50003,method=='integrated',data,cautious=True)
    ax.imshow(data[0]._occupancy,cmap='Blues',vmin=0,vmax=1.25)
    ax.set_title(f'{method.title()}    •    {row[5].replace("_"," ")} at {len(tr)} s',loc='left',weight='bold')
    ax.plot([1]+[s[6] for s in tr],[7]+[s[5] for s in tr],lw=3,color='#008270')
    ax.scatter([21],[7],s=115,marker='*',color='#3952e5')
    for p in data[3]:
        x,y=p[len(tr)+10]
        ax.add_patch(plt.Circle((x,y),.35,color='#d46728'))
    for t,r,c,h,a,y,x,*_ in tr:
        if a=='B':
            ax.plot([c,x],[r,y],lw=4,color='#a33a88')
    ax.add_patch(plt.Circle((tr[-1][6],tr[-1][5]),.38,color='#008270',fill=False,lw=2))
    ax.axis('off')
fig.text(.04,.08,'Teal = robot path     /     Purple = reverse     /     Orange = obstacles at final tick     /     Star = goal',fontsize=10)
fig.savefig(OUT/'warehouse.png',dpi=110)
