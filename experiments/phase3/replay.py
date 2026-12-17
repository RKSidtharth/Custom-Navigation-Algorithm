"""Render the logged crossing geometry from a deterministic rerun."""
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import PillowWriter
from matplotlib.patches import Circle
from experiments.phase3.bench import simulate,scenario,OUT

seed = 6004
grid,_,_,motion = scenario(seed)
paths = [simulate(seed,k)[1] for k in ['snapshot','predictive']]
fig,axes = plt.subplots(1,2,figsize=(10,4),facecolor='#f4f7fa')
fig.subplots_adjust(top=.78,bottom=.18,wspace=.09,left=.03,right=.97)
fig.suptitle('Crossing replay    /    Seed 6004',weight='bold',fontsize=17,color='#102b43')
fig.text(.5,.045,'Blue circle = robot      •      Orange circle = moving obstacle      •      One grid square = one cell',
         ha='center',color='#274964')
writer = PillowWriter(fps=8)
with writer.saving(fig,str(OUT/'crossing.gif'),dpi=95):
    for time in list(np.arange(28,42.01,.25))+[42]*10:
        for ax,path,title in zip(axes,paths,['Current positions only','Predictive planning']):
            ax.clear()
            t = min(time,len(path)-1)
            i = int(t)
            p = np.array(path[i])
            q = np.array(path[min(i+1,len(path)-1)])
            y,x = p+(q-p)*(t-i)
            oy,ox = motion(t)
            ax.imshow(grid._occupancy,origin='upper',cmap='Blues',vmin=0,vmax=1.25)
            ax.set(xlim=(27.5,42.5),ylim=(35.5,28.5),xticks=[],yticks=[])
            for j in np.arange(27.5,43):
                ax.axvline(j,color='#d6e0eb',lw=.6)
                ax.axhline(j,color='#d6e0eb',lw=.6)
            ax.axvline(ox,color='#de7924',ls='--',lw=1)
            ax.plot([27,x],[32,y],color='#1077b6',lw=2)
            ax.add_patch(Circle((x,y),.38,color='#1077b6'))
            ax.add_patch(Circle((ox,oy),.35,color='#de7924',alpha=.87))
            stopped = time>=len(path)-1
            status = 'Contact • run ended' if stopped else 'Waiting' if all(p==q) else 'Moving'
            ax.set_title(f'{title}   /   tick {t:g}',weight='bold',color='#173c57')
            ax.set_xlabel(status,color='#be3e27' if stopped else '#126854',weight='bold')
        writer.grab_frame()
