"""Draw the paths returned by the planner before and after opening the gate."""
import matplotlib.pyplot as plt
from pathlib import Path
from experiments.phase2.demo import GRID, START, GOAL
from algorithms.adaptive.hybrid import HybridPlanner
from core.grid_map import GridMap

engine = HybridPlanner(GridMap(GRID))
fig, axes = plt.subplots(1,2,figsize=(10,3.9),layout='constrained')
for ax, opened in zip(axes,[False,True]):
    if opened:
        engine.set_obstacle((3,9),False)
    answer = engine.plan(START,GOAL)
    y,x = zip(*answer.path)
    ax.imshow(engine.grid._occupancy,cmap='Blues',origin='lower',vmin=0,vmax=1.1)
    ax.plot(x,y,'o-',lw=2.6,ms=4,color='#008774')
    ax.scatter([x[0],x[-1]],[y[0],y[-1]],s=80,color='#d75321',zorder=4)
    ax.set_title(('Gate open' if opened else 'Gate closed')+f'   /   {answer.path_cost:.2f} units',loc='left')
    ax.axis('off')
fig.suptitle('Hybrid planner   |   Same endpoints, one changed cell',weight='bold',fontsize=15)
fig.savefig(Path(__file__).with_name('gate.png'),dpi=150)
