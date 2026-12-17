"""Choose one low-density A* interval by minimizing total development time."""
from pathlib import Path
import csv
data=list(csv.DictReader(Path(__file__).with_name('training.csv').open()))
def objective(bounds):
    lo,hi=bounds
    return sum(float(r['astar' if lo<=float(r['density'])<hi else 'jps']) for r in data if float(r['density'])>0)
print(min(((i/100,j/100) for i in range(0,31) for j in range(i,32)),key=objective))
