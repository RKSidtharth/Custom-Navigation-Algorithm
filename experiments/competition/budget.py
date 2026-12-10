"""Time the exact capacity settings of the independent bytes audit."""
import csv,os
from pathlib import Path
from unittest.mock import patch
from functools import partial
from experiments.competition import suite

if __name__=='__main__':
    os.sched_setaffinity(0,{min(os.sched_getaffinity(0))})
    with Path(__file__).with_name('budget_time.csv').open('w') as f:
        w=csv.writer(f)
        w.writerow(['planner','cap','family','seed','step','label','ms'])
        cls=suite.AdaptivePlanner
        for seed in (3801,3802):
            for family in ('random','empty','maze','corridor'):
                grid,stream=suite.schedule(seed,family,19)
                for name in ('dstar','cert','all_lengths','original'):
                    for cap in ((32,128,512,8192) if name in ('original','all_lengths') else (0,)):
                        with patch.object(suite,'AdaptivePlanner',partial(cls,capacity=cap)):
                            for row in suite.execute(name,grid,stream,False):
                                w.writerow([name,cap,family,seed,row['step'],row['label'],row['ms']])
