"""Matched single-core wall/CPU measurements with/without a competing process."""
import csv,multiprocessing as mp,os
from experiments.tournament.grid import episode,OUT


def contend(stop):
    while not stop.is_set():
        sum(range(1000))


if __name__=='__main__':
    os.sched_setaffinity(0,{max(os.sched_getaffinity(0))})
    with (OUT/'cpu.csv').open('w') as f:
        w=csv.writer(f)
        w.writerow(['load','seed','family','planner','tick','ms','cpu_ms'])
        for loaded in (False,True):
            stop=mp.Event()
            worker=mp.Process(target=contend,args=(stop,))
            if loaded:
                worker.start()
            try:
                for seed in range(18,22):
                    for fam in ('empty','rooms','random15'):
                        for name in ('cert','direct','astar','dstar'):
                            for r in episode(name,fam,seed,25,False):
                                w.writerow([loaded,seed,fam,name,r['tick'],r['ms'],r['cpu_ms']])
            finally:
                if loaded:
                    stop.set()
                    worker.join()
