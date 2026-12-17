"""Separate increased margins from reversing and global recovery."""
import csv
from concurrent.futures import ProcessPoolExecutor
from experiments.phase5.bench import FIELDS,OUT,scene,simulate


def run(seed):
    return simulate(seed,False,scene(seed),cautious=True)[0]


if __name__=='__main__':
    with ProcessPoolExecutor(7) as pool,(OUT/'cautious.csv').open('w') as f:
        w = csv.writer(f,lineterminator='\n')
        w.writerow(FIELDS)
        w.writerows(pool.map(run,range(50000,55100),chunksize=10))
