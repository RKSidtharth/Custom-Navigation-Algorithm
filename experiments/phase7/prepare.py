"""Append unseen warehouse seeds to the unchanged Phase 6 input."""
from pathlib import Path
from experiments.phase5.bench import scene

OUT=Path(__file__).parent
if __name__=='__main__':
    with (OUT/'scenes.dat').open('w') as f:
        f.write((OUT.parent/'phase6'/'scenes.dat').read_text())
        for seed in [*range(60000,63000),*range(70000,73000)]:
            _,lag,noise,paths,_=scene(seed)
            print(seed,2 if seed>=70000 else lag,noise,len(paths),*(v for p in paths for v in [p[0][0],*[y for x,y in p[10:71]]]),file=f)
