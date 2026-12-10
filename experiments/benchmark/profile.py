"""Separate instrumented runs for allocations and internal operation counts."""
from pathlib import Path
import json
from algorithms.adaptive.adaptive_planner import AdaptivePlanner
from algorithms.grid_search import jps
from benchmarks.day2_profile import measure_memory, measure_profile
from environments.grid_generator import generate


def experiment():
    rows=[]
    for case in ("empty","maze","random"):
        g,s,t=generate(case,seed=7101,width=41,height=41)
        for name in ("jps","original","all_lengths"):
            for mode in ("profile","memory"):
                for phase in ("cold","warm"):
                    e=AdaptivePlanner(g,min_length=0 if name=="all_lengths" else 8)
                    def call():
                        return jps.plan(g,s,t) if name=="jps" else e.plan(s,t)
                    if phase=="warm":
                        call()
                    if mode=="memory":
                        _, stats=measure_memory(call)
                    else:
                        _, stats,_=measure_profile(call)
                    rows.append(dict(case=case,planner=name,mode=mode,phase=phase,**stats))
    Path(__file__).with_name('profiles.json').write_text(json.dumps(rows,indent=2))


if __name__=="__main__":
    experiment()
