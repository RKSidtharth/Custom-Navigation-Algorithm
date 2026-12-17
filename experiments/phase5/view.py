"""Embed selected trial traces for standalone playback."""
import json
from experiments.phase5.bench import scene,simulate,OUT
from experiments.phase5.report import load

tables = load()
cases = []
for seed,label in [(50003,'Reverse and reroute'),(51227,'Moving contact'),(50045,'Timeout'),
                   (50615,'Stationary contact'),(50006,'Sensor recovery')]:
    data = scene(seed)
    case = dict(seed=seed,label=label,walls=data[0]._occupancy.astype(int).tolist(),
                paths=[p[10:] for p in data[3]],lag=data[1],runs={})
    for method,table in tables.items():
        row,trace = simulate(seed,method=='integrated',data,cautious=method!='restricted')
        assert list(map(str,row))==list(table[seed].values())
        case['runs'][method] = dict(trace=trace,status=row[5])
    cases.append(case)
(OUT/'Warehouse-replay.html').write_text((OUT/'template.html').read_text().replace('/*DATA*/',json.dumps(cases)))
