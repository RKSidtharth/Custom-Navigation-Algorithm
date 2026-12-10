"""One-second per-call censoring, equal for every planner, open-grid scaling."""
import csv,signal
from time import perf_counter
from experiments.tournament.grid import world,Runner,OUT,METHODS


def expired(*_):
    raise TimeoutError()


if __name__=='__main__':
    signal.signal(signal.SIGALRM,expired)
    with (OUT/'scale.csv').open('w') as f:
        w=csv.writer(f)
        w.writerow('n query planner status ms cost'.split())
        for n in (50,100,250,500,1000):
            g,s,t=world('empty',0,n)
            for name in ('cert','direct','astar','jps','all_lengths','dstar','greedy','bidirectional_astar','dijkstra','theta_star'):
                for label,goal in [('diagonal',t),('straight',(0,n-1))]:
                    start=perf_counter()
                    signal.setitimer(signal.ITIMER_REAL,1)
                    try:
                        runner=Runner(name,g,s,goal)
                        r,_=runner.request(s,goal,[])
                        elapsed=perf_counter()-start
                        assert r.success and abs(r.path_cost-(n-1)*(2**.5 if label=='diagonal' else 1))<1e-7
                        status,cost='ok',r.path_cost
                    except TimeoutError:
                        elapsed=perf_counter()-start
                        status,cost='timeout',None
                    finally:
                        signal.setitimer(signal.ITIMER_REAL,0)
                    w.writerow([n,label,name,status,elapsed*1000,cost])
                    f.flush()
