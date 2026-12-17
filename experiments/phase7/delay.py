"""Hold scenes and noise fixed and vary the sensing delay."""
import csv
import io
import subprocess
import sys
from tempfile import TemporaryDirectory
from pathlib import Path
from experiments.phase7.prepare import OUT


def sweep(binary):
    lines=(OUT/'scenes.dat').read_text().splitlines()
    with (OUT/'matched.csv').open() as f:
        original={(r['seed'],r['method']):r for r in csv.DictReader(f)}
    with TemporaryDirectory() as tmp,(OUT/'delay.csv').open('w') as f:
        for lag in range(3):
            path=Path(tmp)/'lag.dat'
            with path.open('w') as data:
                print(*lines[:6],sep='\n',file=data)
                for line in lines[6:]:
                    seed,_,tail=line.split(' ',2)
                    if 50000<=int(seed)<55100:
                        print(seed,lag,tail,file=data)
            result=subprocess.run([binary,path,'50000','55100'],capture_output=True,text=True,check=True)
            rows=csv.DictReader(io.StringIO(result.stdout))
            w=csv.DictWriter(f,fieldnames=rows.fieldnames,lineterminator='\n')
            if lag==0:
                w.writeheader()
            for row in rows:
                first=original[row['seed'],row['method']]
                if first['lag']==row['lag']:
                    assert first==row
                w.writerow(row)
if __name__=='__main__': sweep(sys.argv[1])
