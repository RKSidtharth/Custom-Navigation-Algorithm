"""Change only observation lag while holding world and noise seeds fixed."""
import csv
import io
from pathlib import Path
from tempfile import TemporaryDirectory
import subprocess
import sys
from experiments.phase6.report import read,OUT


def sweep(binary):
    source = (OUT/'scenes.dat').read_text().splitlines()
    original = read()['forecast_mpc']
    with TemporaryDirectory() as temp,(OUT/'delays.csv').open('w') as f:
        for lag in range(3):
            modified = Path(temp)/'scenes.dat'
            with modified.open('w') as out:
                out.write('\n'.join(source[:6])+'\n')
                for line in source[6:]:
                    seed,_,rest = line.split(' ',2)
                    out.write(f'{seed} {lag} {rest}\n')
            result = subprocess.run([binary,modified,'50000','55100'],capture_output=True,text=True,check=True)
            rows = csv.DictReader(io.StringIO(result.stdout))
            writer = csv.DictWriter(f,fieldnames=rows.fieldnames,lineterminator='\n')
            if lag==0:
                writer.writeheader()
            for row in rows:
                if row['method']=='forecast_mpc':
                    ref = original[int(row['seed'])]
                    if int(ref['lag'])==lag:
                        assert ref==row
                    writer.writerow(row)


if __name__=='__main__':
    sweep(sys.argv[1])
