"""Run independent blocks of the fixed Exp 10 matrix and retain separate logs."""
import concurrent.futures
import csv
import datetime
import hashlib
import json
import os
import sys
from pathlib import Path
import subprocess
import uuid

ROOT = Path(__file__).resolve().parents[2]
MATLAB = os.environ.get('MATLAB_BIN') or 'matlab'
CFG = json.loads((ROOT/'config/exp10_sensing_delay.json').read_text())
OUT = ROOT/'results/exp10_sensing_delay'/(datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%SZ')+'_full_matrix_'+uuid.uuid4().hex[:8])
if len(sys.argv)>1:
    OUT = Path(sys.argv[1]).resolve()
    assert json.loads((OUT/'metadata.json').read_text())['config']==CFG
BLOCKS = OUT/'blocks'
BLOCKS.mkdir(parents=True,exist_ok=True)
print(OUT, flush=True)
jobs = [(ctrl,case,noise) for ctrl in CFG['controllers'] for case in CFG['cases']
        for noise in (CFG['noise_multipliers'] if ctrl=='NMPC' else [None])]
jobs.sort(key=lambda j: (j[0]!='NMPC',j[2]==0))
workers = 8

def execute(job):
    ctrl, case, noise = job
    name = f'{ctrl}_{case}' + ('' if noise is None else f'_x{noise}')
    path = BLOCKS/name
    path.mkdir(exist_ok=True)
    complete=list(path.glob('*/exp10_summary.json'))
    if complete:
        assert len(complete)==1
        return complete[0].parent
    priors=sorted([p.parent for p in path.glob('*/metadata.json')],reverse=True)
    options = f"'preset','full','controllers',{{{{'{ctrl}'}}}},'cases',{{{{'{case}'}}}},'out_dir','{path.relative_to(ROOT)}'"
    if noise is not None:
        options += f",'noise_multipliers',{noise}"
    if priors:
        cell = '{'+','.join("'"+str(p.relative_to(ROOT))+"'" for p in priors)+'}'
        options += ",'previous_dirs',{" + cell + "}"
    cmd = f"addpath('experiments/exp10_sensing_delay'); run_exp10_sensing_delay(struct({options}));"
    with (path/('console.txt' if not priors else f'console_attempt{len(priors)+1}.txt')).open('x') as log:
        subprocess.run([MATLAB,'-batch',cmd],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,check=True)
    run, = path.glob('*/exp10_summary.json')
    print('Completed',name,flush=True)
    return run.parent

def write_csv(name, rows):
    with (OUT/name).open('w',newline='') as f:
        writer = csv.DictWriter(f,list(rows[0]),lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)

sources = [*Path(__file__).parent.glob('*.m'),Path(__file__),ROOT/'eval/wrap_sensing_delay.m',ROOT/'config/exp10_sensing_delay.json']
meta_path=OUT/('metadata.json' if not (OUT/'metadata.json').exists() else 'resume_'+datetime.datetime.now(datetime.timezone.utc).strftime('%H%M%S')+'.json')
meta_path.write_text(json.dumps(dict(config=CFG,workers=workers,
    head=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
    source_sha256={str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}),indent=2)+'\n')
with concurrent.futures.ThreadPoolExecutor(max_workers=workers) as pool:
    folders = list(pool.map(execute,jobs))
rows,groups=[],[]
for d in folders:
    with (d/'exp10_runs.csv').open() as f:
        rows.extend(dict(r,block=str(d.relative_to(OUT))) for r in csv.DictReader(f))
    groups.extend(json.loads((d/'exp10_summary.json').read_text())['groups'])
assert len(rows)==2480 and len(groups)==320
write_csv('exp10_runs.csv',rows)
write_csv('exp10_summary.csv',groups)
(OUT/'exp10_summary.json').write_text(json.dumps(groups,indent=2)+'\n')
