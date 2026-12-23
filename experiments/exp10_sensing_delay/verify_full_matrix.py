"""Check coverage, recompute key metrics, and compare historical overlapping runs."""
import csv
import itertools
import json
import math
from pathlib import Path
import statistics
import sys
from collections import Counter, defaultdict

out = Path(sys.argv[1])
quick, baseline = map(Path, sys.argv[2:4])
cfg = json.loads((out/'metadata.json').read_text())['config']
def read(p):
    with p.open() as f:
        return list(csv.DictReader(f))
def key(r):
    return (r['controller'],r['case_id'],int(r['noise_mult']),int(r['delay_steps']),int(r['compensate']),int(r['seed']))
def six(v):
    return float(format(v,'.6g')) if v is not None else float('nan')
def equal(a,b):
    return a==b or (math.isnan(a) and math.isnan(b))
rows = read(out/'exp10_runs.csv')
bykey = {key(r):r for r in rows}
design = {(c,a,m,d,p,s) for c,a,m,d in itertools.product(cfg['controllers'],cfg['cases'],cfg['noise_multipliers'],cfg['delay_steps'])
          for p in ([0,1] if d else [0]) for s in range(1001,1011 if m else 1002)}
assert len(rows)==2480 and set(bykey)==design and len(bykey)==len(rows)
groups = defaultdict(list)
events = []
for k,r in bykey.items():
    c,a,m,d,p,s = k
    tag = f'{a}_n{m}_d{d}_c{p}_s{s}'
    folder = out/r['block']
    metric = json.loads((folder/f'{c}_{tag}_metrics.json').read_text())
    rs = metric['recovery_and_survival']
    pt = metric['path_tracking']
    assert metric['controller_id']==c and metric['case_id']==tag and metric['seed']==s
    assert metric['test_protocol_version']=='1.4' and metric['schema_version']=='1.1'
    assert int(r['survived'])==rs['survived'] and int(r['recovered'])==rs['recovered']
    assert r['termination_reason']==rs['termination_reason'] and equal(float(r['T_rec_s']),six(rs['T_rec_s']))
    assert int(r['ss_window_complete'])==pt['ss_window_complete'] and int(r['ss_sample_count'])==pt['ss_sample_count']
    assert rs['recovered']==(rs['survived'] and rs['in_band_at_end'] and rs['final_in_band_duration_s']>=1.5-1e-10)
    assert int(r['recovered'])<=int(r['survived'])
    groups[k[:-1]].append((pt,metric['attitude_and_speed_tracking'],rs))
    if c=='NMPC':
        f=folder/f'{tag}_warnings.csv'
        warn=read(f) if f.exists() else []
        assert len(warn)==int(r['warning_steps']) and sum(int(e['count']) for e in warn)==int(r['warning_count'])
        if warn:
            assert r['alt_recovered'] in ('0','1') and r['alt_survived'] in ('0','1')
        for e in warn:
            events.append({**dict(zip(('controller','case_id','noise_mult','delay_steps','compensate','seed'),k)),**e})

summary=json.loads((out/'exp10_summary.json').read_text())
assert len(groups)==len(summary)==320
seen=set()
for g in summary:
    k=(g['controller'],g['case_id'],g['noise_mult'],g['delay_steps'],g['compensate'])
    assert k not in seen
    seen.add(k)
    batch=groups[k]
    complete=[(pt,ats) for pt,ats,rs in batch if pt['ss_window_complete']]
    assert len(batch)==g['n_runs'] and len(complete)==g['n_ss_complete']
    assert sum(rs['recovered'] for _,_,rs in batch)==g['n_recovered']
    assert sum(rs['survived'] for _,_,rs in batch)==g['n_survived']
    assert sum(pt['ss_sample_count']==0 for pt,_,_ in batch)==g['n_ss_empty']
    assert g['n_ss_complete']+g['n_ss_partial']+g['n_ss_empty']==len(batch)
    for grp,i,col in [('ss_e_r_rmse_mean_m',0,'e_r_rmse_m'),('ss_beta_rmse_mean_deg',1,'beta_rmse_deg'),('ss_r_rmse_mean_rad_s',1,'r_rmse_rad_s'),('ss_V_rmse_mean_m_s',1,'V_rmse_m_s')]:
        if complete: assert math.isclose(statistics.mean(x[i][col] for x in complete),g[grp],rel_tol=1e-12,abs_tol=1e-15)
        else: assert g[grp] is None

checked={}
for hist,n in [(quick,96),(baseline,16)]:
    subset=read(hist/'exp10_runs.csv')
    assert len(subset)==n
    for r in subset:
        actual=bykey[key(r)]
        for col in r.keys()-{'step_mean_ms','step_max_ms','overrun_ratio','baseline_match'}:
            assert actual[col]==r[col],(key(r),col,actual[col],r[col])
    checked[hist.name]=n
if events:
    with (out/'nmpc_warning_steps.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(events[0]),lineterminator='\n'); w.writeheader(); w.writerows(events)
(out/'validation.json').write_text(json.dumps(dict(unique_trials=len(rows),groups=len(groups),metrics_files=len(rows),initiated_attempts=len(list(out.glob('blocks/*/*/metadata.json'))),
    historical_matches=checked,warning_steps=len(events),warning_messages=sum(int(e['count']) for e in events),
    termination_reasons=dict(Counter(r['termination_reason'] for r in rows))),indent=2)+'\n')
print((out/'validation.json').read_text())
