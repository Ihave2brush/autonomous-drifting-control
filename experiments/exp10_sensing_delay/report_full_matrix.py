"""Generate the Exp 10 full report after verify_full_matrix.py succeeds."""
import csv
import json
import math
from collections import Counter
from pathlib import Path
import statistics
import sys

out=Path(sys.argv[1])
validation=json.loads((out/'validation.json').read_text())
cfg=json.loads((out/'metadata.json').read_text())['config']
def read(path):
    with path.open() as f:
        return list(csv.DictReader(f))
rows=read(out/'exp10_runs.csv')
ctrls=cfg['controllers']
cases=cfg['cases']
def count(batch,field):
    return sum(int(r[field]) for r in batch)
def subset(batch,**kw):
    return [r for r in batch if all(r[k]==str(v) for k,v in kw.items())]
def table(header,data):
    lines=['| '+' | '.join(header)+' |','|'+'---|'*len(header)]
    return '\n'.join(lines+['| '+' | '.join(map(str,r))+' |' for r in data])
def num(value):
    return f'{value:.4g}'
def median(batch,field):
    v=[float(r[field]) for r in batch if math.isfinite(float(r[field]))]
    return num(statistics.median(v)) if v else '—'
def row_summary(name,b):
    complete=subset(b,ss_window_complete=1)
    return [name,len(b),count(b,'survived'),count(b,'recovered'),len(complete),
            median(subset(b,recovered=1),'T_rec_s'),median(complete,'ss_e_r_rmse_m'),
            median(complete,'ss_V_rmse_m_s')]
def pair(batch):
    indexes={(r['controller'],r['case_id'],r['noise_mult'],r['delay_ms'],r['seed'],r['compensate']):int(r['recovered']) for r in batch}
    pairs=Counter((v,indexes[(*k[:-1],'1')]) for k,v in indexes.items() if k[-1]=='0')
    n=sum(pairs.values())
    return [n,pairs[1,1]+pairs[1,0],pairs[1,1]+pairs[0,1],pairs[0,1],pairs[1,0],pairs[0,0],pairs[1,1]]
def source(r):
    tag=f"{r['case_id']}_n{r['noise_mult']}_d{r['delay_steps']}_c{r['compensate']}_s{r['seed']}"
    return out/r['block']/f"{r['controller']}_{tag}_metrics.json"
nmpc=subset(rows,controller='NMPC')
warn=[r for r in nmpc if int(r['warning_steps'])]
events=read(out/'nmpc_warning_steps.csv') if warn else []
flips=[r for r in warn if r['alt_recovered']!=r['recovered'] or r['alt_survived']!=r['survived']]
changes=sum(not (r['alt_T_rec_s']==r['T_rec_s']) for r in warn)
def fmtmax(batch,k):
    vals=[abs(float(r[k])) for r in batch if math.isfinite(float(r[k]))]
    return num(max(vals)) if vals else '—'
sats=Counter()
for r in nmpc:
    for k,v in json.loads(source(r).read_text())['saturation_and_feasibility'].items():
        if k.startswith('solver_') and k.endswith('_steps'):
            sats[k]+=v
full=count(rows,'ss_window_complete')
empty=sum(int(r['ss_sample_count'])==0 for r in rows)
parts=['# Exp 10 完整版實驗報告','## 設計與判讀',
f'本次完成 2,480 次唯一試驗、320 個條件組，每個控制器 620 次。零雜訊每格只有一個確定性試次，1×、10×、40× 每格各用相同的十個種子（1001–1010）。20、40 ms 均比較補償開關，0 ms 共用單一基準。以下總次數依實際矩陣加總，不能視為獨立同分布的道路成功機率。',
'名義半徑 25 m、速度 15 m/s，控制 50 Hz、車輛積分 500 Hz，全程 20 s。4B 起始外偏 +3 m；B1 在 5 s 注入側滑角 −12°、偏航率 +0.5 rad/s；B2 在 5 s 注入 +12°、−0.4 rad/s；6A 全程摩擦倍率 0.85。雜訊只作用於控制器讀值，固定延遲作用於輸出佇列。補償使用名義模型與已排隊指令。[方法與雜訊來源](../../../experiments/exp10_sensing_delay/README.md) · [Protocol v1.4](../../../config/test_protocol.json)',
'恢復要求每個 500 Hz 子步均通過終止檢查，且至終點連續至少 1.5 s 同時滿足徑向誤差 ≤0.5 m、側滑角誤差 ≤2°、航跡角誤差 ≤3°、偏航率誤差 ≤0.08 rad/s（均取絕對值）。車速另報。恢復時間自對應擾動起算，只統計恢復試次；穩態 RMSE 只取完整 5–20 s 視窗。',
'## 存活、恢復與追蹤',
table(['控制器','試次','存活','恢復','完整視窗','恢復時間中位數 (s)','各試次徑向 RMSE 中位數 (m)','各試次速度 RMSE 中位數 (m/s)'],[row_summary(c,subset(rows,controller=c)) for c in ctrls]+[row_summary('全部',rows)]),
f'完整、部分、零樣本穩態視窗分別為 {full}、{len(rows)-full-empty}、{empty}。存活但未達恢復條件共 {count(rows,"survived")-count(rows,"recovered")} 次。終止原因與存活統計如下。',
table(['終止原因','次數'],sorted(validation['termination_reasons'].items())),
'### 各案例恢復數（每格 155 次）',
table(['控制器',*cases],[[c,*[count(subset(rows,controller=c,case_id=a),'recovered') for a in cases]] for c in ctrls]),
'### 控制器 × 雜訊倍率的恢復數',
table(['控制器','0× /20','1× /200','10× /200','40× /200'],[[c,*[count(subset(rows,controller=c,noise_mult=m),'recovered') for m in cfg['noise_multipliers']]] for c in ctrls]),
'## 延遲補償的配對比較',
'同一控制器、案例、雜訊、種子與延遲配成一對。新增恢復指關閉時失敗、開啟後恢復；失去恢復為相反方向。零延遲沒有補償配對。',
table(['條件','對數','關閉時恢復','開啟後恢復','新增恢復','失去恢復','皆未恢復','皆恢復'],[[f'{d} ms · {c}',*pair(subset(rows,delay_ms=d,controller=c))] for d in (20,40) for c in ctrls]+[[f'{d} ms 合計',*pair(subset(rows,delay_ms=d))] for d in (20,40)]),
'### 40× 雜訊及 40 ms 延遲',
'每格為「關閉補償恢復數 → 開啟補償恢復數」，分母均為十個配對種子。',
table(['控制器',*cases],[[c,*[f"{pair(subset(rows,controller=c,case_id=a,noise_mult=40,delay_ms=40))[1]} → {pair(subset(rows,controller=c,case_id=a,noise_mult=40,delay_ms=40))[2]}" for a in cases]] for c in ctrls]),
'## NMPC 求解與警告',
f'620 次主試驗中 {len(warn)} 次出現近奇異警告，共 {len(events)} 個控制步、{validation["warning_messages"]} 則訊息。每個警告步均以同狀態、同暖啟動呼叫 quadprog 比較指令，每條有警告的軌跡再只替換原警告步的內層後端重播。原判定與替換後判定均保留。存活或恢復分類改變 {len(flips)} 次，恢復時間欄位改變 {changes} 次（含有無恢復變更，以 CSV 輸出精度比較）。',
table(['案例','有警告試次 /155','警告步','警告步重試','警告步備援','替換後存活或恢復分類改變'],[[a,len(subset(warn,case_id=a)),len(subset(events,case_id=a)),count(subset(events,case_id=a),'retry'),count(subset(events,case_id=a),'fallback'),len(subset(flips,case_id=a))] for a in cases]),
f'同一狀態重算，轉向、後軸力指令的最大絕對差為 {fmtmax(events,"alt_minus_cmd_deg")}°、{fmtmax(events,"alt_minus_cmd_N")} N。閉迴路共同時間點上，實際轉向、後軸力及徑向誤差的最大絕對差為 {fmtmax(warn,"alt_max_delta_deg")}°、{fmtmax(warn,"alt_max_Fx_N")} N、{fmtmax(warn,"alt_max_er_m")} m。比較時間以兩條軌跡共有的取樣點為限。另見 [逐警告步](nmpc_warning_steps.csv)。',
table(['所有 NMPC 主試驗的求解統計','控制步數'],[(k,int(v)) for k,v in sorted(sats.items())]),
'## 完整性與使用限制',
f'由 2,480 份逐次 metrics JSON 獨立核對設計鍵、種子、分母、穩態狀態、終點恢復判定與四種穩態 RMSE 組平均。與既有 16 組基準、96 次快速版的重疊鍵逐欄比對，僅排除會因硬體負載而異的耗時欄位與基準專用旗標。兩批既有資料有部分重疊。[驗證紀錄](validation.json)',
'多個 MATLAB 行程並行；NMPC 計時亦包含訊息攔截及警告步的交叉求解成本。耗時欄僅供追溯，本批無法據以宣稱 20 ms 即時能力。各條件所用十個種子共用隨機數，1× 的規格換算及等比例白雜訊均為模擬假設。結論限於本次四個工況與固定延遲。',
'[逐次結果與試驗目錄索引](exp10_runs.csv) · [320 組彙總 CSV](exp10_summary.csv) · [彙總 JSON](exp10_summary.json) · [版本、設計與來源雜湊](metadata.json)']
if flips:
    parts+=['### 警告步替換後判定改變的案例',table(['案例','倍率','延遲 ms','補償','種子','原存活→替換後','原恢復→替換後'],[[r['case_id'],r['noise_mult'],r['delay_ms'],r['compensate'],r['seed'],r['survived']+'→'+r['alt_survived'],r['recovered']+'→'+r['alt_recovered']] for r in flips])]
(out/'REPORT.md').write_text('\n\n'.join(parts)+'\n')
