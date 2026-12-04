#!/usr/bin/env python3
"""Run sequential grouped-input hardest-first weight experiments."""
import argparse, json, os, subprocess, sys, time
from pathlib import Path

CONFIGS = [
    ("baseline",        (0.50,0.20,0.20,0.10)),
    ("area_heavy",      (0.80,0.05,0.10,0.05)),
    ("flat_concave",    (0.30,0.45,0.15,0.10)),
    ("height_heavy",    (0.25,0.10,0.20,0.45)),
    ("slender_height",  (0.20,0.10,0.35,0.35)),
    ("balanced_height", (0.35,0.15,0.20,0.30)),
]

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--input', required=True)
    ap.add_argument('--outdir', required=True)
    ap.add_argument('--seconds', type=int, default=300)
    ap.add_argument('--threads', type=int, default=8)
    ap.add_argument('--exe', default='./bin/cavity-packer.exe')
    ap.add_argument('--names', default='', help='comma-separated subset of config names')
    ap.add_argument('--configs-json', default='', help='optional JSON list of {name,weights:[a,c,s,h]}')
    args=ap.parse_args()
    exp=Path(args.outdir); exp.mkdir(parents=True, exist_ok=True)
    inputs=exp/'inputs'; runs=exp/'runs'; inputs.mkdir(exist_ok=True); runs.mkdir(exist_ok=True)
    src=json.load(open(args.input))
    summary=[]
    progress_log=open(exp/'batch.log','a',buffering=1)
    if args.configs_json:
        raw=json.load(open(args.configs_json))
        configs=[(x['name'],tuple(float(v) for v in x['weights'])) for x in raw]
    else:
        selected = set(x.strip() for x in args.names.split(',') if x.strip()) if args.names else None
        configs = [c for c in CONFIGS if selected is None or c[0] in selected]
    for name,(wa,wc,ws,wh) in configs:
        inp=inputs/(name+'.json')
        data=json.loads(json.dumps(src))
        data['search']['difficulty_weight_area']=wa
        data['search']['difficulty_weight_concavity']=wc
        data['search']['difficulty_weight_slenderness']=ws
        data['search']['difficulty_weight_height']=wh
        json.dump(data,open(inp,'w'),indent=2)
        out=runs/name; out.mkdir(parents=True, exist_ok=True)
        cmd=[args.exe,'--input',str(inp),'--output',str(out),'--face-tiling','--hardest-first',
             '--hardest-first-seconds',str(args.seconds),
             '--hardest-first-batch','8','--hardest-first-probe-seconds','2',
             '--hardest-first-max-trials-per-frame','0','--checkpoint-every-sec','0',
             '--threads',str(args.threads),'--hardest-first-progress-every-sec','10']
        progress_log.write(f"START {name} weights={wa},{wc},{ws},{wh} seconds={args.seconds} time={time.strftime('%F %T')}\n")
        t0=time.time()
        with open(out/'stdout.txt','w') as so, open(out/'stderr.txt','w') as se:
            try:
                r=subprocess.run(cmd,cwd=Path(__file__).resolve().parent.parent,stdout=so,stderr=se,timeout=args.seconds+120)
                code=r.returncode
            except subprocess.TimeoutExpired:
                code=-999
        elapsed=time.time()-t0
        entry={'name':name,'weights':{'area':wa,'concavity':wc,'slenderness':ws,'height':wh},
               'exit':code,'elapsed':elapsed}
        rp=out/'hardest_first_result.json'
        if rp.exists():
            d=json.load(open(rp))
            st=d.get('statistics',{})
            entry.update({
                'found':d.get('found'), 'timed_out':d.get('timed_out'),
                'best_partial_parts':d.get('best_partial_parts'),
                'total_parts':d.get('total_parts'),
                'elapsed_sec':d.get('elapsed_sec'),
                'state_expansions':st.get('state_expansions'),
                'type_branch_attempts':st.get('type_branch_attempts'),
                'candidate_trials':st.get('candidate_trials'),
                'backtracks':st.get('backtracks'),
                'max_depth':st.get('max_depth'),
                'max_backtrack_depth':st.get('max_backtrack_depth'),
                'async_merged_candidates':st.get('async_merged_candidates'),
                'remaining':d.get('best_partial_remaining'),
            })
        else:
            entry['error']='no result.json'
        summary.append(entry)
        json.dump(summary,open(exp/'summary.json','w'),indent=2)
        progress_log.write(f"DONE  {name} exit={code} best={entry.get('best_partial_parts')} elapsed={elapsed:.1f} time={time.strftime('%F %T')}\n")
    progress_log.write("ALL_DONE\n")
    print(json.dumps(summary,indent=2))

if __name__=='__main__': main()
