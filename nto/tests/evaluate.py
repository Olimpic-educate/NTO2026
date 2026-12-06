#!/usr/bin/env python3
"""Offline judge-style check; NEVER import or run inside the mission node."""
import argparse, itertools, json, math
from pathlib import Path

def evaluate(truth, result):
    if result.get('frame_id')!='aruco_map': raise ValueError('Wrong frame_id')
    actual=truth['supports']; detected=result.get('supports',[]); ids=[s['id'] for s in detected]
    if len(set(ids))!=len(ids): raise ValueError('Duplicate support id')
    lookup={s['id']:s for s in detected}; records={}; issues=[]
    for r in result.get('insulators',[]):
        key=(r['support_id'],r['number'])
        if key in records: issues.append('Duplicate '+str(key)); continue
        s=lookup.get(key[0]);
        if s is None or key[1] not in range(1,5): issues.append('Invalid '+str(key)); continue
        if not math.isclose(s['x'],r['support_x'],abs_tol=1e-6) or not math.isclose(s['y'],r['support_y'],abs_tol=1e-6): issues.append('Inconsistent coordinate '+str(key)); continue
        records[key]=r
    best=[]; best_score=(0,0.)
    for k in range(1,min(len(actual),len(detected))+1):
        for ai in itertools.combinations(range(len(actual)),k):
            for di in itertools.permutations(range(len(detected)),k):
                pairs=[]
                for a,d in zip(ai,di):
                    e=math.hypot(actual[a]['base_center'][0]-detected[d]['x'],actual[a]['base_center'][1]-detected[d]['y']); pairs.append((a,d,e))
                if any(e>.2 for a,d,e in pairs): continue
                score=(k,-sum(e for a,d,e in pairs))
                if score>best_score: best_score=score; best=pairs
    good=0; report=[]
    for a,d,e in best:
        t=actual[a]; p=detected[d]; correct=[]
        for num,obj in t['insulators'].items():
            r=records.get((p['id'],int(num)))
            if r and r['color']==obj['color'] and r['state'].casefold()==obj['state'].casefold(): good+=1; correct.append(int(num))
        report.append({'reference':t['id'],'detected':p['id'],'error_m':e,'correct_numbers':correct})
    return {'matched_supports':len(best),'correct_insulators':good,'criterion_5_2':len(best),'criterion_5_3':good*.75,'subtotal_out_of_12':len(best)+good*.75,'matches':report,'issues':issues}

if __name__=='__main__':
    ap=argparse.ArgumentParser(); ap.add_argument('truth',type=Path); ap.add_argument('results',type=Path); a=ap.parse_args(); print(json.dumps(evaluate(json.loads(a.truth.read_text()),json.loads(a.results.read_text())),ensure_ascii=False,indent=2))
