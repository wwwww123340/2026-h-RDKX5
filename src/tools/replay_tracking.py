"""Replay saved detections with the same time and verification gates as live tracking."""

# Source layout: support direct scripts and unittest from src/.
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
_SRC = _ROOT / 'src'
for _p in (str(_SRC / 'control'), str(_SRC / 'hardware'), str(_SRC / 'apps'), str(_SRC / 'tools'), str(_SRC / 'analysis')):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))
_v = str(_SRC / 'vision')
if _v not in _sys.path:
    _sys.path.append(_v)
if str(_SRC) not in _sys.path:
    _sys.path.insert(0, str(_SRC))
from collections import Counter
import csv
import json
from pathlib import Path
from control.tracking import BallTrack


def replay(source,output):
    kf=BallTrack()
    counts=Counter()
    calls=accepted=old_valid=recovered=dropped=total=0
    with open(source,newline='') as src,open(output,'w',newline='') as dest:
        writer=csv.writer(dest)
        writer.writerow(['seq','stamp','source','cv_mm','reference_yolo_mm','request_yolo',
                         'measured_mm','estimate_mm','velocity_mm_s'])
        for row in csv.DictReader(src):
            t=float(row['stamp'])
            cv=float(row['cv_mm']) if row['cv_mm'] else None
            y=float(row['yolo_mm']) if row['yolo_mm'] else None
            ok=row['status']!='rail_missing'
            run=ok and kf.needs_yolo(t,cv)
            z=kf.update(t,cv,y if run else None,rail_ok=ok,
                        ambiguous=run and row['status']=='ambiguous')
            counts[kf.source]+=1
            total+=1
            calls+=int(run)
            accepted+=int(z is not None)
            old_valid+=int(y is not None)
            recovered+=int(z is not None and y is None)
            dropped+=int(z is None and y is not None)
            writer.writerow([row['seq'],t,kf.source,cv,y,int(run),z,
                             *(kf.state if kf.state is not None else [None,None])])
    return dict(rows=total,yolo_only_valid=old_valid,hybrid_valid=accepted,
                extra_candidates=recovered,previously_valid_rejected=dropped,
                simulated_yolo_calls=calls,sources=dict(counts))


if __name__=='__main__':
    root=Path(__file__).resolve().parents[2] / 'data' / 'fixtures'
    summary=replay(root/'rolling_pair.compare.csv',root/'rolling_replay.csv')
    print(json.dumps(summary,indent=2))
    (root/'rolling_replay.json').write_text(json.dumps(summary,indent=2))
