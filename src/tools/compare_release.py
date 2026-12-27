"""Rebuild the six-trial comparison offline. No GPIO or camera access."""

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
import csv
import json
from pathlib import Path
from statistics import median
from release_report import report
from hardware.shaft import LEVEL_DUTY

ROOT=Path(__file__).resolve().parents[2] / 'evidence' / 'balance'
RELEASES=('2755758918054','522194742985','576873286064',
          '315798588992','380829103015','449316297801')
TRIALS=('2365324067490','2534784264688','2668454921051')


def motor_time(number):
    path=ROOT/f'trial_{number}.csv'
    with path.open(newline='') as source:
        rows=list(csv.DictReader(source))
    angles=[360*(float(r['duty'])-LEVEL_DUTY) for r in rows]
    first=next(i for i,r in enumerate(rows)
               if r['return_phase']=='no_motion' and int(r['burst'])<0)
    last=next(i for i in range(first+1,len(rows)-4)
              if all(abs(a)<=.3 for a in angles[i:i+5]))
    return dict(id=number,angle=round(angles[first],2),
                ms=round(1000*(float(rows[last]['t'])-float(rows[first]['t'])),1))


def roll(number,idx):
    name=ROOT/f'release_{number}'
    data=report(str(name))
    start=data['baseline_mm']
    trigger=data['events'][2]
    with Path(str(name)+'.vision.csv').open(newline='') as f:
        frames=list(csv.DictReader(f))
    zero=next(float(f['read_s']) for f in frames if int(f['seq'])==trigger['seq'])
    series=[]
    for f in frames:
        dt=float(f['read_s'])-zero
        if not -.25<=dt<=.65:
            continue
        if f['status']!='ok' or not f['x_mm'] or float(f['age_ms'])>95:
            raise ValueError(f'{name} missing measurement in chart window')
        if series and int(f['seq'])!=prev+1:
            raise ValueError('Frame gap in chart window')
        prev=int(f['seq'])
        series.append([round(dt*1000,1),round(float(f['x_mm']),3)])
    return dict(id=number,label=('左' if start<0 else '右')+str(idx%3+1),
                start=start,early=data['events'][0]['deg_at_read'],deg=trigger['deg_at_read'],
                duration=round(data['from_1mm_to_center_s']*1000,1),
                velocity=data['center_speed_mm_s'],series=series)


def main():
    runs=[roll(n,i) for i,n in enumerate(RELEASES)]
    motors=[motor_time(n) for n in TRIALS]
    with (ROOT/'release_comparison.csv').open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.writer(f)
        w.writerow(['起点侧与序号','采样编号','起点 mm','位移0.3 mm轴角 °','位移1 mm轴角 °',
                    '从1 mm到首次过线 ms','过线速度 mm/s'])
        for r in runs:
            w.writerow([r[k] for k in ('label','id','start','early','deg','duration','velocity')])
    ms=median(r['duration'] for r in runs)
    print('Median time after 1 mm',ms,'ms. Motor returns:',motors)
    page=(ROOT/'release_template.html').read_text(encoding='utf8')
    page=page.replace('<!--RUNS-->',json.dumps(runs,ensure_ascii=False))
    page=page.replace('<!--MOTORS-->',json.dumps(motors))
    (ROOT/'release_comparison.html').write_text(page,encoding='utf8')


if __name__=='__main__':
    main()
