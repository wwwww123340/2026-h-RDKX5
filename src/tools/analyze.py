"""Reproduce the paired displacement/shaft plots from the two passive runs."""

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
from pathlib import Path
import json
import numpy as np

ROOT=Path(__file__).resolve().parents[2] / 'evidence' / 'balance'


def extract(name,t0,sign):
    a=np.genfromtxt(ROOT/('manual_'+name+'.csv'),delimiter=',',skip_header=1)
    t,x,p=a.T[:3]
    stationary=(t>=t0-2)&(t<t0)
    x0,p0=np.median(x[stationary]),np.median(p[stationary])
    delta=x-x0
    # For this short arc only, approximate PWM duty change by a fraction of a turn.
    angle=3.6*(p-p0)
    j=next(i for i in np.where((t>t0)&(t<t0+4))[0] if np.all(delta[i:i+3]*sign>=1))
    raw=np.loadtxt(ROOT/('manual_'+name+'.edges'),skiprows=1,dtype=np.int64)
    sequence=raw[:,3]
    result=dict(source=name,start_mm=x0,start_duty_pct=p0,threshold_s=t[j],
                detection_mm=x[j],duty_pct=p[j],shaft_deg=round(angle[j],3),
                missing_events=int(sequence.max()-len(np.unique(sequence))),
                out_of_order=int(np.sum(np.diff(sequence)<0)))
    return result,t-t[j],delta,angle


def panel(title,info,ts,x,theta):
    def px(t):return 82+(t+3)*202
    parts=['<svg viewBox="0 0 952 412" role="img" aria-label="'+title+'">']
    for top,values,limit,unit,color in [(38,theta,12,'轴角变化 (°)','#00756b'),(233,x,50,'球位移 (mm)','#2456b0')]:
        parts.append(f'<text x="8" y="{top-14}" font-weight="bold" fill="{color}">{unit}</text>')
        for v in [-limit,0,limit]:
            y=top+68-v/limit*68
            parts.append(f'<path d="M82 {y} H890" stroke="#d8e2e8"/><text x="70" y="{y+5}" text-anchor="end">{v}</text>')
        pts=[]
        for t,v in zip(ts,values):
            if -3<=t<=1 and np.isfinite(v):
                pts.append(f'{px(t):.1f},{top+68-np.clip(v/limit,-1,1)*68:.1f}')
        parts.append(f'<polyline points="{" ".join(pts)}" stroke="{color}" stroke-width="3" fill="none"/>')
    for tick in [-3,-2,-1,0,1]:
        parts.append(f'<text x="{px(tick)}" y="396" text-anchor="middle">{tick} s</text>')
    parts.append('<path d="M688 33 V370" stroke="#cb6730" stroke-width="2" stroke-dasharray="6 5"/><text x="696" y="22" fill="#af451e">达到 1 mm</text></svg>')
    return f'<section><h2>{title}　{info["shaft_deg"]:+.1f}°</h2><p>编码器占空比从 {info["start_duty_pct"]:.2f}% 变为 {info["duty_pct"]:.2f}%</p>'+''.join(parts)+'</section>'


if __name__=='__main__':
    data={}
    panels=[]
    for key,title,name,t0,sign in [('left','右端抬高，球向左滚','6069268147310',97,-1),
                                    ('right','右端降低，球向右滚','6192511198095',5,1)]:
        r,t,x,theta=extract(name,t0,sign)
        data[key]=r
        panels.append(panel(title,r,t,x,theta))
    mid=(data['left']['duty_pct']+data['right']['duty_pct'])/2
    data['midpoint_pct']=mid
    (ROOT/'sampling.json').write_text(json.dumps(data,indent=2),encoding='utf8')
    html="""<!doctype html><html lang="zh"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>杆球平衡 · 手动采样</title><style>
body{font:16px/1.6 system-ui,"Microsoft YaHei",sans-serif;background:#f3f6f9;color:#162f45;margin:0}
main{max-width:980px;margin:auto;padding:30px 5%}h1{font-size:30px}h2{font-size:21px;margin:0}p{margin:8px 0 16px}
section{background:white;padding:24px;border:1px solid #dbe2e8;margin:22px 0;border-radius:12px}
svg{width:100%;font-size:16px;fill:#394e61}b{color:#006459}
</style><main><b>RDK X5　/　手动标定</b><h1>钢珠开始滚动时，电机轴转了多少？</h1>
<p>各取移动前 2 秒的中位数为起点。钢珠连续 3 帧向同一方向位移至少 1 mm，首帧定为 0 秒。两次起点不同，图中给出相对变化。轴角由编码器占空比变化估算，球位移按相邻标线间隔 50 mm 换算。</p>"""
    html+=''.join(panels)
    html+=f'<p>两个触发点的占空比中点约为 {mid:.2f}%。它只能作为下一次找水平位置的参考。每侧各一次，手调速度、机构间隙和钢珠惯性都会影响读数。轴角不等于轨道倾角。球位移图显示 ±50 mm 内的部分。</p>'
    html+='<p>第一组完整日志缺 1 个事件，在所选动作之前。第二组后段信号中断。图中使用两组有效时间段的 PWM 中位数，未用缺失的事件插补位置。</p></main></html>'
    (ROOT/'sampling.html').write_text(html,encoding='utf8')
