"""Bounded on-board ball balancing trial. Without --arm: no motor outputs."""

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
import argparse
import csv
import signal
import statistics
import time
import sys
from collections import deque
from contextlib import contextmanager, nullcontext
from pathlib import Path
from control.controller import PD, vision_fault, MAX_POSITION_MM, MAX_SPEED_MM_S
from hardware.shaft import LEVEL_DUTY, encoder, ordered
from vision.vision_stream import stream
from hardware.motor import EN, burst, drive
import control.handoff as handoff
import home as homing


def plan(target, actual, commanded):
    # 4096 encoder counts and nominal 3200 microsteps per revolution.
    if abs(actual)>22 or abs(actual-1.28*commanded)>9:
        raise RuntimeError('Shaft travel or tracking error')
    error=target-actual
    if abs(error)<1.8:
        return 0
    steps=max(-4,min(4,round(error/1.28)))
    return max(-16,min(16,commanded+steps))-commanded


def timeout(*_):
    raise RuntimeError('Time limit')


def center_feedback(window,x,speed):
    """Suppress derivative noise only while five measured positions agree."""
    window.append(x)
    if len(window)==5 and max(window)-min(window)<=.35:
        return statistics.median(window),0.,True
    return x,speed,False


def approach(x,v,origin,duty,offset,coasting,center=False):
    """One-sided trial near the measured rightward release point."""
    absolute=(duty-.60985)*4096
    if max(abs(offset),abs(absolute),abs((duty-origin)*4096))>45:
        raise RuntimeError('Travel reserve reached')
    if abs(offset-(duty-origin)*4096)>10:
        raise RuntimeError('Encoder position disagreement')
    # Aim for the edge of static friction; back off as soon as motion starts.
    if center:
        # Conservative local hold. Remain within the same absolute arc.
        target_duty=LEVEL_DUTY-max(-.004,min(.0015,.00058*x+.00065*v))
    elif x>2 or v>3.5 or coasting:
        target_duty=.6035 if v>1.5 or x>2 else .606
    else:
        target_duty=.6156
    target=round((target_duty-origin)*4096)
    target=max(-36,min(40,target))
    delta=target-offset
    steps=max(-4,min(4,round(delta/1.28)))
    if abs(steps)<2:
        steps=0
    for base in (absolute,offset,(duty-origin)*4096):
        if abs(base+1.28*steps)>43 and abs(base+1.28*steps)>=abs(base):
            raise RuntimeError('Insufficient travel for burst')
    return target,steps


@contextmanager
def log_release(arm,log,snapshot,angle):
    """The drive context exits first, even if it raised a protection fault."""
    try:
        yield
    finally:
        if arm:
            try:
                with open(log.name+'.post.csv','x',newline='') as post:
                    rows=csv.writer(post)
                    rows.writerow(['since_disable_s','x_mm','ab_from_start','duty','status'])
                    start=time.monotonic()
                    while time.monotonic()-start<3:
                        ts,x=snapshot()
                        if ts<start:
                            continue
                        try:
                            ab,d=angle()
                            status='ok' if x is not None else 'no ball'
                        except RuntimeError as exc:
                            rows.writerow([ts-start,x,None,None,str(exc)])
                            break
                        rows.writerow([ts-start,x,ab,d,status])
            except Exception as exc:
                print('Post-run recording failed:',exc,file=sys.stderr)


@contextmanager
def outputs(arm,hybrid,log):
    if not arm:
        yield None
        return
    with (open(log.name+'.timing.csv','x',newline='') if hybrid else nullcontext()) as file:
        pulses=csv.writer(file) if file is not None else None
        if pulses is not None:
            pulses.writerow(['steps','start_write_ns','wake_ns','stop_ns'])
        with drive(timing_log=pulses) as hardware:
            yield hardware


def trial(arm,log,near=False,center=False,hybrid=False,combined=False,wide=False,
          balance30=False,recovery=False,nine=False,predictive=False,cascade=False,plus_one=False):
    if plus_one and (not recovery or not cascade or nine or predictive):
        raise ValueError('Increased launch requires standalone 9.4 cm cascade')
    start_options=dict(nine=nine,plus_one=plus_one)
    if (nine or predictive or cascade) and not recovery or (predictive and (nine or cascade)):
        raise ValueError('Invalid combination of recovery options')
    if cascade:
        from control.cascade import Cascade, POLL_S
    if recovery:
        if wide or balance30 or near or center or combined:
            raise ValueError('Recovery is a standalone short trial')
        import control.recenter as recenter
        combined=True
    origin_x=None
    if balance30:
        if wide or near or center:
            raise ValueError('30 s test requires a near-level return and center control')
        combined=True
    if wide and not combined:
        raise ValueError('Extended return only applies to --home-center')
    if combined:
        near=center=hybrid=True
    pd=PD()
    writer=csv.writer(log)
    writer.writerow(['t','x_mm','v_mm_s','ab','duty','target_ab','commanded','burst','age_ms',
                     'seq','source','kf_speed_mm_s','rail_right_y','rail_left_y',
                     'control_x_mm','control_v_mm_s','steady']+
                    (['return_phase'] if recovery else [])+(['stop_mm'] if predictive or cascade else [])+
                    (['new_frame','goal_counts','shaft_counts','tick_ms'] if cascade else []))
    def guard(item,now):
        if recovery:
            fault=vision_fault(item,now,35. if plus_one else recenter.NINE_OUTER_MM if nine else recenter.OUTER_MM)
            if not fault and item.velocity is not None and abs(item.velocity)>60:
                return 'recovery speed'
            if not fault and origin_x is not None and recenter.outside(item.x,origin_x):
                return 'outside recovery corridor'
            return fault
        return vision_fault(item,now,8. if center else MAX_POSITION_MM)
    with stream(log.name+'.camera',hybrid=hybrid,profile='medium' if hybrid else 'auto',
                guard=guard) as read:
        def snapshot():
            item=read()
            return item.stamp,item.x
        def sample(wait=None):
            item=read() if wait is None else read(wait)
            if item is None:
                if wait is None:
                    raise RuntimeError('Missing camera frame')
                return None
            fault=guard(item,item.done) or guard(item,time.monotonic())
            if fault:
                raise RuntimeError(f'Vision frame {item.seq}: {fault}, x={item.x}')
            return item
        # Let camera startup complete before accumulating encoder events.
        sample()
        with encoder(log.name+'.edges',duration_ms=45000 if balance30 else 15000) as angle:
            positions=[]
            initial=[]
            for i in range(10):
                frame=sample()
                ts,x=frame.stamp,frame.x
                positions.append(x)
                initial.append(angle())
            if max(positions)-min(positions)>2 or time.monotonic()-ts>.09:
                raise RuntimeError('Ball moving, stale or outside start zone')
            idle,duty0=angle()
            if center:
                if any(a!=idle for a,_ in initial):
                    raise RuntimeError('Shaft moving before start')
                duty0=statistics.median(d for _,d in initial)
            window=deque(positions,maxlen=5)
            if combined:
                initial_error=homing.error(duty0)
                handoff.start_check(initial_error,wide,plus_one=plus_one)
                if recovery:
                    origin_x=recenter.check_start(positions,**start_options)
                elif max(map(abs,positions))>5:
                    raise RuntimeError(f'Need ball within 5 mm; measured {min(positions):+.2f} to {max(positions):+.2f} mm')
                if idle or angle.low or angle.high or max(abs(d-duty0)*4096 for _,d in initial)>4:
                    raise RuntimeError('Shaft moved or PWM unstable during start check')
            elif center and (not .602<duty0<.607 or abs(x)>5 or
                           abs(duty0-LEVEL_DUTY)*4096>8):
                raise RuntimeError(f'Need ball near center; x={x:.1f}, duty={duty0:.5f}')
            if near and not center and (not .6045<duty0<.612 or not -32<x<-3):
                raise RuntimeError(f'Need stable ball on low-number side; x={x:.1f}, duty={duty0:.5f}')
            if not near and not .58<duty0<.59:
                raise RuntimeError('Outside calibrated start region')
            print('Start',round(x,2),round(duty0,5),'armed',arm,flush=True)
            def since_idle():
                ab,d=angle()
                return ab-idle,d
            with log_release(arm,log,snapshot,since_idle), outputs(arm,hybrid,log) as hardware:
                if center:
                    # Hardware setup can outlast a camera period. Recheck the
                    # original reference without rebasing the travel budget.
                    fresh=[]
                    for _ in range(9 if combined else 1):
                        frame=sample()
                        offset,d=since_idle()
                        if recovery:
                            recenter.check_start([origin_x,frame.x],**start_options)
                        if ((not recovery and abs(frame.x)>5) or abs(frame.x-x)>1 or offset!=0 or
                                abs(d-duty0)*4096>4 or (not combined and abs(d-LEVEL_DUTY)*4096>8)):
                            raise RuntimeError('Position changed before enable')
                        fresh.append(d)
                    if combined:
                        if angle.low or angle.high:
                            raise RuntimeError('Shaft moved before enable')
                        handoff.start_check(homing.error(statistics.median(fresh)),wide,plus_one=plus_one)
                        if not arm:
                            steps,_=homing.preview(initial_error)
                            if recovery:
                                print('Return preview: start',round(origin_x,2),'mm; launch target limit',recenter.launch_limit(origin_x,**start_options),'counts')
                            print('Preview only. Nominal return',sum(steps),'steps; no handoff without verified arrival')
                            return
                start=time.monotonic()
                stop_at=start+(37.6 if balance30 else 9.65 if combined else 5.7)
                if arm:
                    gpio,wave=hardware
                    if guard(frame,time.monotonic()):
                        raise RuntimeError('Vision expired before enable')
                    signal.signal(signal.SIGALRM,timeout)
                    signal.setitimer(signal.ITIMER_REAL,37.95 if balance30 else 9.95 if combined else 5.95)
                    gpio.output(EN,gpio.HIGH)
                try:
                    base=idle
                    if combined:
                        with open(log.name+'.home.csv','x',newline='') as phase:
                            base,duty0,positions,return_steps=handoff.align(
                                angle,initial_error,wide,sample,
                                lambda n:burst(gpio,wave,n>0,abs(n)),phase,start+6,recovery=recovery,**start_options)
                        if recovery:
                            cls=Cascade if cascade else recenter.PredictiveReturn if predictive else recenter.Return
                            policy=cls(recenter.check_start(positions,**start_options),**start_options)
                            if policy.limit>recenter.launch_limit(origin_x,**start_options):
                                raise RuntimeError('Start shifted into a different release range')
                            level_offset=homing.error(duty0)
                        home,ref=base,duty0
                        window=deque(positions,maxlen=5)
                        print('Home verified, EN held. Return steps',return_steps,
                              'AB',base,'duty',duty0,flush=True)
                    else:
                        time.sleep(.075)
                        home,ref=angle()
                        if abs(home-idle)>(35 if near else 16):
                            raise RuntimeError('Large displacement on enable')
                        print('Enable offset' if arm else 'Preview offset',home-idle,'reference',ref,flush=True)
                    total=used=0
                    coast_until=0
                    pending=None
                    stalled=0
                    control_start=time.monotonic() if combined else start
                    stop_at=min(stop_at,control_start+(31.5 if balance30 else 5.7 if arm else 1.5))
                    prev=control_start
                    wait=None
                    while time.monotonic()<stop_at:
                        item=sample(wait)
                        fresh_frame=item is not None
                        if fresh_frame:
                            frame=item
                        ts,x=frame.stamp,frame.x
                        absolute,duty=angle()
                        now=time.monotonic()
                        if combined:
                            handoff.travel(angle,initial_error,absolute,duty,wide,balancing=True,plus_one=plus_one)
                        actual=absolute-(base if near else home)
                        if near and prev==control_start:
                            total=round((home-base)/1.28)
                        # Check each completed burst against the encoder and
                        # rebase the next prediction on measured displacement.
                        if pending is not None:
                            origin,amount=pending
                            progress=(actual-origin)*(1 if amount>0 else -1)
                            stalled=stalled+1 if progress<=0 else 0
                            if stalled>=2 or progress < -1 or progress>abs(amount)*1.28+4:
                                raise RuntimeError('Burst response outside bounds')
                            pending=None
                        outside_arc=not -45<=actual<=recenter.PLUS_ONE_STOP if plus_one else abs(actual)>(45 if near else 22)
                        if outside_arc or abs(actual-total*1.28)>9:
                            raise RuntimeError('Travel or response limit')
                        total=round(actual/1.28)
                        if abs((duty-(duty0 if near else ref))*4096-actual)>12:
                            raise RuntimeError('AB/PWM disagree')
                        if fresh_frame:
                            value=pd.update(x,ts,now)
                        interval=now-prev
                        if cascade and (guard(frame,now) or abs(pd.speed)>60 or interval>.095):
                            raise RuntimeError('Cascade vision, speed or feedback timeout')
                        if (now-prev>.23 or now-ts>.095 or pd.streak==0 or
                                abs(pd.speed)>MAX_SPEED_MM_S):
                            raise RuntimeError('Vision, speed or pulse limit')
                        prev=now
                        # Positive encoder motion lowers the right end. Use the
                        # unpowered stationary reference as an initial level estimate.
                        target=0 if value is None else max(-18,min(18,
                              idle-home-1.3*x-1.6*pd.speed))
                        if fresh_frame:
                            cx,cv,steady=x,pd.speed,False
                        if cascade:
                            pos=actual+level_offset
                            if fresh_frame:
                                cx,cv,steady=center_feedback(window,x,pd.speed)
                                policy.observe(x,cv,pos,now-control_start,stop_at-now,ts,now,value is not None)
                            steps=policy.tick(pos,now-control_start,stop_at-now,now)
                            if plus_one and steps>0:
                                # A small level offset may consume the last burst's reserve.
                                # Hold at the nearest reachable position until release/timeout.
                                pwm=homing.error(duty)
                                high=max(pos,actual,absolute,initial_error+absolute,pwm,pwm-initial_error)
                                if high+steps*homing.NOMINAL_COUNTS>recenter.PLUS_ONE_PREDICT:
                                    steps=0
                            phase_name=policy.phase
                            target=round(policy.goal-level_offset)
                            # Process an already waiting result before issuing another burst.
                            if read.pending() or time.monotonic()>=stop_at-.05:
                                steps=0
                            wait=0. if steps else POLL_S
                        elif recovery:
                            cx,cv,steady=center_feedback(window,x,pd.speed)
                            target_abs,phase_name=policy.update(x,cv,actual+level_offset,
                                                               now-control_start,stop_at-now,age=now-ts)
                            target=round(target_abs-level_offset)
                            steps=recenter.command(target,actual) if value is not None else 0
                        elif near:
                            if pd.speed>3.5 or x>-1.5:
                                coast_until=now+.45
                            if center and abs(x)>8:
                                raise RuntimeError('Left local hold region')
                            if center and hybrid:
                                cx,cv,steady=center_feedback(window,x,pd.speed)
                            target,steps=approach(cx,cv,duty0,duty,actual,now<coast_until,center)
                            if center and abs(target-actual)<(3 if steady else 4):
                                steps=0
                            if value is None:
                                steps=0
                        else:
                            steps=plan(target,actual,total)
                        if abs(steps)==1:
                            steps=0
                        if used+abs(steps)>135:
                            raise RuntimeError('Pulse budget reached')
                        rail=frame.track
                        row=([round(now-start,4),round(x,3),round(pd.speed,3),
                                         actual,round(duty,6),round(target,2),total,steps,
                                         round((now-ts)*1000,1),frame.seq,frame.source,frame.velocity,
                                         rail.edge(rail.marks[2]),rail.edge(rail.marks[0]),
                                         round(cx,3),round(cv,3),int(steady)]+
                                        ([phase_name] if recovery else [])+
                                        ([policy.stop_mm] if predictive or cascade else [])+
                                        ([int(fresh_frame),policy.goal,round(pos,3),round(interval*1000,3)]
                                         if cascade else []))
                        if not cascade:
                            writer.writerow(row)
                        issued=0
                        if arm and steps and time.monotonic()<stop_at-.05:
                            if combined:
                                handoff.travel(angle,initial_error,absolute,duty,wide,steps=steps,balancing=True,plus_one=plus_one)
                            if guard(frame,time.monotonic()):
                                raise RuntimeError('Vision expired before burst')
                            if not cascade or (not read.pending() and policy.can_finish(steps,time.monotonic())):
                                burst(gpio,wave,steps>0,abs(steps))
                                pending=actual,steps
                                issued=steps
                                used+=abs(steps)
                                total+=steps
                        if cascade:
                            row[7]=issued
                            writer.writerow(row)
                finally:
                    if arm:
                        gpio.output(EN,gpio.LOW)
                        signal.setitimer(signal.ITIMER_REAL,0)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--arm',action='store_true')
    parser.add_argument('--approach',action='store_true')
    parser.add_argument('--center',action='store_true')
    parser.add_argument('--hybrid',action='store_true',help='Use verified OpenCV measurements and medium exposure')
    parser.add_argument('--home-center',action='store_true',help='Verified return and center hold with a single enable')
    parser.add_argument('--recenter',action='store_true',help='Short return from a stationary 8 to 20 mm offset')
    experiments=parser.add_mutually_exclusive_group()
    experiments.add_argument('--nine-cm',action='store_true',help='Isolated 8.8 to 9.2 cm start with --recenter')
    experiments.add_argument('--start-94-plus-one',action='store_true',
                             help='9.3 to 9.5 cm only, +1 degree launch with --recenter --cascade')
    experiments.add_argument('--predictive',action='store_true',help='Experimental braking with standard --recenter')
    parser.add_argument('--cascade',action='store_true',help='Two-rate shaft feedback and predictive braking with --recenter')
    parser.add_argument('--balance-30',action='store_true',
                        help='Near-level return followed by a bounded 31.5 s center test')
    parser.add_argument('--return-10',action='store_true',help='Allow the approved +7.33 degree start arc')
    args=parser.parse_args()
    if args.start_94_plus_one and not (args.cascade and args.recenter):
        parser.error('--start-94-plus-one requires --recenter --cascade')
    if args.cascade and args.predictive:
        parser.error('--cascade includes its own brake policy')
    if (args.nine_cm or args.predictive or args.cascade) and not args.recenter:
        parser.error('Recovery experiments require --recenter')
    if sum([args.approach,args.center,args.home_center,args.balance_30,args.recenter])>1 or (args.return_10 and not args.home_center):
        parser.error('Choose one mode. --return-10 requires --home-center')
    name=('trial_' if args.arm else 'preview_')+str(time.monotonic_ns())+'.csv'
    print(name,flush=True)
    try:
        with open(name,'x',newline='') as log:
            trial(args.arm,log,args.approach or args.center,args.center,args.hybrid,
                  args.home_center,args.return_10,args.balance_30,args.recenter,args.nine_cm,args.predictive,args.cascade,
                  args.start_94_plus_one)
    except BaseException as exc:
        Path(name+'.status').write_text(f'STOP {exc!r}\n')
        raise
    else:
        Path(name+'.status').write_text('Finished\n')
    if args.arm and args.recenter:
        from control.recenter import report
        print(report(name))
    if args.arm and (args.home_center or args.balance_30):
        from tools.balance_report import report
        print(report(name))
