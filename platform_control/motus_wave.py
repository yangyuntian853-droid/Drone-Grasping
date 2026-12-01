#!/usr/bin/env python3
"""MOTUS six-DOF trajectory export and documented UDP follow-mode interface.

Public input/script order: RX, RY, RZ in degrees; TX, TY, TZ in millimetres.
Wire translations are converted to metres. No network is used by generate/check.
"""
import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import random
import socket
import struct
import time

AXES = ('RX', 'RY', 'RZ', 'TX', 'TY', 'TZ')
DT = .01
POSITION_LIMITS = (12., 12., 14., 100., 100., 80.)
VELOCITY_LIMITS = (20., 20., 20., 200., 200., 200.)
ACCELERATION_LIMITS = (30., 30., 30., 2941.995, 2941.995, 2941.995)
STATUSES = {2:'上升中',3:'已到中位',4:'随动中',5:'指令运行中',12:'回落中',
            13:'底位',14:'回中中',15:'寻底中',33:'紧急停机',55:'初始化完成'}


def six(values):
    if len(values) != 6 or not all(math.isfinite(v) for v in values):
        raise ValueError('需要六个有限数值，顺序为 RX RY RZ TX TY TZ')
    return tuple(float(v) for v in values)


def wire_pose(pose):
    pose = six(pose)
    return pose[:3]+tuple(value/1000. for value in pose[3:])


def encode_command(command, pose=(0.,)*6, timestamp=0, byte_order='little', packet_id=55):
    if command not in (2,3,4,6,7,9):
        raise ValueError('仅实现手册明确列出的回中、急停、寻底、上升、下降、随动指令')
    if not 0<=packet_id<=255 or not 0<=timestamp<=0xffffffff:
        raise ValueError('ID 或 uint32 时间戳越界')
    prefix = '<' if byte_order=='little' else '>'
    dofs = wire_pose(pose) if command==9 else (0.,)*6
    # Header 8 + six float[6] groups 144 + two float[3] groups 24 + uint32 4.
    return struct.pack(prefix+'6Bh42fI',packet_id,command,0,0,0,0,0,
                       *dofs,*((0.,)*36),timestamp)


@dataclass(frozen=True)
class Feedback:
    status: int
    pose: tuple
    errors: tuple
    motor_codes: tuple
    torques: tuple
    version: int
    timestamp: int


def decode_feedback(packet, byte_order='little', packet_id=55):
    if len(packet)!=108:
        raise ValueError(f'反馈长度应为108字节，实际{len(packet)}')
    prefix = '<' if byte_order=='little' else '>'
    values = struct.unpack(prefix+'4B24f2I',packet)
    if values[0]!=packet_id:
        raise ValueError('反馈 ID 与配置不符')
    if not all(math.isfinite(v) for v in values[4:28]):
        raise ValueError('反馈包含 NaN 或无穷值，请核对字节序')
    raw = values[4:10]
    pose = raw[:3]+tuple(v*1000. for v in raw[3:])
    return Feedback(values[1],pose,values[10:16],values[16:22],values[22:28],values[28],values[29])


class Wave:
    def __init__(self, amplitudes, period=6., mode='multisine', seed=7):
        self.amplitudes = six(amplitudes)
        if period<=0 or not math.isfinite(period) or any(a<0 for a in self.amplitudes):
            raise ValueError('周期必须大于零，幅度必须非负')
        if mode not in ('multisine','irregular'):
            raise ValueError('波形必须为 multisine 或 irregular')
        for name,value,limit in zip(AXES,self.amplitudes,POSITION_LIMITS):
            if value>limit:
                raise ValueError(f'{name} 幅度上界 {value} 超过手册边界 {limit}')
        rng = random.Random(seed)
        if mode=='multisine':
            ratios, weights = [1.,1.73,2.91],[1.,.45,.22]
        else:
            ratios = [.45+i*(3.5-.45)/31 for i in range(32)]
            weights = [math.sqrt(r**-5*math.exp(-1.25*r**-4)) for r in ratios]
        norm=sum(weights)
        self.components=[(2*math.pi*r/period,w/norm,[rng.uniform(0,2*math.pi) for _ in AXES])
                         for r,w in zip(ratios,weights)]
        if max(w for w,_,_ in self.components)>=math.pi/DT:
            raise ValueError('波浪频率超过100Hz采样的奈奎斯特频率')

    def state(self,t):
        position,velocity,acceleration=[],[],[]
        for axis,amplitude in enumerate(self.amplitudes):
            position.append(amplitude*sum(a*math.sin(w*t+p[axis]) for w,a,p in self.components))
            velocity.append(amplitude*sum(a*w*math.cos(w*t+p[axis]) for w,a,p in self.components))
            acceleration.append(-amplitude*sum(a*w*w*math.sin(w*t+p[axis]) for w,a,p in self.components))
        return position,velocity,acceleration


def connect(start,end,duration):
    """Quintic connection matching position, velocity and acceleration at both ends."""
    if duration<=0 or not math.isfinite(duration):
        raise ValueError('中位连接段时长必须大于零')
    count=round(duration/DT)
    if count<1 or abs(count*DT-duration)>1e-8:
        raise ValueError('时间必须是0.01秒的整数倍')
    coefficients=[]
    for axis in range(6):
        c0=start[0][axis]
        c1=start[1][axis]*duration
        c2=.5*start[2][axis]*duration**2
        p=end[0][axis]-c0-c1-c2
        v=end[1][axis]*duration-c1-2*c2
        a=end[2][axis]*duration**2-2*c2
        coefficients.append((c0,c1,c2,10*p-4*v+.5*a,-15*p+7*v-a,6*p-3*v+.5*a))
    return [tuple(sum(c[k]*(i/count)**k for k in range(6)) for c in coefficients)
            for i in range(count)]


def make_trajectory(wave,duration=30.,entry=3.,exit_time=3.):
    if duration<=0 or not math.isfinite(duration):
        raise ValueError('正式波段时长必须为正数')
    count=round(duration/DT)
    if count<1 or abs(count*DT-duration)>1e-8:
        raise ValueError('正式波段时长必须是0.01秒的整数倍')
    zero=((0.,)*6,)*3
    rows=connect(zero,wave.state(0),entry)
    rows.extend(tuple(wave.state(i*DT)[0]) for i in range(count))
    rows.extend(connect(wave.state(duration),zero,exit_time))
    rows.append((0.,)*6)
    validate(rows)
    return rows


def validate(rows):
    if len(rows)<3:
        raise ValueError('轨迹至少需要3行')
    rows=[six(row) for row in rows]
    if any(abs(v)>1e-5 for v in rows[0]+rows[-1]):
        raise ValueError('轨迹首尾必须回到中位零姿态')
    velocity=[tuple((b-a)/DT for a,b in zip(left,right)) for left,right in zip(rows,rows[1:])]
    acceleration=[tuple((b-a)/DT for a,b in zip(left,right)) for left,right in zip(velocity,velocity[1:])]
    report={}
    for name,series,limits in [('position',rows,POSITION_LIMITS),('velocity',velocity,VELOCITY_LIMITS),
                                ('acceleration',acceleration,ACCELERATION_LIMITS)]:
        maxima=[max(abs(row[i]) for row in series) for i in range(6)]
        for i,(value,limit) in enumerate(zip(maxima,limits)):
            if value>limit+1e-5:
                raise ValueError(f'{AXES[i]} {name}={value:.4f} 超过手册边界 {limit}，请减小幅度或增大周期/连接段时长')
        report[name+'_max']=dict(zip(AXES,maxima))
    return dict(sample_interval_ms=10,rows=len(rows),duration_sec=(len(rows)-1)*DT,**report)


def save_script(path,rows):
    path.parent.mkdir(parents=True,exist_ok=True)
    # Manual pp.15-16: no header, seven comma-separated columns, degrees/mm/effect.
    text='\n'.join(','.join(f'{v:.9f}' for v in row)+',0' for row in rows)+'\n'
    path.write_text(text,encoding='ascii')


def load_script(path):
    rows=[]
    for index,line in enumerate(path.read_text(encoding='utf-8-sig').splitlines(),1):
        if not line.strip():
            continue
        values=[float(value.strip()) for value in line.split(',')]
        if len(values)!=7 or values[6]!=0.:
            raise ValueError(f'第{index}行应为7列，特效列必须为0')
        rows.append(six(values[:6]))
    validate(rows)
    return rows


def receive(sock,remote,byte_order,packet_id):
    latest=None
    while True:
        try:
            packet,source=sock.recvfrom(4096)
        except BlockingIOError:
            return latest
        if source==remote:
            latest=decode_feedback(packet,byte_order,packet_id)


def stream(rows,local,remote,byte_order,packet_id,time_unit,timeout=.2):
    """Requires fresh middle-state feedback before sending any follow command."""
    validate(rows)
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        sock.bind(local)
        sock.setblocking(False)
        feedback=None
        deadline=time.monotonic()+3.
        while time.monotonic()<deadline:
            feedback=receive(sock,remote,byte_order,packet_id)
            if feedback is not None:
                break
            time.sleep(.005)
        if feedback is None:
            raise RuntimeError('未收到平台反馈，未发送运动指令。请确认中位状态、独占10000端口及控制器反馈配置。')
        if feedback.status!=3 or any(feedback.errors):
            raise RuntimeError(f'平台必须处于中位且无故障，当前状态 {feedback.status}')
        start=time.monotonic()
        last_feedback=start
        counter=0
        def send(command,pose=(0.,)*6):
            nonlocal counter
            elapsed=time.monotonic()-start
            timestamp=int(elapsed*(1000 if time_unit=='ms' else 1000000)) if time_unit!='counter' else counter
            sock.sendto(encode_command(command,pose,timestamp&0xffffffff,byte_order,packet_id),remote)
            counter+=1
        try:
            for index,row in enumerate(rows):
                due=start+index*DT
                delay=due-time.monotonic()
                if delay>0:
                    time.sleep(delay)
                elif delay<-.02:
                    raise RuntimeError('发送调度落后超过20ms，终止随动并请求回中')
                update=receive(sock,remote,byte_order,packet_id)
                if update is not None:
                    feedback=update
                    last_feedback=time.monotonic()
                if time.monotonic()-last_feedback>timeout:
                    raise RuntimeError('平台反馈超时，终止随动并请求回中')
                if feedback.status not in (3,4) or any(feedback.errors):
                    raise RuntimeError(f'平台退出中位/随动状态或出现故障，状态 {feedback.status}')
                send(9,row)
        finally:
            # The manual requires returning to middle before changing modes.
            # This is a best-effort request, not proof that the platform arrived.
            send(2)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    sub=parser.add_subparsers(dest='action',required=True)
    generate=sub.add_parser('generate',help='生成可导入 Motus 软件的七列脚本')
    generate.add_argument('--output',type=Path,required=True)
    generate.add_argument('--amplitudes',type=float,nargs=6,default=[2,2,1,10,10,20],metavar=AXES)
    generate.add_argument('--period',type=float,default=6.)
    generate.add_argument('--mode',choices=['multisine','irregular'],default='multisine')
    generate.add_argument('--seed',type=int,default=7)
    generate.add_argument('--duration',type=float,default=30.)
    generate.add_argument('--entry',type=float,default=3.)
    generate.add_argument('--exit',type=float,default=3.)
    check=sub.add_parser('check',help='检查脚本单位、首尾和独立轴边界')
    check.add_argument('script',type=Path)
    follow=sub.add_parser('stream',help='默认只检查；--send 才会发送 UDP')
    follow.add_argument('script',type=Path)
    follow.add_argument('--send',action='store_true')
    follow.add_argument('--local-ip',default='192.168.0.131')
    follow.add_argument('--local-port',type=int,default=10000)
    follow.add_argument('--remote-ip',default='192.168.0.125')
    follow.add_argument('--remote-port',type=int,default=5000)
    follow.add_argument('--byte-order',choices=['little','big'])
    follow.add_argument('--packet-id',type=lambda value:int(value,0),default=55)
    follow.add_argument('--time-unit',choices=['ms','us','counter'])
    args=parser.parse_args()
    try:
        if args.action=='generate':
            wave=Wave(args.amplitudes,args.period,args.mode,args.seed)
            rows=make_trajectory(wave,args.duration,args.entry,args.exit)
            save_script(args.output,rows)
            report=validate(load_script(args.output))
            report.update(core_duration_sec=args.duration,entry_sec=args.entry,exit_sec=args.exit,
                          mode=args.mode,period_sec=args.period,seed=args.seed,
                          amplitudes_deg_mm=dict(zip(AXES,args.amplitudes)))
            args.output.with_suffix('.summary.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
            print(json.dumps(report,ensure_ascii=False,indent=2))
        else:
            rows=load_script(args.script)
            print(json.dumps(validate(rows),ensure_ascii=False,indent=2))
            if args.action=='stream' and args.send:
                if args.byte_order is None or args.time_unit is None:
                    parser.error('手册未明确字节序和时间戳单位，实发须指定 --byte-order 和 --time-unit')
                stream(rows,(args.local_ip,args.local_port),(args.remote_ip,args.remote_port),
                       args.byte_order,args.packet_id,args.time_unit)
    except (ValueError,RuntimeError,OSError) as exc:
        parser.exit(1,f'{exc}\n')


if __name__=='__main__':
    main()
