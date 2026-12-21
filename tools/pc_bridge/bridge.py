"""PC bridge. Default is input display only; --control requires physical K3 confirmations."""
import argparse
import ctypes
import json
import math
import struct
import time
from pathlib import Path
from datetime import datetime
from contextlib import ExitStack
import serial
from serial.tools import list_ports
from native import Controller, STATES, FAULTS
from wire import InputParser, Freshness, CanParser, can_packet

ROOT=Path(__file__).resolve().parents[2]
INSTRUCTIONS={
 'CENTER':'摆正车把和前轮，静止后长按主板K3约1.5秒，再松开。',
 'MANUAL_LEFT':'电机失能。手动将前轮向左转约5度，停稳后长按K3，再松开。',
 'RETURN_CENTER':'手动将前轮回正，长按K3确认，再松开。',
 'READY':'车把回正，调整k约+0.5、theta约0，使beta接近0；长按K3并持续按住才跟随。',
 'PRIME':'正在以零力矩准备使能；松开K3即停止。',
 'ACTIVE':'受限跟随中：持续按住K3；松手停止。K4重新标定，Ctrl+C退出。',
 'STOPPING':'正在等待电机失能确认。'}

def port_for(vid,pid,requested=None):
    matches=[p for p in list_ports.comports() if p.vid==vid and p.pid==pid and (requested is None or p.device==requested)]
    if len(matches)!=1:raise RuntimeError(f'需要唯一USB设备 {vid:04X}:{pid:04X}，实际找到{len(matches)}个')
    return matches[0].device

def open_port(name,baud):
    p=serial.Serial(port=None,baudrate=baud,timeout=0,write_timeout=.02)
    p.dtr=False;p.rts=False;p.port=name;p.open();p.reset_input_buffer()
    return p

class MotorLink:
    def __init__(self,port,native,log,clock):
        self.port=port;self.native=native;self.log=log;self.clock=clock
        self.parser=CanParser();self.feedback=None;self.rx_at=0.;self.rx_seq=0
    def send(self,kind,torque=0.,rid=0):
        if self.port.out_waiting:raise RuntimeError('CAN发送队列尚未清空')
        data=self.native.packet(kind,torque,rid)
        packet=can_packet(0x7ff if kind in ('query','read','timeout_write') else 1,data)
        if self.port.write(packet)!=len(packet):raise RuntimeError('CAN数据未完整写出')
        self.log('tx',command=kind,data=data.hex())
    def poll(self,stopping=False):
        count=self.port.in_waiting
        if count>1024:raise RuntimeError('CAN反馈积压，停止使用旧数据')
        raw=self.port.read(count)
        replies=self.parser.feed(raw)
        for data in replies:
            feedback=self.native.decode(data)
            self.log('rx',data=data.hex(),feedback=feedback)
            if feedback is not None:
                self.feedback=feedback;self.rx_at=self.clock();self.rx_seq+=1
        mixed=any(word in raw for word in (b'Commands:',b'Motor Mode',b'Setup Mode',b'Exit to Menu'))
        if count>64 or self.parser.errors or mixed:
            self.log('unexpected_can_stream',raw=raw.hex(),parser_errors=self.parser.errors)
            # A matching disabled ACK is still useful during an emergency stop.
            # Normal configuration/control always rejects mixed UART/CAN traffic.
            if not stopping:
                if mixed:raise RuntimeError('CAN中混有串口调试菜单；断电后拔掉USB-CAN的RX/TX/GND三针线，保留H/L两针线')
                if count>64:raise RuntimeError('CAN反馈积压，停止使用旧数据')
                raise RuntimeError('CAN反馈帧损坏或总线包含非预期帧')
        return replies
    def exchange(self,kind,predicate,rid=0):
        for _ in range(3):
            self.poll()
            self.send(kind,rid=rid)
            deadline=self.clock()+.10
            while self.clock()<deadline:
                for data in self.poll():
                    if predicate(data):return data
                time.sleep(.001)
        raise RuntimeError(f'电机请求超时: {kind} RID={rid}')
    def configure(self):
        def disabled(data):
            f=self.native.decode(data)
            return f is not None and f['status']==0
        self.exchange('disable',disabled)
        expected={8:1,7:0,10:1,21:self.native.pmax,22:self.native.vmax,23:self.native.tmax}
        for rid,value in expected.items():
            data=self.exchange('read',lambda d,rid=rid:d[:4]==bytes([1,0,0x33,rid]),rid)
            actual=struct.unpack('<f' if rid in (21,22,23) else '<I',data[4:])[0]
            if not math.isfinite(actual) or abs(actual-value)>1e-4:raise RuntimeError(f'电机参数不匹配 RID={rid}: {actual} != {value}')
            self.log('parameter',rid=rid,value=actual)
        self.send('timeout_write')
        time.sleep(.005)
        d=self.exchange('read',lambda d:d[:4]==bytes([1,0,0x33,9]),9)
        if int.from_bytes(d[4:],'little')!=self.native.timeout_counts:raise RuntimeError('电机通信超时设置读回失败')
        self.exchange('query',disabled)
        self.log('configured',watchdog_ms=self.native.timeout_counts*.05)
    def stop(self):
        # Purge unsent host bytes, then request disable repeatedly for a bounded time.
        confirmed=False
        try:
            self.port.reset_output_buffer()
            self.port.reset_input_buffer();self.parser=CanParser()
            self.feedback=None
            deadline=self.clock()+.25
            while self.clock()<deadline:
                self.send('disable')
                until=self.clock()+.02
                while self.clock()<until:
                    self.poll(stopping=True)
                    if self.feedback is not None and self.feedback['status']==0:
                        confirmed=True;break
                    time.sleep(.001)
                if confirmed:break
        except Exception as e:self.log('stop_error',message=str(e))
        self.log('stop',disabled_feedback_confirmed=confirmed)
        print('已收到电机失能反馈。' if confirmed else '未收到失能确认，请断开电机动力电源。',flush=True)
        return confirmed

def monitor(port,native,seconds,log):
    parser=InputParser();fresh=Freshness();started=time.perf_counter();shown=0.;count=0
    deadline=started+3
    while not seconds or time.perf_counter()-started<seconds:
        now=time.perf_counter();frames=parser.feed(port.read(port.in_waiting))
        for f in frames:
            fresh.accept(f,now);count+=1
        if frames:
            if now-shown>=.2:
                f=frames[-1];v=native.preview(f)
                print(f'RAW {f.a:4d} {f.k:4d} {f.theta:4d} | K3={f.keys&1} K4={int(bool(f.keys&2))} | valid={f.flags&7:03b} | '+
                      (f'alpha={v[0]:+.2f} k={v[1]:+.3f} theta={v[2]:+.2f} beta={v[3]:+.2f}' if v else 'INPUT INVALID'),flush=True)
                log('inputs',seq=f.seq,tick=f.tick,raw=[f.a,f.k,f.theta],flags=f.flags,keys=f.keys,preview=v)
                shown=now
        if fresh.last is not None:fresh.check(now)
        elif now>deadline:raise RuntimeError('3秒内没有输入帧，请确认PC输入固件及PA9→DAP U_RX接线')
        time.sleep(.001)
    log('monitor_completed',frames=count,parser_errors=parser.errors)
    if count<10 or parser.errors:raise RuntimeError('输入流验证未通过')
    print(f'输入流通过：{count}帧；未打开电机串口。',flush=True)

def check_links(inputs,motor,native,seconds,log):
    """Exercise both data paths with the motor disabled throughout."""
    motor.configure()
    inputs.reset_input_buffer()
    parser=InputParser();fresh=Freshness();start=time.perf_counter();last_query=0.;count=0
    rx_start=motor.rx_seq
    while time.perf_counter()-start<seconds:
        now=time.perf_counter();motor.poll()
        n = inputs.in_waiting

# 少量瞬时积压在 Windows 下很正常，记录但不中止
    if n > 44:
        log('input_backlog', bytes=n)

# 只有严重积压才认为通信/调度异常
    if n > 220:
        raise RuntimeError('输入严重积压，停止跟随')

        frames = parser.feed(inputs.read(n))
        if parser.errors:raise RuntimeError('输入校验失败')
        for f in frames:
            fresh.accept(f,now);count+=1
            if f.flags!=7:raise RuntimeError('输入无效或主板采样超时')
        if fresh.last is not None:fresh.check(now)
        elif now-start>1:raise RuntimeError('没有主板输入')
        if motor.feedback is None or now-motor.rx_at>native.rx_timeout_ms/1000:
            raise RuntimeError('电机反馈超时')
        if motor.feedback['status']!=0:raise RuntimeError('电机未保持失能')
        if now-last_query>=native.period_ms/1000:
            motor.send('query');last_query=now
        time.sleep(.001)
    if count<10 or motor.rx_seq-rx_start<10:raise RuntimeError('有效样本不足')
    log('links_checked',input_frames=count,motor_frames=motor.rx_seq-rx_start,
        input_errors=parser.errors,can_errors=motor.parser.errors,motor=motor.feedback)
    print(f'双向链路通过：输入{count}帧，电机反馈{motor.rx_seq-rx_start}帧；全程失能。',flush=True)

def control(inputs,motor,native,seconds,log):
    motor.configure()
    inputs.reset_input_buffer()
    parser=InputParser();fresh=Freshness();start=time.perf_counter()
    last_state=None;shown=0.;warmup=0;released=False;native.lib.bridge_reset()
    deadline=start+3
    while not seconds or time.perf_counter()-start<seconds:
        now=time.perf_counter();motor.poll()
        n=inputs.in_waiting
        if n>44:raise RuntimeError('输入积压超过两帧，停止跟随')
        frames=parser.feed(inputs.read(n))
        if parser.errors:raise RuntimeError('输入校验失败')
        for f in frames:
            fresh.accept(f,now)
            if f.flags!=7:raise RuntimeError('输入无效或主板采样超时')
        if fresh.last is not None:fresh.check(now)
        elif now>deadline:raise RuntimeError('等待主板输入超时')
        if not frames:
            time.sleep(.001);continue
        f=frames[-1]
        # Do not lose a release/stop edge when USB groups two input frames.
        if last_state in ('PRIME','ENABLING','ACTIVE') and any((x.keys&1)==0 or x.keys&2 for x in frames):
            raise RuntimeError('操作者松开K3或按下K4，停止跟随')
        warmup+=len(frames)
        if not f.keys:released=True
        if warmup<30 or not released:
            motor.send('query')
            if now>deadline:raise RuntimeError('启动前请先松开K3和K4')
            continue
        if motor.feedback is None or now-motor.rx_at>native.rx_timeout_ms/1000:
            raise RuntimeError('电机反馈超时')
        tick=int((now-start)*1000)&0xffffffff
        rx=int((motor.rx_at-start)*1000)&0xffffffff
        result=native.step(tick,f,motor.feedback,rx,motor.rx_seq)
        state=STATES[result['state']]
        if state!=last_state:
            print(state+'：'+INSTRUCTIONS.get(state,''),flush=True);last_state=state
        if result['state']==9:raise RuntimeError('控制器故障：'+FAULTS[result['fault']])
        action=['query','disable','torque','enable','torque'][result['action']]
        motor.send(action,result['torque'])
        log('control',input_seq=f.seq,keys=f.keys,**result)
        if now-shown>=.2:
            print(f"alpha={result['alpha']:+.2f} k={result['k']:+.3f} theta={result['theta']:+.2f} | beta={result['beta']:+.2f} ref={result['ref']:+.2f} actual={result['actual']:+.2f} | {state}",flush=True)
            shown=now

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    modes=ap.add_mutually_exclusive_group()
    modes.add_argument('--control',action='store_true',help='配置电机；需现场K3中心/方向确认和按住运行')
    modes.add_argument('--check-links',action='store_true',help='检查两条数据链路，全程失能，默认3秒')
    ap.add_argument('--seconds',type=float,default=0)
    ap.add_argument('--input-port');ap.add_argument('--motor-port')
    args=ap.parse_args()
    if not math.isfinite(args.seconds) or args.seconds<0:ap.error("seconds必须为非负有限数")
    out=ROOT/'output/pc-bridge'/datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    out.mkdir(parents=True,exist_ok=False)
    native=Controller();link=None;result=0
    with (out/'events.jsonl').open('w',encoding='utf-8') as file, ExitStack() as stack:
        def log(kind,**fields):
            file.write(json.dumps(dict(time=time.perf_counter(),kind=kind,**fields),ensure_ascii=False)+'\n')
            file.flush()
        try:
            # Improve Windows wait resolution. All deadlines still use elapsed monotonic time.
            if hasattr(ctypes,'windll'):
                if ctypes.windll.winmm.timeBeginPeriod(1)==0:stack.callback(ctypes.windll.winmm.timeEndPeriod,1)
            input_name=port_for(0x0d28,0x0204,args.input_port)
            inputs=stack.enter_context(open_port(input_name,115200))
            print('输入端口：'+input_name+'；日志：'+str(out),flush=True)
            if args.control or args.check_links:
                name=port_for(0x2e88,0x4603,args.motor_port)
                port=stack.enter_context(open_port(name,921600))
                link=MotorLink(port,native,log,time.perf_counter)
                print('电机端口：'+name,flush=True)
                if args.check_links:check_links(inputs,link,native,args.seconds or 3,log)
                else:
                    print('首次目标±3度、力矩请求±0.8Nm；K3持续按住才运行。',flush=True)
                    control(inputs,link,native,args.seconds,log)
            else:monitor(inputs,native,args.seconds,log)
        except KeyboardInterrupt:log('exit',reason='Ctrl+C');print('退出。',flush=True)
        except Exception as e:
            log('failure',message=str(e));print('已中止：'+str(e),flush=True)
            result=1
        finally:
            if link is not None and not link.stop():result=1
    return result

if __name__=='__main__':raise SystemExit(main())
