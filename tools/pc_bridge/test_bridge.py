import unittest,struct,binascii,math
from native import Controller
from wire import Frame,InputParser,Freshness,CanParser,can_packet
from bridge import MotorLink
from unittest.mock import patch

def telemetry(seq,tick,a=2875,k=3071,t=2048,flags=7,keys=0):
    b=struct.pack('<2sBBIIHHHBB',b'\xb1\xc4',1,flags,seq,tick,a,k,t,keys,0)
    return b+struct.pack('<H',binascii.crc_hqx(b,0xffff))

def feedback(p=2.85,status=0,v=0,t=0):
    a=round((p+12.5)*65535/25);b=round((v+30)*4095/60);c=round((t+10)*4095/20)
    return bytes([status<<4|1,a>>8,a&255,b>>4,(b&15)<<4|c>>8,c&255,32,31])

class ProtocolTests(unittest.TestCase):
    def test_crc_and_fragmented_stream(self):
        p=InputParser();good=telemetry(10,100)
        self.assertEqual(p.feed(good[:3]),[])
        f=p.feed(good[3:])[0];self.assertEqual((f.seq,f.a,f.flags),(10,2875,7))
        bad=bytearray(telemetry(11,110));bad[13]^=1
        self.assertEqual(p.feed(bad+telemetry(12,120))[0].seq,12);self.assertGreater(p.errors,0)
    def test_freshness_duplicate_reset_lag(self):
        g=Freshness();a=Frame(1,100,0,0,0,7,0);g.accept(a,10)
        with self.assertRaises(ValueError):g.accept(a,10.01)
        with self.assertRaises(ValueError):g.accept(Frame(2,0,0,0,0,7,0),10.01)
        with self.assertRaises(ValueError):g.accept(Frame(2,110,0,0,0,7,0),10.1)
        with self.assertRaises(ValueError):g.check(10.1)
    def test_clock_wrap(self):
        g=Freshness();g.accept(Frame(0xffffffff,0xfffffff8,0,0,0,7,0),10)
        g.accept(Frame(0,2,0,0,0,7,0),10.01);g.check(10.02)
    def test_can_captured_packet(self):
        p=CanParser();data=bytes.fromhex('01 9c ae 7f f7 ff 21 1f')
        packet=b'\xaa\x11\x08'+bytes(4)+data+b'\x55'
        self.assertEqual(p.feed(packet[:7]),[]);self.assertEqual(p.feed(packet[7:]),[data])
        b=can_packet(0x7ff,bytes.fromhex('01 00 cc 00 00 00 00 00'))
        self.assertEqual(b.hex(),'55aa1e03010000000a00000000ff070000000800000100cc000000000000')
    def test_native_guards_and_protocol(self):
        c=Controller()
        self.assertEqual(c.decode(feedback())['status'],0)
        self.assertIsNone(c.decode(bytes([1,0,0x33,9,0,0,0,0])))
        self.assertEqual(c.packet('disable'),b'\xff'*7+b'\xfd')
        for t in [-.8,-.1,0,.1,.8]:
            b=c.packet('torque',t)
            kp=((b[3]&15)<<8)|b[4];kd=b[5]<<4|b[6]>>4
            torque=(((b[6]&15)<<8)|b[7])*20/4095-10
            self.assertEqual((kp,kd),(0,0));self.assertLessEqual(abs(torque),.8001)
        for t in [float('nan'),float('inf'),1,-1]:
            with self.assertRaises(ValueError):c.packet('torque',t)
    def test_complete_relative_follow_and_release(self):
        c=Controller();now=0;seq=0
        def ticks(count,keys=0,p=2.85,state=0,a=2875):
            nonlocal now,seq
            result=None
            for _ in range(count):
                now+=10;seq+=1
                f=Frame(seq,now,a,3071,2048,7,keys)
                m=c.decode(feedback(p,state))
                result=c.step(now,f,m,now,seq)
            return result
        self.assertEqual(ticks(60)['state'],1)
        self.assertEqual(ticks(151,1)['state'],2)
        ticks(10,0,p=2.85-.0872665)
        self.assertEqual(ticks(151,1,p=2.85-.0872665)['state'],3)
        ticks(10,0)
        self.assertEqual(ticks(151,1)['state'],4)
        ticks(10,0)
        r=ticks(151,1)
        self.assertEqual(r['state'],5)
        r=ticks(3,1);self.assertEqual(r['state'],6)
        r=ticks(2,1,state=1);self.assertEqual(r['state'],7)
        r=ticks(20,1,state=1,a=2825)
        self.assertGreater(r['ref'],0);self.assertLess(abs(r['ref']),3.01)
        self.assertLessEqual(abs(r['torque']),.8001);self.assertEqual(r['direction'],-1)
        r=ticks(1,0,state=1);self.assertEqual((r['state'],r['action']),(8,1))
        self.assertEqual(ticks(1,0,state=0)['state'],4)
    def test_initial_held_button_never_confirms(self):
        c=Controller()
        for n in range(1,250):
            r=c.step(n*10,Frame(n,n*10,2875,3071,2048,7,1),c.decode(feedback()),n*10,n)
        self.assertEqual(r['state'],1)
    def test_windows_late_step_faults(self):
        c=Controller();f=Frame(1,10,2875,3071,2048,7,0);m=c.decode(feedback())
        c.step(10,f,m,10,1)
        r=c.step(50,f,m,50,2);self.assertEqual((r['state'],r['fault'],r['action']),(9,5,1))

class FakeClock:
    def __init__(self):self.now=0.
    def __call__(self):return self.now
    def advance(self,seconds):self.now+=seconds

class FakeCanPort:
    def __init__(self):
        self.buf=bytearray();self.sent=[];self.out_waiting=0;self.respond=True;self.keep_timeout=False
        self.params={8:1,7:0,10:1,21:12.5,22:30.,23:10.,9:0}
    @property
    def in_waiting(self):return len(self.buf)
    def read(self,n):
        b=bytes(self.buf[:n]);del self.buf[:n];return b
    def reset_input_buffer(self):self.buf.clear()
    def reset_output_buffer(self):self.out_waiting=0
    def write(self,b):
        self.sent.append(b);d=b[21:29]
        if d==b'\xff'*7+b'\xfd':reply=feedback()
        elif d[:3]==bytes([1,0,0xcc]):reply=feedback()
        elif d[:3]==bytes([1,0,0x33]):
            rid=d[3];reply=d[:4]+struct.pack('<f' if rid in (21,22,23) else '<I',self.params[rid])
        elif d[:4]==bytes([1,0,0x55,9]):
            if not self.keep_timeout:self.params[9]=int.from_bytes(d[4:],'little')
            reply=d
        else:raise AssertionError('Unexpected motion/configuration write')
        if self.respond:self.buf.extend(b'\xaa\x11\x08'+bytes(4)+reply+b'\x55')
        return len(b)

class TransportTests(unittest.TestCase):
    def setUp(self):
        self.clock=FakeClock();self.port=FakeCanPort();self.events=[]
        self.link=MotorLink(self.port,Controller(),lambda kind,**k:self.events.append((kind,k)),self.clock)
        self.sleep=patch('bridge.time.sleep',self.clock.advance);self.sleep.start();self.addCleanup(self.sleep.stop)
    def test_configuration_reads_actual_values_and_only_writes_ram_timeout(self):
        self.link.configure()
        self.assertEqual(self.port.params[9],2000)
        writes=[b[21:29] for b in self.port.sent if b[23]==0x55]
        self.assertEqual(writes,[bytes.fromhex('01 00 55 09 d0 07 00 00')])
        self.assertEqual(self.link.feedback['status'],0)
        self.assertEqual(sum(k=='parameter' for k,_ in self.events),6)
    def test_mismatched_or_nonfinite_parameter_blocks_configuration(self):
        for value in (10.,float('nan'),float('inf')):
            self.port.params[21]=value;self.port.sent=[]
            with self.assertRaisesRegex(RuntimeError,'RID=21'):self.link.configure()
            self.assertFalse(any(b[23]==0x55 for b in self.port.sent))
    def test_watchdog_readback_required(self):
        self.port.keep_timeout=True
        with self.assertRaisesRegex(RuntimeError,'读回失败'):self.link.configure()
    def test_missing_reply_retries_are_bounded(self):
        self.port.respond=False
        with self.assertRaisesRegex(RuntimeError,'请求超时'):self.link.configure()
        self.assertEqual(len(self.port.sent),3);self.assertLess(self.clock(),.31)
    def test_stop_confirmation_is_required(self):
        with patch('builtins.print'):
            self.assertTrue(self.link.stop())
            self.port.respond=False
            self.assertFalse(self.link.stop())
        self.assertLess(self.clock(),.28)
    def test_mixed_uart_menu_blocks_control_but_disabled_ack_can_be_read(self):
        captured=bytes.fromhex('aa110800000000019c8f7ff7ff211f55')+b'\n\r Commands:\n\r m - Motor Mode\n\r s - Setup Mode\n\r esc - Exit to Menu\n\r'
        self.port.buf.extend(captured)
        with self.assertRaisesRegex(RuntimeError,'调试菜单'):self.link.poll()
        self.port.buf.extend(captured)
        self.link.poll(stopping=True)
        self.assertEqual(self.link.feedback['status'],0)
        self.assertEqual(self.port.sent,[])
    def test_backlog_and_pending_transmit_are_rejected(self):
        self.port.out_waiting=30
        with self.assertRaisesRegex(RuntimeError,'发送队列'):self.link.send('query')
        self.assertEqual(self.port.sent,[])
        self.port.buf.extend(bytes(65))
        with self.assertRaisesRegex(RuntimeError,'反馈积压'):self.link.poll()

if __name__=='__main__':unittest.main()
