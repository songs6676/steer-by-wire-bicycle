"""Input telemetry and official DAMIAO USB2CAN framing. No serial I/O on import."""
from dataclasses import dataclass
import binascii
import struct

@dataclass(frozen=True)
class Frame:
    seq:int
    tick:int
    a:int
    k:int
    theta:int
    flags:int
    keys:int

class InputParser:
    def __init__(self):self.buf=bytearray();self.errors=0;self.synced=False;self.startup_discarded=0
    def feed(self,data):
        self.buf.extend(data)
        if len(self.buf)>4096:self.buf.clear();raise ValueError('Input buffer overflow')
        frames=[]
        while len(self.buf)>=22:
            if self.buf[:2]!=b'\xb1\xc4':
                del self.buf[0]
                if self.synced:self.errors+=1
                else:self.startup_discarded+=1
                continue
            chunk=bytes(self.buf[:22])
            if binascii.crc_hqx(chunk[:20],0xffff)!=int.from_bytes(chunk[20:22],'little'):
                del self.buf[0];self.errors+=1;continue
            _,version,flags,seq,tick,a,k,t,keys,reserved,_=struct.unpack('<2sBBIIHHHBBH',chunk)
            del self.buf[:22]
            if version!=1 or reserved!=0 or flags&~15 or keys&~3 or max(a,k,t)>4095:
                self.errors+=1;continue
            self.synced=True
            frames.append(Frame(seq,tick,a,k,t,flags,keys))
        return frames

class Freshness:
    def __init__(self,timeout=.04):
        self.timeout=timeout;self.last=None;self.arrival=None;self.offset=None;self.elapsed=0
    def accept(self,f,now):
        if self.last is not None:
            ds=(f.seq-self.last.seq)&0xffffffff
            dt=(f.tick-self.last.tick)&0xffffffff
            if ds==0 or ds>4 or dt==0 or dt>40:raise ValueError('Input restarted, repeated, or missing frames')
            self.elapsed+=dt
        else:self.elapsed=f.tick
        offset=now-self.elapsed/1000
        self.offset=offset if self.offset is None else min(self.offset,offset)
        if offset-self.offset>self.timeout:raise ValueError('Buffered input is stale')
        self.last=f;self.arrival=now
    def check(self,now):
        if self.arrival is None or now-self.arrival>self.timeout:raise ValueError('Input stream timed out')

class CanParser:
    def __init__(self):self.buf=bytearray();self.errors=0;self.synced=False;self.startup_discarded=0
    def feed(self,data):
        self.buf.extend(data)
        if len(self.buf)>1024:self.buf.clear();raise ValueError('CAN buffer overflow')
        replies=[]
        while len(self.buf)>=16:
            b=self.buf
            if b[0]!=0xaa or b[15]!=0x55:
                del b[0]
                if self.synced:self.errors+=1
                else:self.startup_discarded+=1
                continue
            packet=bytes(b[:16]);del b[:16]
            if packet[1]!=0x11 or packet[2]!=8 or int.from_bytes(packet[3:7],'little')!=0:
                self.errors+=1;continue
            self.synced=True
            replies.append(packet[7:15])
        return replies

def can_packet(can_id,data):
    if can_id not in (1,0x7ff) or len(data)!=8:raise ValueError('Unexpected motor destination/length')
    packet=bytearray([0x55,0xaa,0x1e,0x03,0x01,0,0,0,0x0a,0,0,0,0,0,0,0,0,0,8,0,0,0,0,0,0,0,0,0,0,0])
    packet[13:17]=can_id.to_bytes(4,'little');packet[21:29]=data
    return bytes(packet)
