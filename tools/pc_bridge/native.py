"""ctypes binding: the PC runs the existing, tested C steering state machine."""
import ctypes as C
from pathlib import Path
U32=C.c_uint32
F32=C.c_float
I32=C.c_int32
U8=C.c_uint8
STATES=['WAIT_CAN','CENTER','MANUAL_LEFT','RETURN_CENTER','READY','PRIME','ENABLING','ACTIVE','STOPPING','FAULT']
FAULTS=['NONE','INPUT','FEEDBACK','MOTOR','BUS','TIMING','POSITION','SPEED','TORQUE','TEMPERATURE','TRACKING','ENABLE','NUMBER']
class Controller:
    def __init__(self):
        self.lib=C.CDLL(str(Path(__file__).parent/'build/controller.dll'))
        self.lib.bridge_reset.argtypes=[]
        self.lib.bridge_reset.restype=None
        self.lib.bridge_step.argtypes=[C.POINTER(U32),C.POINTER(F32),C.POINTER(I32),C.POINTER(F32)]
        self.lib.bridge_step.restype=None
        self.lib.bridge_decode.argtypes=[C.POINTER(U8),C.POINTER(U32),C.POINTER(F32)]
        self.lib.bridge_decode.restype=C.c_int
        self.lib.bridge_preview.argtypes=[U32,U32,U32,U32,C.POINTER(F32)]
        self.lib.bridge_preview.restype=C.c_int
        self.lib.bridge_settings.argtypes=[C.POINTER(U32),C.POINTER(F32)]
        self.lib.bridge_settings.restype=None
        self.lib.dm_torque_encode.argtypes=[F32,C.POINTER(U8)]
        self.lib.dm_torque_encode.restype=C.c_bool
        for n in ['dm_query_frame','dm_disable_frame','dm_enable_frame','dm_timeout_write_frame']:
            getattr(self.lib,n).argtypes=[C.POINTER(U8)]
            getattr(self.lib,n).restype=None
        self.lib.dm_register_read_frame.argtypes=[U8,C.POINTER(U8)]
        self.lib.dm_register_read_frame.restype=None
        u,f=(U32*5)(),(F32*4)()
        self.lib.bridge_settings(u,f)
        self.period_ms,self.rx_timeout_ms,self.timeout_counts,self.enable_ms,self.stop_ms=list(u)
        self.pmax,self.vmax,self.tmax,self.torque_limit=list(f)
        self.lib.bridge_reset()
    def preview(self,frame):
        v=(F32*4)()
        if not self.lib.bridge_preview(frame.a,frame.k,frame.theta,frame.flags,v):return None
        return list(v)
    def decode(self,data):
        u,v=(U32*3)(),(F32*3)()
        if not self.lib.bridge_decode((U8*8).from_buffer_copy(data),u,v):return None
        return dict(status=u[0],mos=u[1],coil=u[2],p=v[0],v=v[1],t=v[2])
    def packet(self,kind,torque=0.0,rid=0):
        b=(U8*8)()
        if kind=='torque':
            if not self.lib.dm_torque_encode(torque,b):raise ValueError('Torque out of bounds')
        elif kind=='read':self.lib.dm_register_read_frame(rid,b)
        else:getattr(self.lib,'dm_'+kind+'_frame')(b)
        return bytes(b)
    def step(self,now,frame,motor,rx_ms,rx_seq):
        u=(U32*15)(now,rx_ms,rx_seq,1,frame.keys&1,bool(frame.keys&2),frame.a,frame.k,frame.theta,
                   frame.flags,motor['status'],motor['mos'],motor['coil'],bool(rx_seq),0)
        m=(F32*3)(motor['p'],motor['v'],motor['t'])
        o,v=(I32*5)(),(F32*7)()
        self.lib.bridge_step(u,m,o,v)
        return dict(action=o[0],state=o[1],fault=o[2],zero=o[3],direction=o[4],
                    alpha=v[0],k=v[1],theta=v[2],beta=v[3],ref=v[4],actual=v[5],torque=v[6])
