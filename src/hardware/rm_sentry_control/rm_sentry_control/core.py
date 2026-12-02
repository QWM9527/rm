"""ROS-independent fail-closed motion policy. All time arguments use monotonic seconds."""
import math
import struct
import zlib

class Guard:
    def __init__(self, timeout=0.3, feedback_timeout=0.5, max_v=0.5, max_w=0.8, accel=0.5, angular_accel=0.8):
        if min(timeout, feedback_timeout, max_v, max_w, accel, angular_accel) <= 0:
            raise ValueError('limits must be positive')
        self.timeout, self.feedback_timeout = timeout, feedback_timeout
        self.max_v, self.max_w, self.accel = max_v, max_w, accel
        self.angular_accel = angular_accel
        self.enabled = False
        self.estop = True
        self.command = (0., 0., 0.)
        self.command_at = self.feedback_at = float('-inf')
        self.previous = (0., 0., 0.)

    def command_update(self, values, now):
        if len(values) != 3 or not all(math.isfinite(v) for v in values):
            self.command_at = float('-inf')
            return
        self.command, self.command_at = tuple(values), now

    def sample(self, now, dt):
        if (not self.enabled or self.estop or now-self.command_at > self.timeout
                or now-self.feedback_at > self.feedback_timeout):
            self.previous = (0., 0., 0.)
            return self.previous
        x,y,w = self.command
        scale = min(1., self.max_v / max(math.hypot(x,y), 1e-9))
        goal = (x*scale, y*scale, max(-self.max_w,min(self.max_w,w)))
        step = self.accel * max(0., min(dt, 0.1))
        dx,dy=goal[0]-self.previous[0],goal[1]-self.previous[1]
        factor=min(1.,step/max(math.hypot(dx,dy),1e-9))
        dw=self.angular_accel*max(0.,min(dt,.1))
        self.previous=(self.previous[0]+dx*factor,self.previous[1]+dy*factor,self.previous[2]+max(-dw,min(dw,goal[2]-self.previous[2])))
        return self.previous

# Proposed protocol v1. Must be implemented and watchdog-tested on MCU before use.
# magic(2), version(1), type(1), seq(uint16), 3 float32 LE, crc32(header+payload).
FRAME = struct.Struct('<2sBBHfff')
SIZE = FRAME.size + 4

def encode(kind, sequence, values):
    if kind not in (1,2) or not all(math.isfinite(v) for v in values):
        raise ValueError('invalid packet')
    body = FRAME.pack(b'RM',1,kind,sequence % 65536,*values)
    return body + struct.pack('<I',zlib.crc32(body))

class Decoder:
    def __init__(self): self.buffer = bytearray()
    def feed(self, data):
        self.buffer.extend(data)
        packets=[]
        while len(self.buffer) >= SIZE:
            if self.buffer[:2] != b'RM':
                del self.buffer[0]; continue
            body=bytes(self.buffer[:FRAME.size])
            if zlib.crc32(body) != struct.unpack('<I',self.buffer[FRAME.size:SIZE])[0]:
                del self.buffer[0]; continue
            _,version,kind,seq,x,y,w=FRAME.unpack(body)
            del self.buffer[:SIZE]
            if version==1 and kind in (1,2) and all(math.isfinite(v) for v in (x,y,w)):
                packets.append((kind,seq,(x,y,w)))
        return packets
