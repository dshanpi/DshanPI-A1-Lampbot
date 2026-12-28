#!/usr/bin/env python3
import os, sys, time, termios, tty, fcntl, select, contextlib
PORT=os.environ.get('LAMP_SERVO', '/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B14112052-if00')
names=['','shoulder_pan','shoulder_lift','elbow_flex','wrist_flex','wrist_roll','gripper']
@contextlib.contextmanager
def bus():
    fd=os.open(PORT,os.O_RDWR|os.O_NOCTTY|os.O_NONBLOCK)
    try:
        fcntl.flock(fd,fcntl.LOCK_EX|fcntl.LOCK_NB)
        tty.setraw(fd)
        cfg=termios.tcgetattr(fd)
        cfg[4]=cfg[5]=termios.B1000000
        termios.tcsetattr(fd,termios.TCSANOW,cfg)
        yield fd
    finally:
        os.close(fd)
def request(fd,i,opcode,params,timeout=.025):
    msg=bytes([i,len(params)+2,opcode,*params])
    termios.tcflush(fd,termios.TCIFLUSH)
    os.write(fd,b'\xff\xff'+msg+bytes([255-sum(msg)%256]))
    data=b''
    while select.select([fd],[],[],.003 if data else timeout)[0]:
        chunk=os.read(fd,256)
        if not chunk:raise ConnectionError('USB serial disconnected')
        data+=chunk
        if len(data)>256:break
        # A complete length-delimited read reply needs no 3 ms tail wait.
        # Validation of header, address, status and checksum stays in read().
        if opcode==2 and len(params)==2 and len(data)>=6+params[1]:break
    return data
class ServoAlarm(IOError):
    """A verified status reply with error bits. Never return it as data."""
    def __init__(self,i,addr,packet):
        self.servo_id=i
        self.code=packet[4]
        self.raw=packet.hex()
        body=packet[5:-1]
        def field(reg):
            return body[reg-addr] if addr<=reg<addr+len(body) else None
        self.state=field(65)
        v=field(62)
        self.volts=None if v is None else v/10
        msg=f'ID {i} servo alarm 0x{self.code:02x}'
        if self.state is not None:
            msg+=f' state=0x{self.state:02x}'
            if self.state&1:msg+=' voltage alarm'
        if self.volts is not None:msg+=f' {self.volts:.1f} V'
        super().__init__(msg+' raw='+self.raw)
def read(fd,i,addr,n,timeout=.025):
    d=request(fd,i,2,[addr,n],timeout)
    if not d: return None
    if len(d)!=6+n or d[:4]!=bytes([255,255,i,n+2]) or sum(d[2:])%256!=255:
        raise IOError(f'ID {i} invalid response: {d.hex()}')
    if d[4]:raise ServoAlarm(i,addr,d)
    return d[5:-1]
def word(d):return int.from_bytes(d,'little')
def status(fd,i):
    model=word(read(fd,i,3,2))
    cfg=read(fd,i,5,8)
    torque=read(fd,i,40,1)[0]
    info=read(fd,i,56,11)
    lock=read(fd,i,55,1)[0]
    s=dict(id=cfg[0],model=model,baud=cfg[1],min=word(cfg[4:6]),max=word(cfg[6:8]),
           torque=torque,pos=word(info[:2]),volts=info[6]/10,temp=info[7],state=info[9],moving=info[10],lock=lock)
    return s
def detect(fd):
    found=[]
    for i in range(254):
        if read(fd,i,3,2,.008) is not None:found.append(i)
    return found
if __name__=='__main__':
    with bus() as fd:
        ids=detect(fd)
        print('IDs',ids)
        for i in ids:
            print(status(fd,i))
            for _ in range(4):status(fd,i)


class SceneSpeeds(dict):
    """Explicit opt-in only for the 50 Hz taught motion planner."""
    ceilings={1:135,4:112}


class FoldRiseSpeeds(SceneSpeeds):
    """Speed words for the monitored, coordinated ascent only."""
    ceilings={2:102,3:148,4:118}


def position_packet(changes,caps=None):
    """Volatile STS positions only. No EEPROM, torque switch or 6th axis."""
    if not changes or not set(changes)<=set(range(1,6)):raise ValueError('joint set')
    body=bytearray([254,4+7*len(changes),0x83,42,6])
    for i,v in sorted(changes.items()):
        if type(v)!=int or not 0<=v<4096:raise ValueError('position')
        speed=34 if caps is None else caps[i]
        ceiling=caps.ceilings.get(i,74) if isinstance(caps,SceneSpeeds) else 74
        if type(speed)!=int or not 1<=speed<=ceiling:raise ValueError('invalid speed')
        body.extend([i,v&255,v>>8,0,0,speed,0])
    return bytes([255,255])+body+bytes([255-sum(body)%256])
def sync_positions(fd,changes,caps=None):
    frame=position_packet(changes,caps)
    if os.write(fd,frame)!=len(frame):raise IOError('incomplete multi-axis write')
