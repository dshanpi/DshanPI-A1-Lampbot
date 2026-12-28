"""Commit or verify the measured five-axis SO101 lamp calibration, no motion."""
import sys,os,json,time
from pathlib import Path
from servo import names,request,read,word,bus,status,detect
D=Path(__file__).resolve().parent/'calibration'
BEFORE=json.loads((D/'before-1798110773.json').read_text())
PLAN=json.loads((D/'proposed.json').read_text())
def require(cond,detail):
    if not cond:raise RuntimeError(detail)
def pack(x):return x.to_bytes(2,'little')
def signed(x):
    require(-2047<=x<=2047,x)
    return pack((2048 if x<0 else 0)|abs(x))
def config(fd,i):
    return read(fd,i,3,38)
def original(i):
    return bytes.fromhex(BEFORE[str(i)]['config'])
def expected(i):
    buf=bytearray(original(i))
    if i<6:
        row=PLAN[names[i]]
        lo,hi=row['range_min'],row['range_max']
        require(row['id']==i and 0<=lo<2047<hi<4096,row)
        buf[6:10]=pack(lo)+pack(hi)
        buf[28:30]=signed(row['homing_offset'])
    return bytes(buf)
def setreg(fd,i,reg,value):
    require(1<=i<=5 and (reg,len(value)) in ((9,4),(31,2),(55,1)),(i,reg))
    require(read(fd,i,40,1)==b'\0','torque on')
    if read(fd,i,reg,len(value))==value:return
    request(fd,i,3,[reg,*value])
    time.sleep(.065)
    require(read(fd,i,reg,len(value))==value,('read-back failed',i,reg))
def state(fd,i):
    s=status(fd,i)
    require((s['id'],s['model'],s['baud'],s['torque'],s['state'],s['moving'])==(i,777,0,0,0,0),s)
    require(4<s['volts']<8 and s['temp']<70,s)
    return s
def adjust(fd,i,rollback=False):
    goal=original(i) if rollback else expected(i)
    prev=state(fd,i)
    require(prev['lock']==1,'unlocked')
    try:
        setreg(fd,i,55,b'\0')
        if rollback:setreg(fd,i,9,goal[6:10])
        setreg(fd,i,31,goal[28:30])
        if not rollback:
            pred=(prev['pos']-PLAN[names[i]]['homing_offset'])%4096
            actual=state(fd,i)['pos']
            require(abs(actual-pred)<25,('position mismatch',i,pred,actual))
            require(word(goal[6:8])<actual<word(goal[8:10]),('range',i,actual))
            setreg(fd,i,9,goal[6:10])
    finally:
        setreg(fd,i,55,b'\1')
    require(config(fd,i)==goal,('config mismatch',i))
    print('restored' if rollback else 'calibrated',i,state(fd,i),flush=True)
def main():
    mode=sys.argv[1] if len(sys.argv)>1 else 'verify'
    require(mode in ('verify','apply','preflight','restore'),mode)
    with bus() as fd:
        require(detect(fd)==list(range(1,7)),'unexpected bus IDs')
        pending=[]
        for i in range(1,7):
            s=state(fd,i)
            require(s['lock']==1,s)
            cfg=config(fd,i)
            require(cfg in (original(i),expected(i)),('unrecognised settings',i))
            if cfg!=expected(i):
                row=PLAN[names[i]]
                pred=(s['pos']-row['homing_offset'])%4096
                require(row['range_min']+10<pred<row['range_max']-10,('reposition axis',i,pred))
                pending.append(i)
        print('pending',pending,flush=True)
        if mode=='preflight':return
        if mode=='restore':
            for i in range(1,6):
                if config(fd,i)!=original(i):adjust(fd,i,True)
            return
        if mode=='apply':
            changed=[]
            try:
                for i in pending:
                    changed.append(i)
                    adjust(fd,i)
            except BaseException:
                for i in reversed(changed):
                    try:adjust(fd,i,True)
                    except Exception as e:print('RESTORE CHECK REQUIRED',i,e,flush=True)
                raise
        result={}
        for k in range(10):
            for i in range(1,7):
                s=state(fd,i)
                require(config(fd,i)==expected(i) and s['lock']==1,('verify',i))
                require(s['min']<=s['pos']<=s['max'],s)
                result[i]=s
        print('verified 10x',result)
        (D/'verified.json').write_text(json.dumps(result,indent=2)+'\n')
        (D/'lamp5.json').write_text(json.dumps(PLAN,indent=2)+'\n')
        os.sync()
if __name__=='__main__':main()
