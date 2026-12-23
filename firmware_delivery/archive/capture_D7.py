"""临时气压诊断。只读串口，原始数据和解析结果分别保存。"""
import argparse
import csv
import time
from pathlib import Path
import serial

B = 'pwm_front pwm_rear pwm_left pwm_right hb_mm pressure_01pa pressure_tick sample_dt_ms hb_flags b6_age_ms'.split()
D = 'not_ready retry_exhaust status_fail pressure_fail temp_fail temp_updates defer pressure_reads temp_expired pressure_late comp_fail retry_ok temp_age_ms pressure_age_ms'.split()
S = 'armed altitude vert_valid hold_available alt_valid target_valid alloc_valid pwm_on'.split()
F = ['host_s','kind','tick','seq'] + B + D + ['ready_reg','phase','step'] + S + ['read_fail','retry_now']

def parse(line):
    v = line.strip().split(',')
    if v[0]=='D7':
        if len(v)!=2 or len(v[1])!=88:
            raise ValueError()
        w=[int(v[1][i:i+8],16) for i in range(0,88,8)]
        r=dict(kind='D7',tick=w[0],seq=w[1],ready_reg=hex(w[9]>>24),
               phase=(w[9]>>16)&255,step=(w[9]>>8)&255,read_fail=w[10]>>16,retry_now=w[10]&65535)
        r.update(zip(D,[n for x in w[2:9] for n in (x>>16,x&65535)]))
        r.update({k:(w[9]>>i)&1 for i,k in enumerate(S)})
        return r
    if v[0]=='B6':
        if len(v)!=14:
            raise ValueError()
        t,pt=int(v[1],16),int(v[11],16)
        r=dict(kind='B6',tick=t,seq=int(v[2]))
        r.update(zip(B,[int(x) for x in v[3:8]]+[int(v[10]),pt,int(v[12]),int(v[13]),round(((t-pt)&0xffffffff)/24000,3)]))
        return r

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--port',default='COM12')
    ap.add_argument('--duration',type=float,default=60)
    ap.add_argument('--replay',type=Path)
    ap.add_argument('--out',type=Path,default=Path(__file__).resolve().parents[2]/'data'/'logs')
    args=ap.parse_args()
    args.out.mkdir(exist_ok=True,parents=True)
    base=args.out/time.strftime('baro_D7_%Y%m%d_%H%M%S')
    if args.replay:
        src=args.replay.open('rb')
    else:
        src=serial.Serial(None,115200,timeout=0.2)
        src.dtr=src.rts=False
        src.port=args.port
        src.open()
    print('正在采集，按 Ctrl+C 可提前保存。',base.with_suffix('.csv'),flush=True)
    b=d=bad=0
    start=time.monotonic()
    try:
        with src,base.with_suffix('.log').open('xb') as log,base.with_suffix('.csv').open('x',encoding='utf-8-sig',newline='') as fp:
            writer=csv.DictWriter(fp,F)
            writer.writeheader()
            while args.replay or not args.duration or time.monotonic()-start<args.duration:
                raw=src.readline()
                if not raw:
                    if args.replay: break
                    continue
                log.write(raw)
                try:
                    r=parse(raw.decode('ascii',errors='replace'))
                except ValueError:
                    bad+=1
                    continue
                if not r: continue
                r['host_s']=round(time.monotonic()-start,4)
                writer.writerow(r)
                if r['kind']=='D7':
                    d+=1
                    if d%5==1:
                        print(f"{r['host_s']:5.1f}s D7={d} B6={b} 气压年龄={r['pressure_age_ms']}ms 温度年龄={r['temp_age_ms']}ms 读取失败={r['read_fail']} 未就绪={r['not_ready']} 延后={r['defer']} 输出={r['pwm_on']}",flush=True)
                        fp.flush()
                        log.flush()
                else:
                    b+=1
                    if b==30 and not d: print('只有 B6，未发现诊断帧，请核对固件。',flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        src.close()
    print('B6',b,'D7',d,'格式异常',bad)
    print('保存位置',base.with_suffix('.csv'))
    if not d: print('未收到 D7，请检查串口及固件。')

if __name__=='__main__':
    main()


