"""CRLG v1 parser and automatic, local-only run archive writer. Stdlib only."""
from __future__ import annotations
import collections
import csv
import datetime as dt
import hashlib
import html
import json
import math
from pathlib import Path
import shutil
import struct
import time
import zipfile
import zlib

MAGIC = b'CRLG'
SAMPLE = struct.Struct('<6I8B12f')
FIELDS = ('ms run_id sample_seq frame_at distance dropped mode fault element valid threshold '
          'confidence zebra fixed_pwm error speed_factor speed_setting target target_l target_r '
          'speed_l speed_r pwm_l pwm_r servo_us derivative').split()
MODES = ['WAIT', 'COUNTDOWN', 'RUN', 'FINISH', 'FAULT']
FAULTS = ['NONE', 'CAMERA', 'LINE', 'ENCODER', 'STALL', 'DIRECTION', 'FINISH_TIMEOUT']
ELEMENTS = ['普通道路','十字','左环岛内','右环岛内','左侧障碍','右侧障碍','斑马线','丢线',
            '左入环','右入环','左出环候选','右出环候选']
IMAGE_SIZE = 2880          # 二值图包（新协议）
OLD_IMAGE_SIZE = 5640 + 2880 + 360  # 旧协议：灰度+二值+边线
# type 4: left-ring diagnostics, '<II10BII' payload (26 bytes), 50 Hz.
RING = struct.Struct('<II10BII')
RING_FIELDS = ('ms run_id stage votes misses both gap turn needed reason relatched '
               'p2_reason entry_elapsed_ms entry_counts').split()
RING_STAGES = ['P0空闲','P1入环','P2环内','P3出环口','P4候选','P5出环对齐','P6失败']
RING_REASONS = {0:'引导正常',1:'找不到锚点',2:'行数不够',3:'图像质量不达标',
                -1:'不在P1'}

def packet(kind, seq, payload):
    body = struct.pack('<BBIH', 1, kind, seq, len(payload)) + payload
    return MAGIC + body + struct.pack('<I', zlib.crc32(body))

class Parser:
    def __init__(self):
        self.buf = bytearray()
        self.stats = dict(crc_errors=0, discarded_bytes=0, packet_gaps=0, packets=0)
        self.last_seq = None

    def feed(self, data):
        self.buf.extend(data)
        result = []
        while len(self.buf) >= 12:
            at = self.buf.find(MAGIC)
            if at < 0:
                self.stats['discarded_bytes'] += len(self.buf)-3
                del self.buf[:-3]
                break
            if at:
                self.stats['discarded_bytes'] += at
                del self.buf[:at]
            if len(self.buf)<12:
                break
            ver, kind, seq, length = struct.unpack_from('<BBIH', self.buf, 4)
            if ver != 1 or kind not in (1, 2, 3, 4) or length > 240:
                self.stats['discarded_bytes'] += 1
                del self.buf[0]
                continue
            size = length+16
            if len(self.buf) < size:
                break
            raw = bytes(self.buf[:size])
            if zlib.crc32(raw[4:-4]) != struct.unpack_from('<I', raw, size-4)[0]:
                self.stats['crc_errors'] += 1
                del self.buf[0]
                continue
            del self.buf[:size]
            if self.last_seq is not None:
                diff = (seq-self.last_seq) & 0xffffffff
                if 1 < diff < 0x80000000:
                    self.stats['packet_gaps'] += diff-1
            self.last_seq = seq
            self.stats['packets'] += 1
            result.append((kind, raw[12:-4], raw))
        return result

def png_gray(path, width, height, pixels):
    assert len(pixels) == width*height
    def chunk(kind, data):
        return struct.pack('>I', len(data))+kind+data+struct.pack('>I', zlib.crc32(kind+data))
    rows = b''.join(b'\0'+pixels[y*width:(y+1)*width] for y in range(height))
    Path(path).write_bytes(b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR',struct.pack('>IIBBBBB',width,height,8,0,0,0,0))
                          +chunk(b'IDAT',zlib.compress(rows))+chunk(b'IEND',b''))

def unpack_image(data):
    if len(data) == IMAGE_SIZE:
        bits = data
        binary = bytes(255 if bits[y*24+x//8] & (128>>(x%8)) else 0
                       for y in range(120) for x in range(188))
        return None, binary, None
    gray = data[:5640]
    bits = data[5640:8520]
    binary = bytes(255 if bits[y*24+x//8] & (128>>(x%8)) else 0
                   for y in range(120) for x in range(188))
    return gray, binary, data[8520:]

class ImageAssembler:
    def __init__(self):
        self.pending = {}
        self.incomplete = 0

    def feed(self, payload):
        if len(payload) < 21:
            return None
        run, image_id, ms, total, offset = struct.unpack_from('<5I', payload)
        chunk = payload[20:]
        if total not in (IMAGE_SIZE, OLD_IMAGE_SIZE) or offset+len(chunk) > total:
            return None
        key = (run, image_id, ms)
        if key not in self.pending:
            if len(self.pending) >= 4:
                del self.pending[next(iter(self.pending))]
                self.incomplete += 1
            self.pending[key] = [bytearray(total), bytearray(total), 0]
        b, seen, count = self.pending[key]
        for i, value in enumerate(chunk, offset):
            if not seen[i]:
                seen[i] = 1
                count += 1
            b[i] = value
        self.pending[key][2] = count
        if count == total:
            del self.pending[key]
            return dict(run_id=run, image_id=image_id, ms=ms, data=bytes(b))
        return None

class RunWriter:
    def __init__(self, root, profiles, profile_id, run_id, started, partial=False):
        root.mkdir(parents=True, exist_ok=True)
        numbers = []
        for p in root.glob('第*次_*'):
            try:
                numbers.append(int(p.name.split('次_')[0][1:]))
            except ValueError:
                pass
        n = max(numbers, default=0)+1
        stamp = dt.datetime.now().strftime('%Y%m%d_%H%M%S')
        self.path = root/f'第{n:03d}次_{stamp}_进行中'
        self.path.mkdir()  # Never overwrite an earlier run.
        (self.path/'images').mkdir()
        self.csv_file = (self.path/'telemetry.csv').open('w',newline='',encoding='utf-8-sig')
        self.csv = csv.DictWriter(self.csv_file, fieldnames=FIELDS+['host_time','phase'])
        self.csv.writeheader()
        self.raw = (self.path/'raw_protocol.bin').open('wb')
        self.ring_file = (self.path/'ring_diag.csv').open('w',newline='',encoding='utf-8-sig')
        self.ring_csv = csv.DictWriter(self.ring_file, fieldnames=RING_FIELDS+['host_time'])
        self.ring_csv.writeheader()
        self.ring_rows = []
        self.events = (self.path/'events.jsonl').open('w',encoding='utf-8')
        self.rows, self.image_rows = [], []
        self.meta = dict(schema='CRLG-1', run_id=run_id, profile_id=profile_id,
                         started_host=dt.datetime.now().isoformat(), started_ms=started,
                         connected_mid_run=partial, units=dict(speed='encoder counts / 10 ms',
                         pwm='0..10000', servo='microseconds', error='pixels', time='ms'))
        self.profiles = profiles
        self.profile(profile_id)
        self.event('archive_started',self.meta)
        self.write_json('run.json',self.meta)
        self.write_json('status.json',dict(status='recording', note='尚未收到停车事件或完成归档'))

    def write_json(self, name, value):
        target = self.path/name
        temp = target.with_suffix(target.suffix+'.tmp')
        temp.write_text(json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
        temp.replace(target)

    def profile(self, profile_id):
        if not profile_id:
            return
        self.meta['profile_id'] = profile_id
        src = self.profiles/profile_id
        if src.is_dir() and not (self.path/'firmware_profile').exists():
            shutil.copytree(src,self.path/'firmware_profile')

    def event(self, event, info):
        self.events.write(json.dumps(dict(event=event,host_time=time.time(),info=info),ensure_ascii=False)+'\n')
        self.events.flush()

    def sample(self, s, phase):
        row = dict(s,host_time=dt.datetime.now().isoformat(),phase=phase)
        self.csv.writerow(row)
        self.csv_file.flush()
        self.rows.append(row)

    def ring(self, row):
        row = dict(row, host_time=dt.datetime.now().isoformat())
        self.ring_csv.writerow(row)
        self.ring_file.flush()
        self.ring_rows.append(row)

    def image(self, item):
        gray,binary,lines=unpack_image(item['data'])
        stem=f"{item['ms']:010d}_{item['image_id']:06d}"
        png_gray(self.path/'images'/f'{stem}_binary.png',188,120,binary)
        if gray is not None:
            png_gray(self.path/'images'/f'{stem}_gray.png',94,60,gray)
            records=[dict(row=y,left=lines[y],mid=lines[120+y],right=lines[240+y]) for y in range(120)]
            self.write_json(f'images/{stem}_lines.json',records)
        # Full resolution binary image plus native-coordinate recognition lines.
        if lines is not None:
            polylines=''.join(f'<polyline fill="none" stroke="{color}" stroke-width="1" points="'+
                ' '.join(f'{lines[offset+y]},{y}' for y in range(32,115))+'"/>'
                for offset,color in [(0,'#00ccff'),(120,'#ff3333'),(240,'#00dd55')])
        else:
            polylines=''
        svg=(f'<svg xmlns="http://www.w3.org/2000/svg" width="752" height="480" viewBox="0 0 188 120">'
             f'<image href="{stem}_binary.png" width="188" height="120" style="image-rendering:pixelated"/>'+
             polylines+'</svg>')
        (self.path/'images'/f'{stem}_overlay.svg').write_text(svg,encoding='utf-8')
        self.image_rows.append(dict(ms=item['ms'],image_id=item['image_id'],stem=stem))

    def finish(self, reason, stats, incomplete=False):
        self.event('archive_finished',dict(reason=reason,incomplete=incomplete))
        self.csv_file.close();self.raw.close();self.events.close()
        ring_file=getattr(self,'ring_file',None)
        if ring_file:
            try:ring_file.close()
            except Exception:pass
        self.ring_rows=getattr(self,'ring_rows',[])
        samples=[r for r in self.rows if r['phase']=='run']
        intervals=[b['ms']-a['ms'] for a,b in zip(samples,samples[1:]) if b['ms']>=a['ms']]
        warnings=[]
        if incomplete:warnings.append('未确认正常停车，记录不完整。')
        if self.meta['connected_mid_run']:warnings.append('接收器在行驶中连接，缺少起步数据。')
        if not (self.path/'firmware_profile').exists():warnings.append('缺少匹配固件参数快照，不能可靠比较调参版本。')
        if not self.image_rows:warnings.append('没有收到完整图像，无法分析视觉识别错误。')
        missing=sum(max(0,b['sample_seq']-a['sample_seq']-1) for a,b in zip(self.rows,self.rows[1:])
                    if b['sample_seq']>=a['sample_seq'])
        if missing:warnings.append(f'缺少 {missing} 条车端采样；时间间隙不能当作正常运动。')
        if intervals and max(intervals)>100:warnings.append('存在超过 100 ms 的遥测间隙。')
        if stats.get('crc_errors') or stats.get('packet_gaps'):
            warnings.append('无线传输存在校验错误或缺包，请结合数据缺口分析。')
        if any(r['fixed_pwm'] for r in samples):warnings.append('固定 PWM 模式开启：速度 PID 不控制实际油门。')
        if samples and all(r['speed_l']==r['speed_r']==0 for r in samples):warnings.append('运行中编码器一直为零，请核实编码器及实车运动。')
        image_times=sorted(i['ms'] for i in self.image_rows)
        image_gaps=[b-a for a,b in zip(image_times,image_times[1:])]
        if image_gaps and max(image_gaps)>1500:warnings.append('完整图像间隔超过 1.5 秒，部分视觉事件可能未被拍到。')
        ring_p1=[r for r in self.ring_rows if r['stage']==1]
        ring_summary=dict(samples=len(self.ring_rows),
            p1_samples=len(ring_p1),
            p1_ms=len(ring_p1)*20,
            max_votes=max((r['votes'] for r in ring_p1),default=0),
            max_both=max((r['both'] for r in ring_p1),default=0),
            max_gap=max((r['gap'] for r in ring_p1),default=0),
            max_turn=max((r['turn'] for r in ring_p1),default=0),
            relatched=sum(1 for r in self.ring_rows if r['relatched']),
            reached_p2=any(r['stage']==2 for r in self.ring_rows),
            reasons={RING_REASONS.get(k,k):v for k,v in
                     collections.Counter(r['reason'] for r in ring_p1).items()})
        if not self.ring_rows:
            warnings.append('没有收到环岛诊断包：固件可能不是带 type=4 的版本。')
        elif ring_p1 and ring_summary['max_votes']==0:
            warnings.append('P1 期间 votes 一直为 0：入环引导每帧都失败，见 ring_diag.csv 的 reason 列。')
        summary=dict(self.meta,stop_reason=reason,incomplete=incomplete,samples=len(self.rows),
            run_samples=len(samples),complete_images=len(self.image_rows),missing_samples=missing,
            max_image_gap_ms=max(image_gaps,default=0),
            max_sample_gap_ms=max(intervals,default=0),
            max_abs_error=max((abs(r['error']) for r in samples),default=0),
            max_camera_age_ms=max((r['ms']-r['frame_at'] for r in samples if r['ms']>=r['frame_at']),default=0),
            receiver_stats=stats,warnings=warnings,
            basic_analysis_ready=(not incomplete and not self.meta['connected_mid_run'] and len(samples)>=25
                and bool(self.image_rows) and (self.path/'firmware_profile').exists()
                and not missing and max(intervals,default=0)<=100),
            analysis_limits=['编码器单位未经轮径标定，不能直接当作 m/s。','图像采样约 2.9 Hz，不能覆盖两张图之间的所有视觉事件。',
                             '无法替代实车外部视频；碰撞、轮胎打滑与机械卡滞可能需要视频核实。'],
            ring=ring_summary)
        self.write_json('summary.json',summary)
        self.write_json('images/index.json',self.image_rows)
        self.write_json('status.json',dict(status='incomplete' if incomplete else 'finished',reason=reason))
        self.report(summary,samples)
        final=self.path.with_name(self.path.name.replace('_进行中','_不完整' if incomplete else '_已完成'))
        self.path.rename(final);self.path=final
        hashes={str(f.relative_to(final)).replace('\\','/'):hashlib.sha256(f.read_bytes()).hexdigest()
                for f in final.rglob('*') if f.is_file()}
        self.write_json('SHA256.json',hashes)
        archive=final.with_suffix('.zip')
        with zipfile.ZipFile(archive,'w',zipfile.ZIP_DEFLATED) as z:
            for f in final.rglob('*'):
                if f.is_file():z.write(f,final.name+'/'+str(f.relative_to(final)))
        return archive,summary

    def report(self, summary, samples):
        def graph(keys):
            if not samples:return '<p>无行驶采样</p>'
            lo=min(r['ms'] for r in samples);hi=max(r['ms'] for r in samples)
            values=[r[k] for r in samples for k in keys]
            bottom,top=min(values),max(values)
            legend=' '.join(html.escape(k) for k in keys)
            paths=''
            # Keep every timestamp, reduce render complexity only for long runs.
            drawn=samples[::max(1,len(samples)//2000)]
            for key,color in zip(keys,['#16a085','#d35400','#2980b9','#8e44ad']):
                points=' '.join(f'{40+900*(r["ms"]-lo)/max(1,hi-lo):.1f},{200-170*(r[key]-bottom)/max(.001,top-bottom):.1f}' for r in drawn)
                paths+=f'<polyline fill="none" stroke="{color}" stroke-width="1" points="{points}"/>'
            return f'<p>{legend}（纵轴 {bottom:.2f}～{top:.2f}；横轴 {(hi-lo)/1000:.2f} 秒）</p><svg viewBox="0 0 960 220">{paths}</svg>'
        images=''.join(f'<figure><figcaption>{i["ms"]} ms</figcaption><img src="images/{i["stem"]}_overlay.svg"></figure>' for i in self.image_rows)
        ring_note=''
        rows=self.ring_rows
        if rows:
            def trace(key,color):
                lo=rows[0]['ms'];hi=rows[-1]['ms']
                top=max(1,max(r[key] for r in rows))
                step=max(1,len(rows)//2000)
                pts=' '.join(f'{40+900*(r["ms"]-lo)/max(1,hi-lo):.1f},{200-170*r[key]/top:.1f}'
                             for r in rows[::step])
                return f'<polyline fill="none" stroke="{color}" stroke-width="1" points="{pts}"/>'
            reasons=collections.Counter(RING_REASONS.get(r['reason'],r['reason']) for r in rows if r['stage']==1)
            ring_note=('<h2>环岛 P1 证据</h2>'
                       '<p>红=votes（需连续到 6），蓝=both，绿=gap，紫=turn（后三者需 ≥needed）。'
                       f' 关键帧 {len(rows)} 条。P1 期间引导失败原因分布：{html.escape(str(dict(reasons)) or "无")}</p>'
                       f'<svg viewBox="0 0 960 220">{trace("votes","#c0392b")}{trace("both","#2980b9")}'
                       f'{trace("gap","#27ae60")}{trace("turn","#8e44ad")}</svg>')
        body=('<!doctype html><meta charset="utf-8"><title>跑车记录</title><style>body{font:16px sans-serif;max-width:1100px;margin:30px auto;background:#f5f7fa;color:#123}svg{background:white;width:100%}figure{display:inline-block;margin:10px;padding:10px;background:white}img{width:282px;image-rendering:pixelated}pre{white-space:pre-wrap}</style>'
              '<h1>跑车记录</h1><pre>'+html.escape(json.dumps(summary,ensure_ascii=False,indent=2))+'</pre>'+
              '<p>赛道状态 element：'+html.escape('；'.join(f'{i}={name}' for i,name in enumerate(ELEMENTS)))+'</p>'+
              '<h2>循迹偏差</h2>'+graph(['error'])+'<h2>左右轮目标与实际速度（计数/10ms）</h2>'+graph(['target_l','speed_l','target_r','speed_r'])+
              '<h2>电机输出</h2>'+graph(['pwm_l','pwm_r'])+'<h2>舵机脉宽</h2>'+graph(['servo_us'])+
              ring_note+'<h2>灰度采样与二值识别线：青=左，红=中，绿=右</h2>'+images)
        (self.path/'report.html').write_text(body,encoding='utf-8')

class Recorder:
    """Only observed countdown/run transitions create runs. Silence is incomplete."""
    def __init__(self, root, profiles, notify=lambda message:None):
        self.root,self.profiles=Path(root),Path(profiles)
        self.notify=notify;self.parser=Parser();self.assembler=ImageAssembler()
        self.history=collections.deque(maxlen=150)
        self.raw_history=collections.deque(maxlen=1000)
        self.writer=None;self.profile_id=None;self.last_ms=None;self.last_rx=None
        self.stop_at=None;self.stop_reason=None;self.last_mode=None;self.done=[]
        self.active_run=None;self.last_sample_seq=None;self.start_stats=None
        self.total_rx=0
        self.last_sample=None
        self.last_ring=None

    def feed(self, data, now=None):
        now=time.monotonic() if now is None else now
        self.total_rx+=len(data)
        for kind,payload,raw in self.parser.feed(data):
            if kind==3 and len(payload)==64:
                try:
                    profile=payload.decode('ascii')
                    if any(c not in '0123456789abcdef' for c in profile):continue
                except UnicodeDecodeError:continue
                self.profile_id=profile
                if self.writer:self.writer.profile(profile)
            elif kind==1 and len(payload)==SAMPLE.size:
                s=dict(zip(FIELDS,SAMPLE.unpack(payload)))
                if not all(math.isfinite(s[k]) for k in FIELDS[14:]) or s['mode']>4 or s['fault']>6:
                    continue
                # Device reboot and 32-bit timer wrap are separated, never joined.
                if self.last_ms is not None and s['ms']<self.last_ms:
                    self.close('device_restart_or_timer_wrap',True)
                    self.history.clear();self.raw_history.clear();self.assembler=ImageAssembler()
                    self.active_run=None;self.last_mode=None
                self.last_ms=s['ms'];self.last_rx=now
                self.last_sample=s
                running=s['mode'] in (1,2)
                if running and self.active_run!=s['run_id']:
                    self.close(self.stop_reason or 'next_run_before_finalization',self.stop_at is None)
                    self.active_run=s['run_id']
                    self.start_stats=dict(self.parser.stats)
                    self.writer=RunWriter(self.root,self.profiles,self.profile_id,s['run_id'],s['ms'],s['mode']==2)
                    for t,row in self.history:
                        if s['ms']-row['ms']<=2000:self.writer.sample(row,'pre')
                    for t,p in self.raw_history:
                        if now-t<=2:self.writer.raw.write(p)
                    self.notify('开始记录：'+self.writer.path.name)
                if self.writer:
                    if self.last_mode!=s['mode']:
                        self.writer.event('mode_change',dict(ms=s['ms'],mode=MODES[s['mode']],fault=FAULTS[s['fault']]))
                    if not running and self.stop_at is None:
                        self.stop_at=now
                        self.stop_reason=('fault_'+FAULTS[s['fault']] if s['mode']==4 else
                                          'automatic_finish' if s['mode']==3 else
                                          'countdown_cancelled' if self.last_mode==1 else 'stop_button')
                        self.notify('已收到停车，保存后续 2 秒数据…')
                    self.writer.sample(s,'run' if running else 'post')
                self.last_mode=s['mode'];self.last_sample_seq=s['sample_seq']
                self.history.append((now,s))
            elif kind==2:
                item=self.assembler.feed(payload)
                if item and self.writer and item['run_id']==self.active_run:
                    self.writer.image(item)
            elif kind==4 and len(payload)==RING.size:
                values=list(RING.unpack(payload))
                if values[2]!=1:          # reason is only meaningful while in P1
                    values[9]=-1
                row=dict(zip(RING_FIELDS,values))
                self.last_ring=row
                if self.writer and row['run_id']==self.active_run:
                    self.writer.ring(row)
            if self.writer:self.writer.raw.write(raw)
            self.raw_history.append((now,raw))
        self.tick(now)

    def tick(self, now=None):
        now=time.monotonic() if now is None else now
        if self.writer and self.last_rx is not None and now-self.last_rx>3:
            self.close('link_lost_or_power_off',True)
            self.notify('串口无遥测超过 3 秒，已归档为“不完整”；重新连接后再跑。')
        elif self.writer and self.stop_at is not None and now-self.stop_at>=2:
            self.close(self.stop_reason,False)

    def close(self, reason='receiver_closed', incomplete=True):
        if self.writer:
            stats={k:v-(self.start_stats or {}).get(k,0) for k,v in self.parser.stats.items()}
            stats['incomplete_images']=self.assembler.incomplete+len(self.assembler.pending)
            result=self.writer.finish(reason,stats,incomplete)
            self.done.append(result);self.notify('已归档：'+str(result[0]))
        self.writer=None;self.stop_at=None;self.stop_reason=None

def recover_interrupted(root):
    """Recover flushed CSV/raw files after receiver/PC termination; never label as finished."""
    results=[]
    root=Path(root)
    for path in root.glob('第*次_*_进行中'):
        try:
            obj=RunWriter.__new__(RunWriter);obj.path=path
            obj.meta=json.loads((path/'run.json').read_text('utf-8'))
            obj.rows=[]
            with (path/'telemetry.csv').open(encoding='utf-8-sig',newline='') as f:
                for row in csv.DictReader(f):
                    try:
                        for key in FIELDS[:14]:row[key]=int(row[key])
                        for key in FIELDS[14:]:row[key]=float(row[key])
                        obj.rows.append(row)
                    except (ValueError,TypeError):pass
            obj.image_rows=[]
            stems=set()
            for pat,suffix in (('*_gray.png','_gray.png'),('*_binary.png','_binary.png')):
                for f in (path/'images').glob(pat):
                    stems.add(f.name.removesuffix(suffix))
            for stem in sorted(stems):
                if (path/'images'/f'{stem}_overlay.svg').exists():
                    ms,image_id=map(int,stem.split('_'));obj.image_rows.append(dict(ms=ms,image_id=image_id,stem=stem))
            obj.csv_file=(path/'telemetry.csv').open('a',encoding='utf-8',newline='')
            obj.raw=(path/'raw_protocol.bin').open('ab')
            obj.events=(path/'events.jsonl').open('a',encoding='utf-8')
            results.append(obj.finish('receiver_or_pc_terminated',{},True)[0])
        except Exception as e:
            (path/'恢复错误.txt').write_text(str(e),encoding='utf-8')
    return results
