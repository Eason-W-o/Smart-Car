#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""CRLG-1 跑车记录分析器（仅标准库）。

输入：记录器自动归档目录（第NNN次_YYYYMMDD_HHMMSS_已完成）或同名 .zip。
输出：
  * 终端摘要（关键数字 + summary.json 核对结果）；
  * Markdown 报告，默认写到 <本脚本>/../../work/跑车分析/<归档名>_分析.md。

设计原则：
  1. 归档目录只读：不写、不改、不删归档内任何文件（归档带 SHA256.json）。
  2. 不 import recorder_core.py：协议解析、图像分片重组、summary 重算均独立实现，
     以便交叉验证记录器的归档结果。
  3. 只用标准库（csv/json/struct/zlib/math/statistics/argparse/...），
     兼容系统 Python 3.8+ 与 D:\\智能车\\tools\\pyocd-env 的 Python 3.12。

用法示例：
    python analyze_run.py "D:\\智能车\\无线串口项目\\camera_car\\跑车记录\\第001次_xxx_已完成"
    python analyze_run.py 第001次_xxx_已完成.zip --out D:\\智能车\\work\\跑车分析
    # 也可以一次分析多个归档（录完多次跑车后批量出报告）
    python analyze_run.py 第001次_*_已完成 第002次_*_已完成
"""
from __future__ import annotations

import argparse
import collections
import csv
import datetime as dt
import hashlib
import json
import math
import shutil
import statistics
import struct
import sys
import tempfile
import zipfile
import zlib
from pathlib import Path

# ---------------------------------------------------------------------------
# CRLG-1 协议常量（与 recorder_core.py / run_log.h 保持一致）
# ---------------------------------------------------------------------------
MAGIC = b'CRLG'
PACKET_HEADER = struct.Struct('<BBIH')          # ver, kind, seq, payload_len
SAMPLE = struct.Struct('<6I8B12f')              # run_log_sample_t，80 字节
SAMPLE_SIZE = 80
FIELDS = ('ms run_id sample_seq frame_at distance dropped mode fault element valid '
          'threshold confidence zebra fixed_pwm error speed_factor speed_setting '
          'target target_l target_r speed_l speed_r pwm_l pwm_r servo_us derivative').split()
INT_FIELDS = FIELDS[:14]
FLOAT_FIELDS = FIELDS[14:]
MODES = ['WAIT', 'COUNTDOWN', 'RUN', 'FINISH', 'FAULT']
MODE_ZH = {'WAIT': '等待/停车', 'COUNTDOWN': '发车倒计时', 'RUN': '行驶',
           'FINISH': '终点完成', 'FAULT': '故障停车'}
FAULTS = ['NONE', 'CAMERA', 'LINE', 'ENCODER', 'STALL', 'DIRECTION', 'FINISH_TIMEOUT']
ELEMENTS = ['普通道路', '十字', '左环岛内', '右环岛内', '左侧障碍', '右侧障碍',
            '斑马线', '丢线', '左入环', '右入环', '左出环候选', '右出环候选']
IMAGE_SIZE = 5640 + 2880 + 360                  # 灰度 94x60 + 二值 24x120 + 三行识别线 360
RING = struct.Struct('<II10BII')                # CRLG type=4 环岛诊断包 payload（26B）
RING_FIELDS = ('ms run_id stage votes misses both gap turn needed reason relatched '
               'p2_reason entry_elapsed_ms entry_counts').split()
RING_STAGES = ['P0空闲', 'P1入环', 'P2环内', 'P3出环口', 'P4候选', 'P5出环对齐', 'P6失败']
RING_REASONS = {0: '引导正常', 1: '找不到锚点', 2: '行数不够', 3: '图像质量不达标', -1: '不在P1'}
SAMPLE_PERIOD_MS = 20                            # run_log.c: 非切换时 ms%20==0 才入队
QUEUE_SIZE = 64                                  # run_log.c: 车端发送队列深度
DEFAULT_OUT = Path(__file__).resolve().parent.parent.parent / 'work' / '跑车分析'
REPORT_TABLE_LIMIT = 12                          # 长表格最多展示多少段


# ---------------------------------------------------------------------------
# 小工具
# ---------------------------------------------------------------------------
def fmt_ms(ms):
    return f'{ms} ms'


def fmt_s(ms):
    return f'{ms / 1000.0:.3f} s'


def fmt_pct(a, b):
    return f'{100.0 * a / b:.1f}%' if b else '—'


def md_table(headers, rows):
    out = ['| ' + ' | '.join(str(h) for h in headers) + ' |',
           '|' + '|'.join('---' for _ in headers) + '|']
    for row in rows:
        out.append('| ' + ' | '.join(str(c) for c in row) + ' |')
    return '\n'.join(out)


def read_json(path, default=None):
    try:
        return json.loads(Path(path).read_text(encoding='utf-8'))
    except FileNotFoundError:
        return default
    except Exception as exc:                      # 损坏的 JSON 不应让分析器崩溃
        return {'_error': repr(exc)}


def parse_number(text):
    """把 profile.json 里的 '#define 值' 字符串转成数字（去掉 f/u 后缀与括号）。"""
    if text is None:
        return None
    s = str(text).strip().strip('"').strip()
    while s.startswith('(') and s.endswith(')'):
        s = s[1:-1].strip()
    if s.endswith(('f', 'F', 'u', 'U')):
        s = s[:-1]
    try:
        return int(s, 0)
    except ValueError:
        try:
            return float(s)
        except ValueError:
            return None


def pred_runs(items, pred):
    """把满足 pred 的连续元素分组（组内保持原顺序）。"""
    groups, cur = [], []
    for item in items:
        if pred(item):
            cur.append(item)
        elif cur:
            groups.append(cur)
            cur = []
    if cur:
        groups.append(cur)
    return groups


def consecutive_groups(items, key):
    """按 key 值把相邻元素分组：[(value, [items...]), ...]。"""
    groups = []
    for item in items:
        value = key(item)
        if groups and groups[-1][0] == value:
            groups[-1][1].append(item)
        else:
            groups.append((value, [item]))
    return groups


class Report:
    """收集 Markdown 段落，同时记录交叉核对项与终端摘要事实。"""

    def __init__(self):
        self.lines = []
        self.checks = []
        self.facts = {}

    def add(self, *lines):
        self.lines.extend(lines)

    def heading(self, text):
        self.add(text, '')

    def check(self, name, expected, actual, ok=None, note=''):
        if ok is None:
            okay = expected == actual
        else:
            okay = bool(ok)
        self.checks.append(dict(name=name, expected=expected, actual=actual,
                                ok=okay, note=note))
        return okay

    def check_close(self, name, expected, actual, tol=1e-6, note=''):
        try:
            okay = expected is not None and actual is not None and \
                abs(float(expected) - float(actual)) <= tol
        except (TypeError, ValueError):
            okay = expected == actual
        return self.check(name, expected, actual, ok=okay, note=note)

    def text(self):
        return '\n'.join(self.lines) + '\n'


# ---------------------------------------------------------------------------
# 归档定位 / 读取
# ---------------------------------------------------------------------------
def resolve_archive(arg):
    """返回 (归档目录 Path, 临时目录 Path|None, 显示用名称)。zip 会解压到临时目录。"""
    path = Path(arg).expanduser()
    if not path.exists():
        raise SystemExit(f'找不到归档：{path}')
    if path.is_file() and path.suffix.lower() == '.zip':
        temp = Path(tempfile.mkdtemp(prefix='crlg_analyze_'))
        with zipfile.ZipFile(path) as zf:
            zf.extractall(temp)
        candidates = [p for p in sorted(temp.iterdir()) if p.is_dir()]
        with_csv = [p for p in candidates if (p / 'telemetry.csv').is_file()]
        archive = with_csv[0] if with_csv else (candidates[0] if len(candidates) == 1 else temp)
        return archive, temp, path.stem
    if path.is_file():
        raise SystemExit(f'不支持的文件类型（需要目录或 .zip）：{path}')
    if not (path / 'telemetry.csv').is_file():
        subs = [p for p in sorted(path.iterdir())
                if p.is_dir() and (p / 'telemetry.csv').is_file()]
        if len(subs) == 1:
            return subs[0], None, subs[0].name
        raise SystemExit(f'目录中没有 telemetry.csv：{path}'
                         + (f'（其下有 {len(subs)} 个归档，请指定具体归档）' if subs else ''))
    return path, None, path.name


def load_telemetry(archive):
    rows, skipped = [], 0
    path = archive / 'telemetry.csv'
    with path.open(encoding='utf-8-sig', newline='') as fh:
        for raw in csv.DictReader(fh):
            try:
                row = {k: int(raw[k]) for k in INT_FIELDS}
                row.update({k: float(raw[k]) for k in FLOAT_FIELDS})
                if not all(math.isfinite(row[k]) for k in FLOAT_FIELDS):
                    raise ValueError('non-finite float')
            except (KeyError, TypeError, ValueError):
                skipped += 1
                continue
            row['host_time'] = raw.get('host_time', '') or ''
            row['phase'] = raw.get('phase', '') or ''
            if not row['phase']:  # 兼容没有 phase 列的旧归档
                row['phase'] = 'run' if row['mode'] in (1, 2) else 'pre'
            rows.append(row)
    return rows, skipped


def load_image_index(archive):
    index = read_json(archive / 'images' / 'index.json')
    images = []
    if isinstance(index, list):
        for item in index:
            try:
                images.append(dict(ms=int(item['ms']), image_id=int(item['image_id']),
                                   stem=str(item.get('stem', ''))))
            except (KeyError, TypeError, ValueError):
                continue
    if not images:  # 回退：从文件名恢复（<ms:010d>_<image_id:06d>_gray.png）
        for png in sorted((archive / 'images').glob('*_gray.png')):
            stem = png.name[:-len('_gray.png')]
            try:
                ms_s, id_s = stem.split('_')
                images.append(dict(ms=int(ms_s), image_id=int(id_s), stem=stem))
            except ValueError:
                continue
    images.sort(key=lambda i: (i['ms'], i['image_id']))
    return images


def load_ring(archive):
    path = archive / 'ring_diag.csv'
    rows = []
    if not path.is_file():
        return rows
    with path.open(encoding='utf-8-sig', newline='') as fh:
        for raw in csv.DictReader(fh):
            try:
                row = {k: int(raw[k]) for k in RING_FIELDS}
            except (KeyError, TypeError, ValueError):
                continue
            row['host_time'] = raw.get('host_time', '') or ''
            rows.append(row)
    return rows


# ---------------------------------------------------------------------------
# raw_protocol.bin 独立解析（镜像 recorder_core.Parser 语义，但为独立实现）
# ---------------------------------------------------------------------------
def parse_raw(data):
    """返回 dict(stats, packets, leftover)；packets 元素含 kind/seq/offset/size/payload。"""
    stats = dict(crc_errors=0, discarded_bytes=0, packet_gaps=0, packets=0)
    packets, buf, last_seq = [], bytearray(data), None
    while len(buf) >= 12:
        at = buf.find(MAGIC)
        if at < 0:
            stats['discarded_bytes'] += max(0, len(buf) - 3)
            del buf[:-3]
            break
        if at:
            stats['discarded_bytes'] += at
            del buf[:at]
        if len(buf) < 12:
            break
        ver, kind, seq, length = PACKET_HEADER.unpack_from(buf, 4)
        if ver != 1 or kind not in (1, 2, 3, 4) or length > 240:
            stats['discarded_bytes'] += 1
            del buf[0]
            continue
        size = length + 16
        if len(buf) < size:
            break
        packet = bytes(buf[:size])
        if zlib.crc32(packet[4:-4]) != struct.unpack_from('<I', packet, size - 4)[0]:
            stats['crc_errors'] += 1
            del buf[0]
            continue
        offset = len(data) - len(buf)
        del buf[:size]
        if last_seq is not None:
            diff = (seq - last_seq) & 0xffffffff
            if 1 < diff < 0x80000000:
                stats['packet_gaps'] += diff - 1
        last_seq = seq
        stats['packets'] += 1
        packets.append(dict(kind=kind, seq=seq, offset=offset, size=size,
                            payload=packet[12:-4]))
    return dict(stats=stats, packets=packets, leftover=bytes(buf))


def unpack_samples(packets):
    samples = []
    for packet in packets:
        if packet['kind'] != 1 or len(packet['payload']) != SAMPLE_SIZE:
            continue
        samples.append(dict(zip(FIELDS, SAMPLE.unpack(packet['payload']))))
    return samples


def assemble_images(packets):
    """按 recorder_core.ImageAssembler 的规则重组图像（最多 4 个在途，超限淘汰最旧）。"""
    pending, evicted, complete = {}, 0, []
    for packet in packets:
        if packet['kind'] != 2 or len(packet['payload']) < 21:
            continue
        run, image_id, ms, total, offset = struct.unpack_from('<5I', packet['payload'])
        chunk = packet['payload'][20:]
        if total != IMAGE_SIZE or offset + len(chunk) > total:
            continue
        key = (run, image_id, ms)
        if key not in pending:
            if len(pending) >= 4:
                del pending[next(iter(pending))]
                evicted += 1
            pending[key] = [bytearray(total), bytearray(total), 0]
        buf, seen, count = pending[key]
        for idx, value in enumerate(chunk, offset):
            if not seen[idx]:
                seen[idx] = 1
                count += 1
            buf[idx] = value
        pending[key][2] = count
        if count == total:
            del pending[key]
            complete.append(dict(run_id=run, image_id=image_id, ms=ms))
    return dict(complete=complete, pending=len(pending), evicted=evicted)


def unpack_ring_packets(packets):
    rows = []
    for packet in packets:
        if packet['kind'] != 4 or len(packet['payload']) != RING.size:
            continue
        values = list(RING.unpack(packet['payload']))
        if values[2] != 1:                     # reason 只在 P1 有意义
            values[9] = -1
        rows.append(dict(zip(RING_FIELDS, values)))
    return rows


def verify_archive_hashes(archive):
    """用归档自带的 SHA256.json 校验文件未被改动（证明分析过程只读）。"""
    data = read_json(archive / 'SHA256.json')
    if not isinstance(data, dict) or not data:
        return None
    bad, missing = [], []
    for rel, expected in data.items():
        target = archive / rel
        if not target.is_file():
            missing.append(rel)
            continue
        if hashlib.sha256(target.read_bytes()).hexdigest() != expected:
            bad.append(rel)
    return dict(total=len(data), bad=bad, missing=missing)


def rebuild_build_id(profile_dir):
    """按 tools/build_run_profile.py 的算法，用归档内的固件快照重算 build_id。"""
    src = profile_dir / 'source'
    if not src.is_dir():
        return None, '归档没有 firmware_profile/source 快照'
    sources = sorted((src / 'demo/user').rglob('*.c')) + sorted((src / 'demo/user').rglob('*.h'))
    sources = [p for p in sources if p.name != 'run_log_build.h']
    for name in ('zf_device_wireless_uart.h', 'zf_device_wireless_uart.c', 'zf_device_mt9v03x.h'):
        target = src / 'libraries/zf_device' / name
        if not target.is_file():
            return None, f'快照缺少 libraries/zf_device/{name}'
        sources.append(target)
    for rel in ('demo/mdk/rt1064.uvprojx', 'tools/build_run_profile.py'):
        target = src / rel
        if not target.is_file():
            return None, f'快照缺少 {rel}'
        sources.append(target)
    digest = hashlib.sha256()
    for source in sources:
        digest.update(source.relative_to(src).as_posix().encode('utf-8'))
        digest.update(source.read_bytes())
    return digest.hexdigest(), ''


# ---------------------------------------------------------------------------
# 分析主体
# ---------------------------------------------------------------------------
class ArchiveAnalysis:
    def __init__(self, archive, display_name):
        self.archive = archive
        self.name = display_name
        self.report = Report()
        self.rows = []
        self.skipped_rows = 0
        self.run_json = {}
        self.summary = {}
        self.status = {}
        self.events = []
        self.images = []
        self.ring_rows = []
        self.profile = {}
        self.raw = None
        self.raw_available = False
        self.samples_raw = []
        self.images_raw = dict(complete=[], pending=0, evicted=0)
        self.ring_raw = []
        self.window_stats = None
        self.trigger = None
        self.trigger_packet_index = None
        self.has_profile = False
        self.mode_segments = []
        self.hash_result = None

    # -- 阶段 0：加载 ------------------------------------------------------
    def load(self):
        self.rows, self.skipped_rows = load_telemetry(self.archive)
        if not self.rows:
            raise SystemExit(f'telemetry.csv 没有可解析的数据行：{self.archive}')
        self.run_json = read_json(self.archive / 'run.json') or {}
        self.summary = read_json(self.archive / 'summary.json') or {}
        self.status = read_json(self.archive / 'status.json') or {}
        self.images = load_image_index(self.archive)
        self.ring_rows = load_ring(self.archive)
        self.hash_result = verify_archive_hashes(self.archive)
        profile_dir = self.archive / 'firmware_profile'
        if profile_dir.is_dir():
            self.has_profile = True
            self.profile = read_json(profile_dir / 'profile.json') or {}

        events_path = self.archive / 'events.jsonl'
        if events_path.is_file():
            for line in events_path.read_text(encoding='utf-8').splitlines():
                line = line.strip()
                if not line:
                    continue
                try:
                    self.events.append(json.loads(line))
                except json.JSONDecodeError:
                    continue

        raw_path = self.archive / 'raw_protocol.bin'
        if raw_path.is_file():
            raw_bytes = raw_path.read_bytes()
            self.raw = parse_raw(raw_bytes)
            self.raw_available = True
            self.samples_raw = unpack_samples(self.raw['packets'])
            self.images_raw = assemble_images(self.raw['packets'])
            self.ring_raw = unpack_ring_packets(self.raw['packets'])
            self._locate_trigger(raw_bytes)

    def _locate_trigger(self, raw_bytes):
        """定位“记录器开始建档”的那条样本，用于从 raw 中切出接收统计窗口。"""
        run_rows = [r for r in self.rows if r['phase'] == 'run']
        if not run_rows:
            run_rows = [r for r in self.rows if r['mode'] in (1, 2)]
        if not run_rows:
            return
        self.trigger = run_rows[0]
        for idx, packet in enumerate(self.raw['packets']):
            if packet['kind'] != 1:
                continue
            sample_seq = struct.unpack_from('<I', packet['payload'], 8)[0]
            if sample_seq == self.trigger['sample_seq']:
                self.trigger_packet_index = idx
                break
        if self.trigger_packet_index is not None:
            packet = self.raw['packets'][self.trigger_packet_index]
            window_start = packet['offset'] + packet['size']
            self.window_stats = parse_raw(raw_bytes[window_start:])['stats']

    # -- 阶段 1：分组 ------------------------------------------------------
    def _group_rows(self):
        self.phase_run = [r for r in self.rows if r['phase'] == 'run']
        if not self.phase_run:
            self.phase_run = [r for r in self.rows if r['mode'] in (1, 2)]
        self.drive = [r for r in self.rows if r['mode'] == 2]        # 真正在跑
        self.countdown = [r for r in self.rows if r['mode'] == 1]
        self.mode_segments = consecutive_groups(self.rows, lambda r: r['mode'])

    # -- 参数读取 ----------------------------------------------------------
    def _params(self):
        return (self.profile or {}).get('parameters') or {}

    def param(self, key, default=None):
        value = parse_number(self._params().get(key))
        return default if value is None else value

    def _fixed_pwm(self):
        base = self.drive or self.phase_run
        return any(r['fixed_pwm'] for r in base) if base else False

    def _seq_gaps(self):
        gaps = []
        for a, b in zip(self.rows, self.rows[1:]):
            if b['sample_seq'] < a['sample_seq']:
                continue
            missing = b['sample_seq'] - a['sample_seq'] - 1
            if missing > 0:
                gaps.append(dict(before=a, after=b, missing=missing,
                                 dropped_delta=b['dropped'] - a['dropped']))
        return gaps

    def _missing_total(self):
        return sum(g['missing'] for g in self._seq_gaps())

    def _servo_saturation(self):
        base = self.drive or self.phase_run
        lo = self.param('CAR_SERVO_MIN_US')
        hi = self.param('CAR_SERVO_MAX_US')
        if lo is None or hi is None:      # 没有固件参数时用实际出现的最值兜底
            values = [r['servo_us'] for r in base]
            return dict(sat_min=0, sat_max=0, sat_total=0,
                        lo=min(values) if values else 0.0,
                        hi=max(values) if values else 0.0,
                        lo_groups=[], hi_groups=[])
        eps = 0.51
        sat_min = [r for r in base if r['servo_us'] <= lo + eps]
        sat_max = [r for r in base if r['servo_us'] >= hi - eps]
        return dict(sat_min=len(sat_min), sat_max=len(sat_max),
                    sat_total=len({id(r) for r in sat_min} | {id(r) for r in sat_max}),
                    lo=lo, hi=hi,
                    lo_groups=pred_runs(base, lambda r: r['servo_us'] <= lo + eps),
                    hi_groups=pred_runs(base, lambda r: r['servo_us'] >= hi - eps))

    # -- 各分析节 ----------------------------------------------------------
    def _write_header(self):
        rep = self.report
        rep.add(f'# 跑车记录分析：{self.name}', '')
        rep.add(f'- 归档：`{getattr(self, "source_display", self.archive)}`')
        rep.add(f'- telemetry.csv：数据行 {len(self.rows)}（另表头 1 行），'
                f'解析失败 {self.skipped_rows} 条')
        raw_path = self.archive / 'raw_protocol.bin'
        if raw_path.is_file():
            rep.add(f'- raw_protocol.bin：{raw_path.stat().st_size} 字节'
                    + ('；SHA256.json 存在' if (self.archive / 'SHA256.json').is_file() else ''))
        if self.hash_result:
            result = self.hash_result
            if result['bad'] or result['missing']:
                rep.add(f'- ⚠ 归档 SHA256 校验异常：{len(result["bad"])} 个文件内容不符、'
                        f'{len(result["missing"])} 个文件缺失（共 {result["total"]} 项）')
            else:
                rep.add(f'- 归档 SHA256 校验：{result["total"]} 个文件全部一致'
                        '（分析过程只读，未改动归档）')
        rep.add(f'- 分析时间：{dt.datetime.now().strftime("%Y-%m-%d %H:%M:%S")}')
        rep.add(f'- 固件 build_id：`{self.summary.get("profile_id") or self.profile.get("build_id") or "未知"}`')
        rep.add('')
        rep.add('> 说明：本报告由 tools/run_analyzer/analyze_run.py 独立重算；归档目录未被修改。')
        rep.add('')

    def _write_summary(self):
        rep = self.report
        info = []
        info.append(f'- 记录覆盖：{len(self.rows)} 条采样，ms {self.rows[0]["ms"]} → '
                    f'{self.rows[-1]["ms"]}（{fmt_s(self.rows[-1]["ms"] - self.rows[0]["ms"])}）')
        run_segments = [g for mode, g in self.mode_segments if mode == 2]
        if run_segments:
            seg = run_segments[0]
            info.append(f'- RUN 段（mode=2，真正行驶）：{len(seg)} 帧，'
                        f'ms {seg[0]["ms"]} → {seg[-1]["ms"]}'
                        f'（{fmt_s(seg[-1]["ms"] - seg[0]["ms"])}）')
        base = self.drive or self.phase_run
        if base:
            errs = [r['error'] for r in base]
            over20 = sum(1 for e in errs if abs(e) > 20)
            over40 = sum(1 for e in errs if abs(e) > 40)
            info.append(f'- 循迹偏差：|error| 最大 {max(abs(e) for e in errs):.2f} px'
                        f'（mean {statistics.fmean(errs):+.2f}）；'
                        f'|error|>20 占 {over20}/{len(errs)}（{fmt_pct(over20, len(errs))}），'
                        f'>40 占 {over40}/{len(errs)}（{fmt_pct(over40, len(errs))}）')
            lost = sum(1 for r in base if r['valid'] == 0)
            info.append(f'- 丢线（valid=0）：{lost}/{len(base)} 帧（{fmt_pct(lost, len(base))}）')
            sat = self._servo_saturation()
            info.append(f'- 舵机：触到下限 {sat["sat_min"]} 帧 / 上限 {sat["sat_max"]} 帧，'
                        f'合计 {sat["sat_total"]}/{len(base)}'
                        f'（{fmt_pct(sat["sat_total"], len(base))}）')
        info.append(f'- 采样缺口：{self._missing_total()} 条（{len(self._seq_gaps())} 处）；'
                    f'summary.missing_samples={self.summary.get("missing_samples", "—")}')
        info.append(f'- 固定 PWM：{"开启（速度闭环不控制实际油门）" if self._fixed_pwm() else "关闭"}；'
                    f'完整图像 {len(self.images)} 张')
        stop = self.summary.get('stop_reason') or self.status.get('reason') or '未知'
        incomplete = '是（记录不完整）' if self.summary.get('incomplete') else '否'
        info.append(f'- 停车原因：`{stop}`；归档状态：{self.status.get("status", "未知")}；'
                    f'incomplete={incomplete}')
        rep.add('## 0. 摘要', '', *info, '')

    def _write_issues(self):
        """自动提示放在最前面：本次跑车最值得先看的几条结论。"""
        rep = self.report
        issues = []
        if self._fixed_pwm():
            issues.append('固定 PWM 模式：实际油门固定，速度闭环/PID/目标速度未生效。')
        gaps = self._seq_gaps()
        total = self._missing_total()
        if total:
            biggest = max(gaps, key=lambda g: g['missing']) if gaps else None
            text = f'采样缺失 {total} 条（{len(gaps)} 处）'
            if biggest:
                text += (f'，最大一处 {biggest["missing"]} 条'
                         f'（ms {biggest["before"]["ms"]}→{biggest["after"]["ms"]}）')
            issues.append(text + '；缺口内车端行为不可见，不能当作正常运动。')
        base = self.drive or self.phase_run
        if base:
            lost = sum(1 for r in base if r['valid'] == 0)
            if lost:
                issues.append(f'丢线 {lost} 帧（{fmt_pct(lost, len(base))}），'
                              '见第 4 节分段。')
            sat = self._servo_saturation()
            if sat['sat_total']:
                issues.append(f'舵机饱和 {sat["sat_total"]}/{len(base)} 帧'
                              f'（{fmt_pct(sat["sat_total"], len(base))}），'
                              '转向余量不足或弯道过急。')
        if len(self.images) >= 2:
            image_ms = sorted(i['ms'] for i in self.images)
            max_gap = max(b - a for a, b in zip(image_ms, image_ms[1:]))
            if max_gap > 1500:
                issues.append(f'完整图像最大间隔 {max_gap} ms，两张图之间的视觉事件可能漏拍。')
        if self.summary.get('incomplete'):
            issues.append('记录不完整（未确认正常停车），只有 partial 数据。')
        stop = self.summary.get('stop_reason') or self.status.get('reason') or ''
        if stop.startswith('fault_'):
            issues.append(f'本次以故障停车结束：`{stop}`（故障码枚举：{", ".join(FAULTS[1:])}）。')
        elif stop == 'automatic_finish':
            issues.append('自动终点完赛（斑马线 + 里程判定，进入 FINISH）。')
        if self.skipped_rows:
            issues.append(f'telemetry.csv 有 {self.skipped_rows} 行解析失败被跳过。')
        if not issues:
            issues.append('未发现明显异常。')
        rep.add('## 1. 自动提示（先看这里）', '')
        for text in issues:
            rep.add(f'- {text}')
        rep.add('')

    def _write_timeline(self):
        rep = self.report
        rep.heading('## 2. 时间线与 mode 分段')
        table = []
        for mode, group in self.mode_segments:
            name = MODES[mode] if 0 <= mode < len(MODES) else f'UNKNOWN({mode})'
            table.append([name, MODE_ZH.get(name, ''), group[0]['ms'], group[-1]['ms'],
                          len(group), fmt_s(group[-1]['ms'] - group[0]['ms'])])
        rep.add(md_table(['mode', '含义', '起始 ms', '结束 ms', '帧数', '跨度'], table), '')
        rep.add(f'- 采样周期：标称 {SAMPLE_PERIOD_MS} ms（run_log.c：非 mode 切换时 '
                '`ms%20==0` 才入队；mode 切换时额外补一条）。')
        if self.countdown:
            rep.add(f'- COUNTDOWN（按 C15 后 1.5 s 倒计时，电机断电）= {len(self.countdown)} 帧，'
                    f'{fmt_s(self.countdown[-1]["ms"] - self.countdown[0]["ms"])}。')
        if self.drive:
            rep.add(f'- RUN（真正行驶）= {len(self.drive)} 帧，'
                    f'ms {self.drive[0]["ms"]} → {self.drive[-1]["ms"]}'
                    f'（{fmt_s(self.drive[-1]["ms"] - self.drive[0]["ms"])}）。')
        mode_events = [e for e in self.events if e.get('event') == 'mode_change']
        if mode_events:
            pieces = []
            for event in mode_events:
                info = event.get('info') or {}
                pieces.append(f'{info.get("ms", "?")} ms → {info.get("mode", "?")}'
                              f'（fault={info.get("fault", "?")}）')
            rep.add('- events.jsonl 记录的 mode 切换：' + '；'.join(pieces))
        finished = [e for e in self.events if e.get('event') == 'archive_finished']
        if finished:
            info = finished[-1].get('info') or {}
            rep.add(f'- 归档事件：reason=`{info.get("reason")}`，incomplete={info.get("incomplete")}')
        # events.jsonl 与 CSV 交叉核对
        transition = []
        for event in mode_events:
            info = event.get('info') or {}
            ms, mode = info.get('ms'), info.get('mode')
            if mode not in MODES:
                continue
            expected_mode = MODES.index(mode)
            match = [r for r in self.rows if r['ms'] == ms]
            transition.append(bool(match) and match[0]['mode'] == expected_mode)
        if transition:
            bad = sum(1 for ok in transition if not ok)
            self.report.check('events.jsonl mode 切换与 telemetry.csv 一致',
                              f'{len(transition)} 次', f'{len(transition) - bad} 次一致',
                              ok=not bad)
        rep.add('')
        if self.drive:
            last_run = self.drive[-1]
            later = [r for r in self.rows if r['ms'] > last_run['ms']]
            if later and later[0]['ms'] - last_run['ms'] > SAMPLE_PERIOD_MS * 2:
                rep.add(f'> 注意：RUN 最后一条采样在 {last_run["ms"]} ms，下一条采样在 '
                        f'{later[0]["ms"]} ms（{fmt_s(later[0]["ms"] - last_run["ms"])} 缺口）。'
                        '停车动作落在该缺口内，因此“RUN 时长”只是下限，实际行驶时间略长。')
                rep.add('')

    def _write_elements(self):
        rep = self.report
        rep.heading('## 3. 识别元素（element）分段')
        base = self.drive or self.phase_run
        if not base:
            rep.add('没有行驶采样。', '')
            return
        rep.add('> element 取“该采样时最近一帧”的 track 分类（元素状态机逐帧更新），'
                '因此元素切换点的时间分辨率约一帧。', '')
        counts = collections.Counter(r['element'] for r in base)
        durations = collections.defaultdict(int)
        segments = consecutive_groups(base, lambda r: r['element'])
        for element, group in segments:
            durations[element] += group[-1]['ms'] - group[0]['ms']
        ranges = collections.defaultdict(lambda: [None, None])
        for row in base:
            lo, hi = ranges[row['element']]
            ranges[row['element']] = [row['ms'] if lo is None else min(lo, row['ms']),
                                      row['ms'] if hi is None else max(hi, row['ms'])]
        table = []
        for element, frames in sorted(counts.items()):
            name = ELEMENTS[element] if 0 <= element < len(ELEMENTS) else f'未知({element})'
            lo, hi = ranges[element]
            table.append([element, name, frames, fmt_pct(frames, len(base)),
                          fmt_s(durations[element]), f'{lo}–{hi}'])
        rep.add(md_table(['值', '名称', '帧数', '占比', '累计时长', 'ms 区间'], table), '')
        # 按元素汇总关键量的均值，便于直接对照调参
        stat_table = []
        for element, frames in sorted(counts.items()):
            group = [r for r in base if r['element'] == element]
            name = ELEMENTS[element] if 0 <= element < len(ELEMENTS) else f'未知({element})'
            stat_table.append([
                name, len(group),
                f'{statistics.fmean(abs(r["error"]) for r in group):.1f}',
                f'{statistics.fmean(r["speed_l"] for r in group):.1f}',
                f'{statistics.fmean(r["speed_r"] for r in group):.1f}',
                f'{statistics.fmean(r["servo_us"] for r in group):.0f}',
            ])
        rep.add('按元素汇总（均值，element 为该行最近一帧分类，仅用于趋势参考）：', '')
        rep.add(md_table(['element', '帧数', 'mean abs(error) px', 'mean speed_l',
                          'mean speed_r', 'mean servo_us'], stat_table), '')
        longest = sorted(segments, key=lambda item: item[1][-1]['ms'] - item[1][0]['ms'],
                         reverse=True)[:REPORT_TABLE_LIMIT]
        if longest:
            rows = []
            for element, group in longest:
                name = ELEMENTS[element] if 0 <= element < len(ELEMENTS) else f'未知({element})'
                rows.append([name, group[0]['ms'], group[-1]['ms'], len(group),
                             fmt_s(group[-1]['ms'] - group[0]['ms'])])
            rep.add(f'最长的 {len(rows)} 个连续元素段（共 {len(segments)} 段）：', '')
            rep.add(md_table(['element', '起始 ms', '结束 ms', '帧数', '跨度'], rows), '')
        if self.ring_rows or self.ring_raw or (self.summary.get('ring') or {}).get('samples'):
            self._write_ring()
        else:
            rep.add('> 本归档没有 type=4 环岛诊断包（summary.warnings 已提示），'
                    '无法区分环岛内部阶段；recorder_core.ELEMENTS 的 8–11（入环/出环候选）'
                    '在本固件中不会出现。', '')
        rep.add('')

    def _write_ring(self):
        rep = self.report
        rows = self.ring_rows or self.ring_raw
        if not rows:
            return
        stages = collections.Counter(r['stage'] for r in rows)
        reasons = collections.Counter(r['reason'] for r in rows if r['stage'] == 1)
        rep.add(f'环岛诊断包（type=4）：{len(rows)} 条；按阶段：'
                + '，'.join(f'{RING_STAGES[s] if 0 <= s < len(RING_STAGES) else s}={n}'
                            for s, n in sorted(stages.items())))
        if reasons:
            rep.add('P1 期间 reason 分布：' + '，'.join(
                f'{RING_REASONS.get(k, k)}={v}' for k, v in reasons.most_common()))
        p1 = [r for r in rows if r['stage'] == 1]
        if p1:
            rep.add(f'P1 最大 votes={max(r["votes"] for r in p1)}，'
                    f'both={max(r["both"] for r in p1)}，gap={max(r["gap"] for r in p1)}，'
                    f'turn={max(r["turn"] for r in p1)}，needed={p1[-1]["needed"]}')
        rep.add('')

    def _write_valid(self):
        rep = self.report
        rep.heading('## 4. 丢线（valid=0）')
        base = self.drive or self.phase_run
        if not base:
            rep.add('没有行驶采样。', '')
            return
        lost = [r for r in base if r['valid'] == 0]
        rep.add(f'- RUN 内 valid=0：**{len(lost)}/{len(base)} 帧**'
                f'（{fmt_pct(len(lost), len(base))}）。')
        groups = pred_runs(base, lambda r: r['valid'] == 0)
        if groups:
            rows = [[g[0]['ms'], g[-1]['ms'], len(g), fmt_s(g[-1]['ms'] - g[0]['ms'])]
                    for g in groups[:REPORT_TABLE_LIMIT]]
            rep.add('', f'丢线段（{len(groups)} 段，时长按采样跨度为下限）：', '')
            rep.add(md_table(['起始 ms', '结束 ms', '帧数', '跨度'], rows), '')
            if len(groups) > REPORT_TABLE_LIMIT:
                rep.add(f'…共 {len(groups)} 段。')
        if any(r['zebra'] for r in base):
            zebra = [r for r in base if r['zebra']]
            rep.add(f'- zebra=1 帧数：{len(zebra)}'
                    f'（其中 valid=0 的 {sum(1 for r in zebra if r["valid"] == 0)} 帧）。')
        reps = [r['confidence'] for r in base]
        rep.add(f'- confidence：mean {statistics.fmean(reps):.1f}，min {min(reps)}，'
                f'为 0 的帧 {sum(1 for v in reps if v == 0)}。')
        threshold = [r['threshold'] for r in base]
        rep.add(f'- threshold：min {min(threshold)}，max {max(threshold)}'
                '（自动大津阈值，受曝光/光照影响）。')
        rep.add('')

    def _write_error(self):
        rep = self.report
        rep.heading('## 5. 循迹偏差 error')
        base = self.drive or self.phase_run
        if not base:
            rep.add('没有行驶采样。', '')
            return
        errs = [r['error'] for r in base]
        rep.add(f'- 统计口径：{len(base)} 条行驶采样；error 为像素单位（前瞻行中心相对图像中心的偏差），'
                '且已被 `CAR_CENTER_FILTER=0.45` 一阶低通平滑（不是原始测量值）。')
        rep.add(f'- max {max(errs):+.2f} / min {min(errs):+.2f} / '
                f'|max| {max(abs(e) for e in errs):.2f} px / '
                f'mean {statistics.fmean(errs):+.2f} / std {statistics.pstdev(errs):.2f}。')
        for threshold in (20, 40, 60):
            groups = pred_runs(base, lambda r, t=threshold: abs(r['error']) > t)
            frames = sum(len(g) for g in groups)
            rep.add(f'- |error|>{threshold}：**{frames}/{len(base)} 帧'
                    f'（{fmt_pct(frames, len(base))}）**，{len(groups)} 段。')
            if groups and threshold <= 40:
                rows = [[g[0]['ms'], g[-1]['ms'], len(g),
                         fmt_s(g[-1]['ms'] - g[0]['ms']),
                         f'{max(abs(r["error"]) for r in g):.1f}']
                        for g in groups[:REPORT_TABLE_LIMIT]]
                rep.add('')
                rep.add(md_table(['起始 ms', '结束 ms', '帧数', '跨度', '峰值 abs(error)'],
                                 rows))
                if len(groups) > REPORT_TABLE_LIMIT:
                    rep.add(f'…共 {len(groups)} 段（仅列前 {REPORT_TABLE_LIMIT} 段）。')
                rep.add('')
        # 理论上未限幅的舵机需求
        center = self.param('CAR_SERVO_CENTER_US')
        if center is not None:
            sign = self.param('CAR_SERVO_SIGN', -1.0)
            kp = self.param('CAR_STEER_KP', 0.0)
            kd = self.param('CAR_STEER_KD', 0.0)
            lo = self.param('CAR_SERVO_MIN_US')
            hi = self.param('CAR_SERVO_MAX_US')
            if lo is not None and hi is not None:
                wanted = [center + sign * (kp * r['error'] + kd * r['derivative'])
                          for r in base]
                clip_lo = sum(1 for w in wanted if w < lo - 0.01)
                clip_hi = sum(1 for w in wanted if w > hi + 0.01)
                total = sum(1 for w in wanted if w < lo - 0.01 or w > hi + 0.01)
                rep.add(f'- 按 `center + sign*(KP*error + KD*derivative)` 还原的**未限幅**舵机需求：'
                        f'越下限 {clip_lo} 帧、越上限 {clip_hi} 帧（合计 {total}/{len(base)}，'
                        f'{fmt_pct(total, len(base))}）；实际输出 servo_us 已被限幅，见第 6 节。')
                rep.add('')

    def _write_actuators(self):
        rep = self.report
        base = self.drive or self.phase_run
        rep.heading('## 6. 执行机构（舵机 / 电机 / 编码器）')
        if not base:
            rep.add('没有行驶采样。', '')
            return
        sat = self._servo_saturation()
        servo = [r['servo_us'] for r in base]
        rep.add(f'### 6.1 舵机 servo_us（限幅 {sat["lo"]:g}–{sat["hi"]:g} us，'
                f'中心 {self.param("CAR_SERVO_CENTER_US", "?"):g} us）', '')
        rep.add(f'- RUN 内：min {min(servo):.1f} / max {max(servo):.1f} / '
                f'mean {statistics.fmean(servo):.1f} / '
                f'std {statistics.pstdev(servo) if len(servo) > 1 else 0:.2f} us。')
        rep.add(f'- **触到下限（{sat["lo"]:g} us）：{sat["sat_min"]} 帧；'
                f'触到上限（{sat["hi"]:g} us）：{sat["sat_max"]} 帧；'
                f'合计 {sat["sat_total"]}/{len(base)}'
                f'（{fmt_pct(sat["sat_total"], len(base))}）**。')
        rep.add('  - 说明：servo_us 在固件里已被 `limit()` 限幅并受 `CAR_STEER_SLEW_US` '
                '斜率限制，“等于端点”即打舵饱和；第 5 节的“未限幅需求”可区分'
                '“控制器想打更大但被限幅”与“确实已到端点”。')
        for label, groups in (('下限', sat['lo_groups']), ('上限', sat['hi_groups'])):
            if not groups:
                continue
            rows = [[g[0]['ms'], g[-1]['ms'], len(g), fmt_s(g[-1]['ms'] - g[0]['ms'])]
                    for g in groups[:REPORT_TABLE_LIMIT]]
            rep.add('', f'触{label}饱和段（前 {len(rows)}/{len(groups)} 段）：', '')
            rep.add(md_table(['起始 ms', '结束 ms', '帧数', '跨度'], rows), '')
        rep.add('')
        slew = self.param('CAR_STEER_SLEW_US')
        if slew:
            limited = 0
            pairs = 0
            for a, b in zip(base, base[1:]):
                dt_ms = b['ms'] - a['ms']
                if dt_ms <= 0:
                    continue
                pairs += 1
                if abs(b['servo_us'] - a['servo_us']) >= slew * dt_ms / 10.0 * 0.98:
                    limited += 1
            rep.add(f'- 斜率限幅：{limited}/{pairs} 个相邻采样区间的舵机变化达到 '
                    f'`CAR_STEER_SLEW_US={slew:g} us/10ms` 上限（连续满速打舵）。')
            rep.add('')
        # 电机
        fixed = self._fixed_pwm()
        pwm_l = [r['pwm_l'] for r in base]
        pwm_r = [r['pwm_r'] for r in base]
        unique_l = sorted({round(v, 3) for v in pwm_l})
        unique_r = sorted({round(v, 3) for v in pwm_r})
        rep.add('### 6.2 电机 PWM', '')
        rep.add(f'- pwm_l 取值：{unique_l[:5]}{" …" if len(unique_l) > 5 else ""}；'
                f'pwm_r 取值：{unique_r[:5]}{" …" if len(unique_r) > 5 else ""}'
                f'（固件单位 0..10000，`CAR_PWM_MAX={self.param("CAR_PWM_MAX", "?")}`）。')
        if fixed:
            expect = self.param('CAR_FIXED_MOTOR_PWM')
            constant = len(unique_l) == 1 and len(unique_r) == 1 and unique_l == unique_r
            same = (expect is not None and constant and abs(unique_l[0] - expect) < 0.5)
            rep.add(f'- **CAR_FIXED_PWM_TEST=1（固定 PWM）**：电机油门固定为 '
                    f'{f"{unique_l[0]:g}" if constant else "多值"}，'
                    '速度闭环 PID、目标速度、弯道降速均不影响实际输出'
                    '（速度类参数调参在本次跑车中不会有任何效果）。')
            self.report.check('固定 PWM 输出恒等于 CAR_FIXED_MOTOR_PWM', expect,
                              unique_l[0] if constant else unique_l,
                              ok=bool(same or (expect is None and constant)))
        else:
            rep.add('- CAR_FIXED_PWM_TEST=0：PWM 由速度闭环输出（受 CAR_PWM_MAX 限幅）。')
        rep.add('')
        # 编码器
        speed_l = [r['speed_l'] for r in base]
        speed_r = [r['speed_r'] for r in base]
        dist = base[-1]['distance'] - base[0]['distance']
        rep.add('### 6.3 编码器速度与里程', '')
        rep.add(f'- speed_l：mean {statistics.fmean(speed_l):.2f}，min {min(speed_l):.2f}，'
                f'max {max(speed_l):.2f}；speed_r：mean {statistics.fmean(speed_r):.2f}，'
                f'min {min(speed_r):.2f}，max {max(speed_r):.2f}'
                '（编码器计数 / 10 ms，未按轮径标定，不能当 m/s）。')
        rep.add(f'- RUN 段累计 distance：{dist} counts'
                '（car_distance 为左右轮计数绝对值均值的累加）。')
        nonzero = sum(1 for value in speed_l + speed_r if abs(value) >= 0.5)
        rep.add(f'- 速度非零采样：{nonzero}/{2 * len(base)}（{fmt_pct(nonzero, 2 * len(base))}）。')
        zero_both = sum(1 for a, b in zip(speed_l, speed_r) if a == 0 and b == 0)
        if zero_both:
            rep.add(f'- 左右都为 0 的帧：{zero_both}（{fmt_pct(zero_both, len(base))}）'
                    '——结合 PWM 判断是否打滑/堵转/未起步。')
        rep.add('')

    def _write_sampling(self):
        rep = self.report
        rep.heading('## 7. 采样与传输完整性')
        gaps = self._seq_gaps()
        total_missing = self._missing_total()
        rep.add(f'- sample_seq：共 {len(self.rows)} 条采样，跳号 {len(gaps)} 处、'
                f'合计 **{total_missing}** 条'
                f'（summary.missing_samples={self.summary.get("missing_samples", "—")}）。')
        if gaps:
            table = [[g['before']['sample_seq'], g['after']['sample_seq'], g['missing'],
                      f'{g["before"]["ms"]}→{g["after"]["ms"]}', g['dropped_delta']]
                     for g in gaps[:REPORT_TABLE_LIMIT]]
            rep.add('', md_table(['前 seq', '后 seq', '缺失条', 'ms 窗口', 'dropped 增量'], table), '')
        dropped = [r['dropped'] for r in self.rows]
        rep.add(f'- `dropped` 字段（车端累计丢样计数）：{dropped[0]} → {dropped[-1]}，'
                f'最终值 {dropped[-1]}'
                + (' = 跳号总数 ✓' if dropped[-1] == total_missing
                   else '，与跳号总数不一致，需人工核对'))
        intervals = [(a, b) for a, b in zip(self.rows, self.rows[1:])
                     if b['ms'] - a['ms'] > 100]
        diffs = [b['ms'] - a['ms'] for a, b in zip(self.rows, self.rows[1:])
                 if b['ms'] >= a['ms']]
        if diffs:
            rep.add(f'- 采样 ms 间隔：中位 {statistics.median(diffs):g} ms，最小 {min(diffs)}，'
                    f'最大 {max(diffs)}；>100 ms 的间隙 {len(intervals)} 处。')
            if intervals:
                table = [[a['ms'], b['ms'], b['ms'] - a['ms'],
                          f'{a["sample_seq"]}→{b["sample_seq"]}',
                          b['dropped'] - a['dropped']]
                         for a, b in intervals[:REPORT_TABLE_LIMIT]]
                rep.add('', md_table(['前 ms', '后 ms', '间隙 ms', 'seq 窗口',
                                      'dropped 增量'], table))
        rep.add('')
        rep.add('**缺口成因（协议层判读）：**')
        rep.add(f'- 车端 `run_log.c`：每条采样先 `sample_seq++`，再判断发送队列 '
                f'`QUEUE_SIZE={QUEUE_SIZE}` 是否已满；满则 `dropped++` 并丢弃该条。'
                '因此 **sample_seq 跳号条数 == dropped 计数增量**，'
                '缺失是“车端发送队列溢出丢弃”，不是无线误码。')
        rep.add('- 若 raw_protocol.bin 的 `crc_errors`、`packet_gaps` 均为 0：链路层没有丢包/校验错，'
                '丢失完全发生在设备入队前（发送侧被无线模块 RTS / 链路反压阻塞）。'
                '此类缺口不能当作“车没动”，也不能线性插值。')
        rep.add('')
        if self.raw_available:
            self._write_raw()
        else:
            rep.add('- 归档没有 raw_protocol.bin，无法做链路层交叉验证。')
            rep.add('')

    def _write_raw(self):
        rep = self.report
        stats = self.raw['stats']
        kinds = collections.Counter(p['kind'] for p in self.raw['packets'])
        rep.add('### 7.1 raw_protocol.bin 独立解析', '')
        rep.add(f'- 全文件：{len(self.raw["packets"])} 个 CRLG 包'
                f'（type1 样本 {kinds.get(1, 0)}，type2 图像分片 {kinds.get(2, 0)}，'
                f'type3 固件标识 {kinds.get(3, 0)}，type4 环岛诊断 {kinds.get(4, 0)}）；'
                f'CRC 错误 {stats["crc_errors"]}，包序号缺口 {stats["packet_gaps"]}，'
                f'丢弃字节 {stats["discarded_bytes"]}，结尾残包 {len(self.raw["leftover"])} 字节。')
        csv_seqs = {r['sample_seq'] for r in self.rows}
        raw_seqs = {s['sample_seq'] for s in self.samples_raw}
        extra = sorted(raw_seqs - csv_seqs)
        missing = sorted(csv_seqs - raw_seqs)
        rep.add(f'- raw 中可解出 {len(self.samples_raw)} 条样本；CSV {len(csv_seqs)} 条'
                f'（raw 多 {len(extra)} 条、少 {len(missing)} 条）。')
        if extra and len(extra) <= 6:
            rep.add(f'  - raw 多出的 seq：{extra}。记录器建档时会回填最近 2 秒的历史包，'
                    '这些样本早于 CSV 中 pre 行的回填窗口，属正常现象。')
        if missing:
            missing_rows = [r for r in self.rows if r['sample_seq'] in set(missing)]
            phases = collections.Counter(r['phase'] for r in missing_rows)
            rep.add(f'  - raw 缺少的 seq 按 phase 分布：{dict(phases)}。'
                    + ('全部是 pre 阶段样本（记录器 raw_history 上限 1000 包 / 2 秒，'
                       '图像包多时 2 秒窗口内会挤掉更早的 pre 包），属正常；'
                       '行驶段 raw 与 CSV 对齐。' if set(phases) <= {'pre'} else
                       '⚠ 非 pre 阶段样本缺失，说明 raw 文件没有完整记录接收流。'))
        by_seq = {s['sample_seq']: s for s in self.samples_raw}
        mismatch = 0
        for row in self.rows:
            raw = by_seq.get(row['sample_seq'])
            if raw is None:
                continue
            if any(raw[k] != row[k] for k in INT_FIELDS):
                mismatch += 1
        rep.add(f'- CSV 与 raw 逐条比对 14 个整型字段'
                f'（ms/run_id/sample_seq/frame_at/distance/dropped/mode/fault/element/valid/'
                f'threshold/confidence/zebra/fixed_pwm）：不一致 {mismatch} 条。')
        if self.window_stats is not None:
            ws = self.window_stats
            expected = self.summary.get('receiver_stats') or {}
            for key in ('packets', 'crc_errors', 'packet_gaps', 'discarded_bytes'):
                if key in expected:
                    self.report.check(
                        f'raw 接收窗口 {key} = summary.receiver_stats.{key}',
                        expected.get(key), ws.get(key), ok=expected.get(key) == ws.get(key))
            rep.add(f'- 从“记录器开始建档”的样本处切窗后重算接收统计：{ws} '
                    '（应与 summary.receiver_stats 一致，见第 9 节核对表）。')
        run_id = self.trigger['run_id'] if self.trigger else None
        complete = [i for i in self.images_raw['complete'] if i['run_id'] == run_id]
        index_ms = [i['ms'] for i in self.images]
        raw_ms = sorted(i['ms'] for i in complete)
        rep.add(f'- 图像分片重组：完整 {len(complete)} 张（run_id={run_id}）；'
                f'images/index.json {len(index_ms)} 张；'
                f'重组后仍未完成的在途图像 {self.images_raw["pending"]} 张、'
                f'淘汰 {self.images_raw["evicted"]} 张。')
        if raw_ms:
            self.report.check('raw 重组完整图像的 ms 集合 = images/index.json',
                              index_ms, raw_ms, ok=index_ms == raw_ms)
        if index_ms:
            gaps = [b - a for a, b in zip(sorted(index_ms), sorted(index_ms)[1:])]
            rep.add(f'- 完整图像时间间隔：最大 {max(gaps) if gaps else 0} ms，'
                    f'中位 {statistics.median(gaps) if gaps else 0:g} ms'
                    f'（固件配置 `CAR_RUN_LOG_IMAGE_MS`='
                    f'{self.param("CAR_RUN_LOG_IMAGE_MS", "?")} ms）。')
        if self.trigger is not None and self.trigger_packet_index is not None:
            post = self.raw['packets'][self.trigger_packet_index + 1:]
            window_bytes = sum(p['size'] for p in post)
            image_bytes = sum(p['size'] for p in post if p['kind'] == 2)
            sample_bytes = sum(p['size'] for p in post if p['kind'] == 1)
            span_s = (self.rows[-1]['ms'] - self.trigger['ms']) / 1000.0
            if span_s > 0:
                rate = window_bytes / span_s / 1024.0
                rep.add(f'- 流量估算：记录窗口内 {window_bytes} 字节 / {span_s:.2f} s'
                        f' ≈ **{rate:.1f} KB/s**（有效串口/无线吞吐）；'
                        f'其中图像 {image_bytes} 字节（{fmt_pct(image_bytes, window_bytes)}），'
                        f'样本 {sample_bytes} 字节（{fmt_pct(sample_bytes, window_bytes)}）。')
                rep.add('  - 图像流量占大头：单张 8.9 KB，配置 350 ms 一张时理论约 25 KB/s，'
                        '超过实测有效吞吐，所以样本流会被图像/反压挤掉——这与第 7 节的丢样突发一致。')
        if self.ring_raw:
            rep.add(f'- raw 中含 type=4 环岛诊断包 {len(self.ring_raw)} 条。')
        rep.add('')

    def _write_firmware(self):
        rep = self.report
        rep.heading('## 8. 固件与参数快照')
        if not self.has_profile:
            rep.add('归档没有 firmware_profile/，无法核对调参版本。', '')
            return
        build_id = self.profile.get('build_id') or self.summary.get('profile_id')
        rep.add(f'- profile.json build_id：`{build_id}`')
        rebuilt, reason = rebuild_build_id(self.archive / 'firmware_profile')
        if rebuilt:
            self.report.check('firmware_profile 快照重算 build_id 一致', build_id, rebuilt,
                              ok=build_id == rebuilt)
        else:
            rep.add(f'- ⚠ 无法重算 build_id：{reason}')
        profile_id = self.summary.get('profile_id')
        if profile_id and build_id:
            self.report.check('summary.profile_id = profile.json build_id', build_id,
                              profile_id, ok=build_id == profile_id)
        params = self._params()
        groups = [
            ('模式/电机', ['CAR_FIXED_PWM_TEST', 'CAR_FIXED_MOTOR_PWM', 'CAR_PWM_MAX',
                          'CAR_MOTOR_PWM_HZ', 'CAR_SPEED_DEFAULT', 'CAR_SPEED_MIN',
                          'CAR_SPEED_MAX', 'CAR_SPEED_TURN_FACTOR', 'CAR_SPEED_SPECIAL_FACTOR']),
            ('速度 PID（固定 PWM 时无效）', ['CAR_SPEED_KP_LEFT', 'CAR_SPEED_KI_LEFT',
                                      'CAR_SPEED_KP_RIGHT', 'CAR_SPEED_KI_RIGHT',
                                      'CAR_SPEED_IMAX', 'CAR_SPEED_RAMP']),
            ('舵机/转向', ['CAR_SERVO_CENTER_US', 'CAR_SERVO_MIN_US', 'CAR_SERVO_MAX_US',
                          'CAR_SERVO_SIGN', 'CAR_STEER_KP', 'CAR_STEER_KD',
                          'CAR_STEER_D_FILTER', 'CAR_STEER_SLEW_US']),
            ('视觉/循迹', ['CAR_CAMERA_EXPOSURE', 'CAR_THRESHOLD_MIN', 'CAR_THRESHOLD_MAX',
                          'CAR_MIN_CONTRAST', 'CAR_SCAN_TOP', 'CAR_SCAN_BOTTOM',
                          'CAR_LOOKAHEAD_ROW', 'CAR_LOOKAHEAD_HALF_WINDOW',
                          'CAR_MIN_VALID_ROWS', 'CAR_CENTER_FILTER']),
            ('元素状态机', ['CAR_ELEMENT_CONFIRM_FRAMES', 'CAR_CROSS_MAX_MS', 'CAR_RING_ENABLE',
                          'CAR_RING_MIN_MS', 'CAR_RING_MAX_MS', 'CAR_OBSTACLE_HOLD_MS',
                          'CAR_ZEBRA_TRANSITIONS', 'CAR_LAP_MIN_MS']),
            ('安全保护', ['CAR_LOST_LINE_MS', 'CAR_CAMERA_TIMEOUT_MS', 'CAR_STALL_PWM',
                          'CAR_STALL_MS', 'CAR_WRONG_DIRECTION_MS', 'CAR_START_DELAY_MS']),
            ('记录/链路', ['WIRELESS_UART_BUAD_RATE', 'CAR_RUN_LOG_ENABLE',
                          'CAR_RUN_LOG_IMAGE_MS', 'CAR_TELEMETRY_ENABLE']),
        ]
        for title, keys in groups:
            table = [[key, f'`{params[key]}`'] for key in keys if key in params]
            if not table:
                continue
            rep.add('', f'**{title}**', '')
            rep.add(md_table(['参数', '值'], table), '')
        rep.add('> 速度单位：编码器计数 / 10 ms，未按轮径标定，不能直接当 m/s；'
                '图像为 188x120 二值图，遥测里随包发送灰度 94x60 下采样。', '')

    def _recompute_summary(self):
        rows, runp = self.rows, self.phase_run
        intervals = [b['ms'] - a['ms'] for a, b in zip(runp, runp[1:]) if b['ms'] >= a['ms']]
        image_ms = sorted(i['ms'] for i in self.images)
        image_gaps = [b - a for a, b in zip(image_ms, image_ms[1:])]
        out = dict(
            samples=len(rows),
            run_samples=len(runp),
            complete_images=len(self.images),
            missing_samples=self._missing_total(),
            max_image_gap_ms=max(image_gaps, default=0),
            max_sample_gap_ms=max(intervals, default=0),
            max_abs_error=max((abs(r['error']) for r in runp), default=0),
            max_camera_age_ms=max((r['ms'] - r['frame_at'] for r in runp
                                   if r['ms'] >= r['frame_at']), default=0),
        )
        incomplete = bool(self.summary.get('incomplete') or
                          self.status.get('status') == 'incomplete')
        stats = self.window_stats or (self.summary.get('receiver_stats') or {})
        warnings = []
        if self.summary.get('incomplete'):
            warnings.append('未确认正常停车，记录不完整。')
        if self.summary.get('connected_mid_run'):
            warnings.append('接收器在行驶中连接，缺少起步数据。')
        if not self.has_profile:
            warnings.append('缺少匹配固件参数快照，不能可靠比较调参版本。')
        if not self.images:
            warnings.append('没有收到完整图像，无法分析视觉识别错误。')
        if out['missing_samples']:
            warnings.append(f'缺少 {out["missing_samples"]} 条车端采样；时间间隙不能当作正常运动。')
        if intervals and max(intervals) > 100:
            warnings.append('存在超过 100 ms 的遥测间隙。')
        if stats.get('crc_errors') or stats.get('packet_gaps'):
            warnings.append('无线传输存在校验错误或缺包，请结合数据缺口分析。')
        if any(r['fixed_pwm'] for r in runp):
            warnings.append('固定 PWM 模式开启：速度 PID 不控制实际油门。')
        if runp and all(r['speed_l'] == 0 and r['speed_r'] == 0 for r in runp):
            warnings.append('运行中编码器一直为零，请核实编码器及实车运动。')
        if image_gaps and max(image_gaps) > 1500:
            warnings.append('完整图像间隔超过 1.5 秒，部分视觉事件可能未被拍到。')
        if not (self.ring_rows or (self.summary.get('ring') or {}).get('samples')):
            warnings.append('没有收到环岛诊断包：固件可能不是带 type=4 的版本。')
        ring = self.summary.get('ring') or {}
        if ring.get('p1_samples') and ring.get('max_votes') == 0:
            warnings.append('P1 期间 votes 一直为 0：入环引导每帧失败，见 ring_diag.csv 的 reason 列。')
        out['basic_analysis_ready'] = bool(
            not incomplete and not self.summary.get('connected_mid_run')
            and len(runp) >= 25 and bool(self.images) and self.has_profile
            and not out['missing_samples'] and max(intervals, default=0) <= 100)
        out['warnings'] = warnings
        out['incomplete'] = incomplete
        return out

    def _write_summary_check(self):
        rep = self.report
        rep.heading('## 9. summary.json 核对')
        summary = self.summary
        if not summary:
            rep.add('归档没有 summary.json，跳过核对。', '')
            return
        recomputed = self._recompute_summary()
        for key in ('samples', 'run_samples', 'complete_images', 'missing_samples',
                    'max_image_gap_ms', 'max_sample_gap_ms', 'max_abs_error',
                    'max_camera_age_ms'):
            if key not in summary:
                continue
            expected, actual = summary[key], recomputed[key]
            if isinstance(expected, float) or isinstance(actual, float):
                self.report.check_close(f'summary.{key}', expected, actual, tol=1e-6)
            else:
                self.report.check(f'summary.{key}', expected, actual)
        if 'basic_analysis_ready' in summary:
            self.report.check('summary.basic_analysis_ready',
                              summary['basic_analysis_ready'],
                              recomputed['basic_analysis_ready'])
        if self.run_json:
            for key in ('schema', 'run_id', 'profile_id', 'started_ms', 'started_host',
                        'connected_mid_run'):
                if key in summary and key in self.run_json:
                    self.report.check(f'summary.{key} = run.json.{key}',
                                      self.run_json[key], summary[key])
        if self.status:
            self.report.check('summary.stop_reason = status.reason',
                              self.status.get('reason'), summary.get('stop_reason'))
            if self.status.get('status') == 'finished':
                self.report.check('summary.incomplete=false（status=finished）', False,
                                  bool(summary.get('incomplete')))
        if self.window_stats is not None and summary.get('receiver_stats'):
            for key in ('crc_errors', 'discarded_bytes', 'packet_gaps', 'packets'):
                expected = (summary.get('receiver_stats') or {}).get(key)
                self.report.check(f'summary.receiver_stats.{key}', expected,
                                  self.window_stats.get(key))
        expected_warnings = summary.get('warnings') or []
        missing = [w for w in expected_warnings if w not in recomputed['warnings']]
        extra = [w for w in recomputed['warnings'] if w not in expected_warnings]
        self.report.check('summary.warnings 集合（文案级比较）', len(expected_warnings),
                          f'{len(expected_warnings) - len(missing)} 条一致',
                          ok=not missing and not extra)
        if missing:
            rep.add(f'- ⚠ summary 有但本工具没重算出的警告：{missing}')
        if extra:
            rep.add(f'- ⚠ 本工具重算多出的警告：{extra}')
        ok_count = sum(1 for c in self.report.checks if c['ok'])
        rep.add(md_table(['核对项', 'summary/记录器', '本工具重算', '结果'],
                         [[c['name'], c['expected'], c['actual'], '✓' if c['ok'] else '✗']
                          for c in self.report.checks]), '')
        rep.add(f'共 {len(self.report.checks)} 项核对，**{ok_count} 项一致**'
                + (f'，{len(self.report.checks) - ok_count} 项不一致（见上表 ✗）'
                   if ok_count != len(self.report.checks) else '。'))
        rep.add('')
        stats = summary.get('receiver_stats') or {}
        if 'incomplete_images' in stats:
            rep.add('> `summary.receiver_stats.incomplete_images='
                    f'{stats["incomplete_images"]}` 依赖记录器内部图像重组状态'
                    '（含建档前的在途图像），无法仅从 raw 文件精确重算，'
                    f'仅供参考；本工具从 raw 重组到完整图像 {len(self.images_raw["complete"])} 张。')
            rep.add('')

    def _write_limits(self):
        rep = self.report
        rep.heading('## 10. 已知限制与判读建议')
        rep.add('- 编码器单位是“计数/10 ms”，未按轮径/减速比标定，不能换算成 m/s；'
                'distance 是计数累加，也不是厘米。')
        rep.add('- `error` 是 `CAR_CENTER_FILTER=0.45` 一阶低通后的值，会掩盖单帧突变；'
                '`derivative` 是带 `CAR_STEER_D_FILTER` 滤波的误差变化率。')
        rep.add(f'- 采样标称 20 ms 一条，但受链路反压会成批到达并可能整段丢失（见第 7 节）；'
                '`host_time`（PC 接收时间）抖动可达秒级，时间轴一律以车端 `ms` 为准。')
        rep.add('- 图像实际约 1 Hz（配置 350 ms 但传输跟不上），不能覆盖两图之间的所有视觉事件；'
                '元素/丢线判读以 20 ms 遥测为主、图像为辅。')
        rep.add('- 归档只读：本工具不写归档目录；报告输出到 `work/跑车分析/`。'
                '归档内 SHA256.json 可校验原始文件未被改动。')
        rep.add('- 本固件无 type=4 环岛诊断包，环岛只能从 element 状态看“是否处于环岛状态”，'
                '看不到 P1 引导证据。')
        rep.add('- 如果 `CAR_FIXED_PWM_TEST=1`，速度目标/PID 参数调整不会反映到 PWM，'
                '此时所有速度类结论都无效。')
        rep.add('')

    def _write_console_facts(self):
        base = self.drive or self.phase_run
        facts = self.report.facts
        facts['archive'] = getattr(self, 'source_display', str(self.archive))
        facts['rows'] = len(self.rows)
        facts['run_frames'] = len(base)
        if self.drive:
            facts['run_ms'] = self.drive[-1]['ms'] - self.drive[0]['ms']
            facts['run_first_ms'] = self.drive[0]['ms']
            facts['run_last_ms'] = self.drive[-1]['ms']
        if base:
            facts['max_abs_error'] = max(abs(r['error']) for r in base)
            facts['over20'] = sum(1 for r in base if abs(r['error']) > 20)
            facts['over40'] = sum(1 for r in base if abs(r['error']) > 40)
            facts['lost'] = sum(1 for r in base if r['valid'] == 0)
            sat = self._servo_saturation()
            facts['sat_min'] = sat['sat_min']
            facts['sat_max'] = sat['sat_max']
            facts['sat_total'] = sat['sat_total']
        facts['missing'] = self._missing_total()
        facts['gaps'] = len(self._seq_gaps())
        facts['images'] = len(self.images)
        facts['fixed_pwm'] = self._fixed_pwm()
        facts['stop'] = self.summary.get('stop_reason') or self.status.get('reason') or '未知'
        facts['checks'] = self.report.checks
        facts['hash'] = self.hash_result
        if self.raw_available:
            facts['raw_packets'] = len(self.raw['packets'])
            facts['raw_crc'] = self.raw['stats']['crc_errors']
            facts['raw_gaps'] = self.raw['stats']['packet_gaps']
            facts['raw_samples'] = len(self.samples_raw)


def build_markdown(analysis):
    a = analysis
    a._group_rows()
    a._write_header()
    a._write_summary()
    a._write_issues()
    a._write_timeline()
    a._write_elements()
    a._write_valid()
    a._write_error()
    a._write_actuators()
    a._write_sampling()
    a._write_firmware()
    a._write_summary_check()
    a._write_limits()
    a._write_console_facts()
    return a.report.text()


# ---------------------------------------------------------------------------
# 输出
# ---------------------------------------------------------------------------
def console_summary(analysis):
    facts = analysis.report.facts
    checks = facts.get('checks') or []
    ok = sum(1 for c in checks if c['ok'])
    lines = [f'归档：{facts["archive"]}']
    run = ''
    if 'run_ms' in facts:
        run = (f' | RUN {fmt_s(facts["run_ms"])}'
               f'（ms {facts["run_first_ms"]}→{facts["run_last_ms"]}）')
    lines.append(f'采样 {facts["rows"]} 行（行驶 {facts["run_frames"]} 帧）{run}')
    lines.append(f'停车原因：{facts["stop"]}')
    if 'max_abs_error' in facts:
        lines.append(f'|error|max {facts["max_abs_error"]:.2f} px | '
                     f'>20px {facts["over20"]} 帧（{fmt_pct(facts["over20"], facts["run_frames"])}）| '
                     f'>40px {facts["over40"]} 帧（{fmt_pct(facts["over40"], facts["run_frames"])}）')
        lines.append(f'丢线 {facts["lost"]} 帧 | 舵机饱和 下限 {facts["sat_min"]} / '
                     f'上限 {facts["sat_max"]}（合计 {facts["sat_total"]} 帧，'
                     f'{fmt_pct(facts["sat_total"], facts["run_frames"])}）')
    lines.append(f'采样缺口 {facts["missing"]} 条（{facts["gaps"]} 处）| '
                 f'完整图像 {facts["images"]} 张 | 固定PWM {"开" if facts["fixed_pwm"] else "关"}')
    if 'raw_packets' in facts:
        lines.append(f'raw 独立解析：{facts["raw_packets"]} 包 | CRC 错误 {facts["raw_crc"]} | '
                     f'包序缺口 {facts["raw_gaps"]} | 样本 {facts["raw_samples"]} 条')
    if checks:
        bad = [c for c in checks if not c['ok']]
        lines.append(f'summary.json 核对：{ok}/{len(checks)} 项一致'
                     + (f'；不一致：{", ".join(c["name"] for c in bad)}' if bad else '。'))
    result = facts.get('hash')
    if result:
        if result['bad'] or result['missing']:
            lines.append(f'归档 SHA256 校验：异常（{len(result["bad"])} 个内容不符、'
                         f'{len(result["missing"])} 个缺失）')
        else:
            lines.append(f'归档 SHA256 校验：{result["total"]} 个文件全部一致（只读）。')
    return lines


def analyze_one(source_arg, out_dir):
    archive, temp, name = resolve_archive(source_arg)
    try:
        analysis = ArchiveAnalysis(archive, name)
        analysis.source_display = (str(Path(source_arg)) + f'（解压后目录：{name}）'
                                   if temp is not None else str(archive))
        analysis.load()
        markdown = build_markdown(analysis)
        out_dir.mkdir(parents=True, exist_ok=True)
        report_path = out_dir / f'{name}_分析.md'
        report_path.write_text(markdown, encoding='utf-8')
        return analysis, report_path
    finally:
        if temp is not None:
            shutil.rmtree(temp, ignore_errors=True)


def main(argv=None):
    if hasattr(sys.stdout, 'reconfigure'):
        try:
            sys.stdout.reconfigure(encoding='utf-8', errors='replace')
        except Exception:
            pass
    parser = argparse.ArgumentParser(
        description='CRLG-1 跑车记录分析器（输入归档目录或 .zip，输出 Markdown 报告）')
    parser.add_argument('archives', nargs='+', help='一个或多个归档目录 / .zip')
    parser.add_argument('--out', default=None,
                        help=f'报告输出目录（默认 {DEFAULT_OUT}）')
    args = parser.parse_args(argv)
    out_dir = Path(args.out) if args.out else DEFAULT_OUT
    failed = 0
    for source in args.archives:
        try:
            analysis, report_path = analyze_one(source, out_dir)
        except SystemExit as exc:
            print(f'[跳过] {source}: {exc}', file=sys.stderr)
            failed += 1
            continue
        except Exception as exc:                      # noqa: BLE001 - 单次失败不影响其它归档
            print(f'[错误] {source}: {exc!r}', file=sys.stderr)
            failed += 1
            continue
        for line in console_summary(analysis):
            print(line)
        print(f'报告：{report_path}')
        print('-' * 72)
    return 1 if failed else 0


if __name__ == '__main__':
    raise SystemExit(main())
