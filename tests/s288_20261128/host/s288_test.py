"""S288 single-wire bench tool: flash the test image, scan ids, read feedback and run a small position step.

Run with the stm32-autodebug python (has pyocd + pyelftools):
  <PYTHON> s288_test.py flash | status | scan | read [id] [seconds] | step [id]
All state lives in the firmware's s288_dbg block, read/written over SWD.
"""
import json
import math
import struct
import sys
import time
from datetime import datetime
from pathlib import Path

from elftools.elf.elffile import ELFFile
from pyocd.core.helpers import ConnectHelper
from pyocd.flash.file_programmer import FileProgrammer

HERE = Path(__file__).resolve().parent
BUILD = HERE.parent / 'MDK-ARM' / 's288'
AXF, HEX = BUILD / 's288.axf', BUILD / 's288.hex'

FIELDS = ('magic ctl_id ctl_mode ctl_timeout ctl_tor ctl_spd ctl_pos ctl_kp ctl_kd tx_count rx_ok crc_err no_reply '
          'rx_bytes last_rx_len reply_mask uart_err brr kernel_hz last_id fb_valid fb_id fb_mode fb_timeout fb_temp '
          'fb_sensor fb_vol fb_merror fb_mwarn fb_expos fb_tor fb_spd fb_pos').split()
FMT = '<IIIIfffffIIIIIIIIIIIIIIIiIfIIffff20s32sII'
NAMES = FIELDS + ['tx_packet', 'rx_raw', 'loops', 'echo_bytes']
SIZE = struct.calcsize(FMT)
OFF = {n: i * 4 for i, n in enumerate(FIELDS)}  # all leading fields are 4 bytes wide

# Safety limits for host-driven motion (the firmware clamps again).
STEP_KP, STEP_KD, STEP_DELTA = 1.0, 0.1, 0.2   # N.m/rad, N.m.s/rad, rad
MAX_TEMP_C = 70


def symbol_addr():
    with open(AXF, 'rb') as f:
        for sym in ELFFile(f).get_section_by_name('.symtab').iter_symbols():
            if sym.name == 's288_dbg':
                assert sym['st_size'] == SIZE, f"layout mismatch: ELF {sym['st_size']} vs host {SIZE}"
                return sym['st_value']
    raise SystemExit('s288_dbg not found in AXF')


class Bench:
    def __init__(self, target, addr):
        self.t, self.a = target, addr

    def snap(self):
        raw = bytes(self.t.read_memory_block8(self.a, SIZE))
        d = dict(zip(NAMES, struct.unpack(FMT, raw)))
        d['tx_packet'], d['rx_raw'] = d['tx_packet'].hex(), d['rx_raw'][:26].hex()
        return d

    def put(self, name, value):
        fmt = '<f' if isinstance(value, float) else '<I'
        self.t.write_memory_block8(self.a + OFF[name], list(struct.pack(fmt, value)))

    def settle(self, seconds=0.3):
        time.sleep(seconds)


def log_path(tag):
    return HERE / f'{tag}_{datetime.now():%H%M%S}.json'


def connect():
    return ConnectHelper.session_with_chosen_probe(target_override='stm32h743xx', connect_mode='attach',
                                                   options={'frequency': 4000000}, auto_open=True)


def cmd_flash():
    with ConnectHelper.session_with_chosen_probe(target_override='stm32h743xx', connect_mode='halt',
                                                 options={'frequency': 4000000}) as s:
        FileProgrammer(s).program(str(HEX), file_format='hex')
        # byte-for-byte verify against the AXF load segments
        t, checked = s.target, 0
        with open(AXF, 'rb') as f:
            for seg in ELFFile(f).iter_segments():
                base = seg['p_paddr']
                if seg['p_type'] != 'PT_LOAD' or not 0x08000000 <= base < 0x08200000:
                    continue
                data = seg.data()
                for off in range(0, len(data), 2048):
                    blk = data[off:off + 2048]
                    assert bytes(t.read_memory_block8(base + off, len(blk))) == blk, f'mismatch @0x{base + off:08X}'
                checked += len(data)
        t.reset()
        print(f'flashed and verified {checked} bytes; target running')


def with_bench(fn):
    with connect() as s:
        fn(Bench(s.target, symbol_addr()))


def cmd_status(b):
    d = b.snap()
    print(json.dumps(d, indent=1, default=str))


def cmd_scan(b, seconds=3.0):
    b.put('ctl_id', 0xFF)
    b.put('ctl_mode', 0)
    time.sleep(seconds)
    d = b.snap()
    ids = [i for i in range(15) if d['reply_mask'] >> i & 1]
    print('replying ids:', ids or 'NONE')
    print({k: d[k] for k in ('tx_count', 'rx_ok', 'crc_err', 'no_reply', 'echo_bytes', 'last_rx_len', 'rx_bytes',
                              'uart_err', 'brr', 'kernel_hz')})
    return d


def cmd_read(b, sid=0, seconds=3.0):
    b.put('ctl_mode', 0)
    b.put('ctl_id', sid)
    b.settle(0.3)
    a = b.snap()
    time.sleep(seconds)
    d = b.snap()
    n = d['tx_count'] - a['tx_count']
    ok = d['rx_ok'] - a['rx_ok']
    print(f'id={sid}: {ok}/{n} replies in {seconds}s, crc_err +{d["crc_err"] - a["crc_err"]}, uart_err=0x{d["uart_err"]:X}')
    print({k: d[k] for k in ('fb_id', 'fb_mode', 'fb_timeout', 'fb_temp', 'fb_sensor', 'fb_vol', 'fb_merror',
                              'fb_mwarn', 'fb_expos', 'fb_pos', 'fb_spd', 'fb_tor')})
    log_path('read').write_text(json.dumps(d, default=str, indent=1))


def cmd_step(b, sid=0):
    b.put('ctl_mode', 0)
    b.put('ctl_id', sid)
    b.settle(0.5)
    d0 = b.snap()
    assert d0['fb_valid'] and d0['fb_id'] == sid, 'no valid feedback from id %d, run scan/read first' % sid
    assert d0['fb_merror'] == 0, f'servo error 0x{d0["fb_merror"]:X}'
    base = d0['fb_pos']
    print(f'start: pos={base:.4f} rad, T={d0["fb_temp"]} C, V={d0["fb_vol"]:.1f}')
    trace = []
    try:
        b.put('ctl_pos', float(base))
        b.put('ctl_spd', 0.0)
        b.put('ctl_tor', 0.0)
        b.put('ctl_kp', STEP_KP)
        b.put('ctl_kd', STEP_KD)
        b.put('ctl_timeout', 1)
        b.put('ctl_mode', 1)
        for label, off in (('hold', 0.0), ('+step', STEP_DELTA), ('-step', -STEP_DELTA), ('return', 0.0)):
            b.put('ctl_pos', float(base + off))
            t_end = time.time() + 1.5
            while time.time() < t_end:
                time.sleep(0.1)
                d = b.snap()
                trace.append({'phase': label, 'target': base + off, 'pos': d['fb_pos'], 'spd': d['fb_spd'],
                              'tor': d['fb_tor'], 'temp': d['fb_temp'], 'merror': d['fb_merror']})
                if d['fb_merror'] or d['fb_temp'] > MAX_TEMP_C:
                    raise RuntimeError(f"abort: merror=0x{d['fb_merror']:X} temp={d['fb_temp']}")
            print(f'{label:7s} target {base + off:+.4f}  pos {d["fb_pos"]:+.4f}  err {d["fb_pos"] - (base + off):+.4f}'
                  f'  tor {d["fb_tor"]:+.3f}')
    finally:
        b.put('ctl_mode', 0)
        b.put('ctl_kp', 0.0)
        b.put('ctl_kd', 0.0)
        b.settle(0.3)
        end = b.snap()
        print(f'locked; final mode field={end["fb_mode"]} merror=0x{end["fb_merror"]:X}')
        log_path('step').write_text(json.dumps({'start': d0, 'end': end, 'trace': trace}, default=str, indent=1))


def _unwrap_rad(vals):
    out = [vals[0]]
    for v in vals[1:]:
        d = v - out[-1]
        while d > math.pi:
            d -= 2 * math.pi
        while d < -math.pi:
            d += 2 * math.pi
        out.append(out[-1] + d)
    return out


def cmd_range(b, sid=0, kp=4.0, kd=0.15, span_deg=180.0, rate_rad_s=2.0, hold_s=2.5):
    b.put('ctl_mode', 0)
    b.put('ctl_id', sid)
    b.settle(0.4)
    d0 = b.snap()
    assert d0['fb_valid'] and d0['fb_id'] == sid, 'no valid feedback from id %d' % sid
    assert d0['fb_merror'] == 0, f'servo error 0x{d0["fb_merror"]:X}'
    assert d0['fb_temp'] <= MAX_TEMP_C, f'temp too high: {d0["fb_temp"]} C'

    base = d0['fb_pos']
    half_rad = math.radians(span_deg / 2.0)
    full_rad = math.radians(span_deg)
    waypoints = [
        ('hold_0', 0.0, 2.0),
        (f'+{span_deg/2:.0f}deg', half_rad, hold_s),
        (f'+{span_deg:.0f}deg', full_rad, hold_s),
        ('ret_0_from_+', 0.0, hold_s),
        (f'-{span_deg/2:.0f}deg', -half_rad, hold_s),
        (f'-{span_deg:.0f}deg', -full_rad, hold_s),
        ('ret_0_from_-', 0.0, hold_s),
    ]
    print(f'range start: id={sid} kp={kp} kd={kd} span=±{span_deg:.0f}deg rate={rate_rad_s}rad/s '
          f'pos={base:.4f} expos={d0["fb_expos"]:.4f} T={d0["fb_temp"]}C V={d0["fb_vol"]:.1f}V')

    trace = []
    t_start = time.time()
    cur_cmd = base
    try:
        b.put('ctl_pos', float(base))
        b.put('ctl_spd', 0.0)
        b.put('ctl_tor', 0.0)
        b.put('ctl_kp', float(kp))
        b.put('ctl_kd', float(kd))
        b.put('ctl_timeout', 1)
        b.put('ctl_mode', 1)

        for label, off, h_sec in waypoints:
            tgt = base + off
            # Smooth linear ramp to target
            dist = tgt - cur_cmd
            if abs(dist) > 1e-4:
                ramp_s = abs(dist) / rate_rad_s
                t_r0 = time.time()
                while True:
                    el = time.time() - t_r0
                    frac = min(1.0, el / ramp_s)
                    cmd_p = cur_cmd + dist * frac
                    b.put('ctl_pos', float(cmd_p))
                    d = b.snap()
                    trace.append({'t': round(time.time() - t_start, 4), 'phase': label, 'stage': 'ramp',
                                  'cmd': cmd_p, 'target': tgt, 'pos': d['fb_pos'], 'expos': d['fb_expos'],
                                  'spd': d['fb_spd'], 'tor': d['fb_tor'], 'temp': d['fb_temp'],
                                  'sensor': d['fb_sensor'], 'vol': d['fb_vol'], 'merror': d['fb_merror']})
                    if d['fb_merror'] or d['fb_temp'] > MAX_TEMP_C:
                        raise RuntimeError(f"abort: merror=0x{d['fb_merror']:X} temp={d['fb_temp']}")
                    if frac >= 1.0:
                        break
                    time.sleep(0.025)
            cur_cmd = tgt
            b.put('ctl_pos', float(tgt))

            # Hold and sample at ~25 Hz
            t_h0 = time.time()
            while (time.time() - t_h0) < h_sec:
                time.sleep(0.04)
                d = b.snap()
                trace.append({'t': round(time.time() - t_start, 4), 'phase': label, 'stage': 'hold',
                              'cmd': tgt, 'target': tgt, 'pos': d['fb_pos'], 'expos': d['fb_expos'],
                              'spd': d['fb_spd'], 'tor': d['fb_tor'], 'temp': d['fb_temp'],
                              'sensor': d['fb_sensor'], 'vol': d['fb_vol'], 'merror': d['fb_merror']})
                if d['fb_merror'] or d['fb_temp'] > MAX_TEMP_C:
                    raise RuntimeError(f"abort: merror=0x{d['fb_merror']:X} temp={d['fb_temp']}")
    finally:
        b.put('ctl_mode', 0)
        b.put('ctl_kp', 0.0)
        b.put('ctl_kd', 0.0)
        b.settle(0.3)
        end = b.snap()

    # Compute per-phase stability summary using unwrapped expos and last 1.5s of each hold
    ex_unwrapped = _unwrap_rad([r['expos'] for r in trace]) if trace else []
    for r, exu in zip(trace, ex_unwrapped):
        r['expos_unwrapped'] = exu

    ex0 = trace[0]['expos_unwrapped'] if trace else 0.0
    summary = []
    print(f'{"phase":14s} {"tgt_deg":>8s} {"err_deg":>8s} {"p2p_deg":>8s} {"std_deg":>8s} '
          f'{"drift_d":>8s} {"ex_d_deg":>9s} {"ex_p2p":>7s} {"tor":>7s} {"T":>4s}')
    for label, off, h_sec in waypoints:
        pts = [r for r in trace if r['phase'] == label and r['stage'] == 'hold']
        if not pts:
            continue
        t_end_h = pts[-1]['t']
        ss = [r for r in pts if r['t'] >= t_end_h - min(1.5, h_sec * 0.7)]
        if len(ss) < 2:
            ss = pts
        pos_vals = [r['pos'] for r in ss]
        ex_vals = [r['expos_unwrapped'] for r in ss]
        tgt = ss[0]['target']
        mean_pos = sum(pos_vals) / len(pos_vals)
        err_deg = math.degrees(mean_pos - tgt)
        p2p_deg = math.degrees(max(pos_vals) - min(pos_vals))
        std_deg = math.degrees(math.sqrt(sum((x - mean_pos) ** 2 for x in pos_vals) / len(pos_vals)))
        drift_deg = math.degrees(pos_vals[-1] - pos_vals[0])
        ex_mean = sum(ex_vals) / len(ex_vals)
        ex_delta_deg = math.degrees(ex_mean - ex0)
        ex_p2p_deg = math.degrees(max(ex_vals) - min(ex_vals))
        tor_mean = sum(r['tor'] for r in ss) / len(ss)
        max_t = max(r['temp'] for r in pts)
        row = {'phase': label, 'target_deg': round(math.degrees(off), 2), 'err_deg': round(err_deg, 4),
               'p2p_deg': round(p2p_deg, 4), 'std_deg': round(std_deg, 4), 'drift_deg': round(drift_deg, 4),
               'ex_delta_deg': round(ex_delta_deg, 3), 'ex_p2p_deg': round(ex_p2p_deg, 4),
               'tor_mean': round(tor_mean, 4), 'max_temp': max_t, 'n_ss': len(ss)}
        summary.append(row)
        print(f'{label:14s} {row["target_deg"]:+8.1f} {err_deg:+8.3f} {p2p_deg:8.4f} {std_deg:8.4f} '
              f'{drift_deg:+8.4f} {ex_delta_deg:+9.2f} {ex_p2p_deg:7.3f} {tor_mean:+7.3f} {max_t:4d}')

    rx_d = end['rx_ok'] - d0['rx_ok']
    tx_d = end['tx_count'] - d0['tx_count']
    crc_d = end['crc_err'] - d0['crc_err']
    print(f'done: locked mode={end["fb_mode"]} merror=0x{end["fb_merror"]:X} T={end["fb_temp"]}C/{end["fb_sensor"]}C '
          f'V={end["fb_vol"]:.1f}V comm={rx_d}/{tx_d} crc+{crc_d} uart_err=0x{end["uart_err"]:X}')
    p = log_path(f'range_kp{kp:g}')
    p.write_text(json.dumps({'params': {'sid': sid, 'kp': kp, 'kd': kd, 'span_deg': span_deg,
                                        'rate_rad_s': rate_rad_s, 'hold_s': hold_s},
                             'start': d0, 'end': end, 'summary': summary, 'trace': trace},
                            default=str, indent=1))
    print('saved:', p)


def _wrap_diff(a, b):
    d = a - b
    while d > math.pi:
        d -= 2 * math.pi
    while d < -math.pi:
        d += 2 * math.pi
    return d


def cmd_camtest(b, sid=0, kp=8.0, kd=0.25):
    b.put('ctl_mode', 0)
    b.put('ctl_id', sid)
    b.settle(0.4)
    d0 = b.snap()
    assert d0['fb_valid'] and d0['fb_id'] == sid, 'no valid feedback from id %d' % sid
    assert d0['fb_merror'] == 0, f'servo error 0x{d0["fb_merror"]:X}'
    assert d0['fb_temp'] <= MAX_TEMP_C, f'temp too high: {d0["fb_temp"]} C'

    base_pos = d0['fb_pos']
    base_ex = d0['fb_expos']
    cur_cmd = base_pos
    t0 = time.time()
    trace = []

    def sample(test_name, label, tgt_pos):
        d = b.snap()
        rec = {'t': round(time.time() - t0, 4), 'test': test_name, 'phase': label,
               'cmd': cur_cmd, 'target': tgt_pos, 'pos': d['fb_pos'], 'expos': d['fb_expos'],
               'spd': d['fb_spd'], 'tor': d['fb_tor'], 'temp': d['fb_temp'],
               'sensor': d['fb_sensor'], 'vol': d['fb_vol'], 'merror': d['fb_merror']}
        trace.append(rec)
        if d['fb_merror'] or d['fb_temp'] > MAX_TEMP_C:
            raise RuntimeError(f"abort in {test_name}/{label}: merror=0x{d['fb_merror']:X} temp={d['fb_temp']}")
        return rec

    def scurve_to(test_name, label, tgt_pos, vmax=1.5):
        nonlocal cur_cmd
        start_p = cur_cmd
        dist = tgt_pos - start_p
        if abs(dist) < 1e-4:
            cur_cmd = tgt_pos
            b.put('ctl_pos', float(tgt_pos))
            return
        # Cosine S-curve: peak speed = (pi/2) * |dist| / T => T = (pi/2) * |dist| / vmax
        dur = max(0.15, (math.pi / 2.0) * abs(dist) / vmax)
        ts = time.time()
        while True:
            u = min(1.0, (time.time() - ts) / dur)
            s = 0.5 * (1.0 - math.cos(math.pi * u))
            cur_cmd = start_p + dist * s
            b.put('ctl_pos', float(cur_cmd))
            sample(test_name, label + '_move', tgt_pos)
            if u >= 1.0:
                break
            time.sleep(0.02)
        cur_cmd = tgt_pos
        b.put('ctl_pos', float(tgt_pos))

    def hold(test_name, label, tgt_pos, dur=1.2, dt=0.03):
        pts = []
        ts = time.time()
        while (time.time() - ts) < dur:
            time.sleep(dt)
            pts.append(sample(test_name, label, tgt_pos))
        return pts

    def stats(pts, ref_ex):
        n = len(pts)
        ps = [r['pos'] for r in pts]
        exs = [_wrap_diff(r['expos'], ref_ex) for r in pts]
        pm, em = sum(ps) / n, sum(exs) / n
        return {
            'pos_deg': math.degrees(pm - base_pos),
            'pos_p2p': math.degrees(max(ps) - min(ps)),
            'pos_std': math.degrees(math.sqrt(sum((x - pm) ** 2 for x in ps) / n)),
            'ex_err_deg': math.degrees(em),
            'ex_p2p': math.degrees(max(exs) - min(exs)),
            'ex_std': math.degrees(math.sqrt(sum((x - em) ** 2 for x in exs) / n)),
            'max_spd': max(abs(r['spd']) for r in pts),
            'max_tor': max(abs(r['tor']) for r in pts),
            'max_temp': max(r['temp'] for r in pts),
        }

    print(f'camtest start: id={sid} kp={kp} kd={kd} pos={base_pos:.4f} expos={base_ex:.4f} T={d0["fb_temp"]}C V={d0["fb_vol"]:.1f}V')
    results = {}
    try:
        b.put('ctl_pos', float(base_pos))
        b.put('ctl_spd', 0.0)
        b.put('ctl_tor', 0.0)
        b.put('ctl_kp', float(kp))
        b.put('ctl_kd', float(kd))
        b.put('ctl_timeout', 1)
        b.put('ctl_mode', 1)
        hold('init', 'base', base_pos, 0.5)

        # Test 1: S-curve direct +/-90deg round trip (establish baseline backlash & peak torque)
        q = math.pi / 2.0
        t1_lands = {}
        for name, tgt in (('from_0_to_+90', base_pos + q), ('ret_0_from_+90', base_pos),
                          ('from_0_to_-90', base_pos - q), ('ret_0_from_-90', base_pos)):
            scurve_to('T1_scurve', name, tgt, vmax=1.5)
            pts = hold('T1_scurve', name + '_hold', tgt, 1.2)
            t1_lands[name] = stats(pts[-20:], base_ex)
        t1_moves = [r for r in trace if r['test'] == 'T1_scurve']
        t1_peak_tor = max(abs(r['tor']) for r in t1_moves)
        t1_backlash = abs(t1_lands['ret_0_from_+90']['ex_err_deg'] - t1_lands['ret_0_from_-90']['ex_err_deg'])
        results['T1_scurve'] = {'peak_tor_Nm': round(t1_peak_tor, 4), 'bidir_ex_diff_deg': round(t1_backlash, 3),
                                'ret_from_pos': t1_lands['ret_0_from_+90'], 'ret_from_neg': t1_lands['ret_0_from_-90']}
        print(f'[T1 S-curve direct] peak_tor={t1_peak_tor:.3f}Nm  ret_0(+): ex={t1_lands["ret_0_from_+90"]["ex_err_deg"]:+.2f}deg '
              f'ret_0(-): ex={t1_lands["ret_0_from_-90"]["ex_err_deg"]:+.2f}deg  diff={t1_backlash:.2f}deg')

        # Test 2: Unidirectional anti-backlash approach (6 alternating +/-90deg -> -8deg -> slow + approach to 0deg)
        pre = math.radians(-8.0)
        t2_trials = []
        for idx, side in enumerate(('+90', '-90', '+90', '-90', '+90', '-90')):
            scurve_to('T2_unidir', f'go_{side}_{idx}', base_pos + (q if side == '+90' else -q), vmax=1.5)
            hold('T2_unidir', f'at_{side}_{idx}', base_pos + (q if side == '+90' else -q), 0.3)
            scurve_to('T2_unidir', f'pre_{idx}', base_pos + pre, vmax=1.5)
            hold('T2_unidir', f'pre_wait_{idx}', base_pos + pre, 0.15)
            scurve_to('T2_unidir', f'land_{idx}', base_pos, vmax=0.4)
            pts = hold('T2_unidir', f'hold_{idx}', base_pos, 0.9)
            st = stats(pts[-18:], base_ex)
            st['from'] = side
            t2_trials.append(st)
        ex_vals = [x['ex_err_deg'] for x in t2_trials]
        pos_vals = [x['pos_deg'] for x in t2_trials]
        t2_ex_span = max(ex_vals) - min(ex_vals)
        t2_pos_span = max(pos_vals) - min(pos_vals)
        results['T2_unidir'] = {'ex_repeat_span_deg': round(t2_ex_span, 3), 'pos_repeat_span_deg': round(t2_pos_span, 3),
                                'trials': t2_trials}
        print(f'[T2 Unidir approach x6] ex_errs={[round(v,2) for v in ex_vals]} -> span={t2_ex_span:.2f}deg '
              f'(pos_span={t2_pos_span:.3f}deg)')

        # Test 3: Output-encoder (fb_expos) outer-loop trim (4 alternating +/-90deg -> direct 0deg -> trim to target_ex)
        target_ex = base_ex + math.radians(sum(ex_vals) / len(ex_vals))  # align to the repeatable unidirectional reference
        t3_trials = []
        for idx, side in enumerate(('+90', '-90', '+90', '-90')):
            scurve_to('T3_extrim', f'go_{side}_{idx}', base_pos + (q if side == '+90' else -q), vmax=1.5)
            hold('T3_extrim', f'at_{side}_{idx}', base_pos + (q if side == '+90' else -q), 0.25)
            scurve_to('T3_extrim', f'direct_{idx}', base_pos, vmax=1.5)
            hold('T3_extrim', f'pretrim_{idx}', base_pos, 0.25)
            t_trim0 = time.time()
            steps_used = 0
            for k in range(18):
                # average 3 quick reads to filter 13-bit noise
                es = [_wrap_diff(b.snap()['fb_expos'], target_ex) for _ in range(3)]
                err = sum(es) / 3.0
                if abs(math.degrees(err)) <= 0.15:
                    break
                cur_cmd -= max(-0.04, min(0.04, 0.65 * err))
                b.put('ctl_pos', float(cur_cmd))
                steps_used += 1
                time.sleep(0.05)
                sample('T3_extrim', f'trim_{idx}', base_pos)
            trim_s = time.time() - t_trim0
            pts = hold('T3_extrim', f'hold_{idx}', base_pos, 0.9)
            st = stats(pts[-18:], target_ex)
            st['from'] = side
            st['trim_steps'] = steps_used
            st['trim_s'] = round(trim_s, 3)
            t3_trials.append(st)
        ex3 = [x['ex_err_deg'] for x in t3_trials]
        t3_span = max(ex3) - min(ex3)
        results['T3_extrim'] = {'ex_repeat_span_deg': round(t3_span, 3), 'trials': t3_trials}
        print(f'[T3 ExPos outer-trim x4] ex_errs={[round(v,2) for v in ex3]} -> span={t3_span:.2f}deg '
              f'steps={[x["trim_steps"] for x in t3_trials]} t={[x["trim_s"] for x in t3_trials]}s')

        # Test 4: 10-second continuous camera-exposure hold stability
        t4_pts = hold('T4_longhold', 'hold_10s', cur_cmd, dur=10.0, dt=0.025)
        st4 = stats(t4_pts, target_ex)
        st4['pos_drift_deg'] = round(math.degrees(t4_pts[-1]['pos'] - t4_pts[0]['pos']), 4)
        st4['ex_drift_deg'] = round(math.degrees(_wrap_diff(t4_pts[-1]['expos'], t4_pts[0]['expos'])), 4)
        st4['temp_start'] = t4_pts[0]['temp']
        st4['temp_end'] = t4_pts[-1]['temp']
        st4['sensor_end'] = t4_pts[-1]['sensor']
        st4['n_samples'] = len(t4_pts)
        results['T4_longhold'] = st4
        print(f'[T4 10s hold n={st4["n_samples"]}] pos_p2p={st4["pos_p2p"]:.4f}deg pos_drift={st4["pos_drift_deg"]:+.4f}deg '
              f'ex_p2p={st4["ex_p2p"]:.3f}deg ex_std={st4["ex_std"]:.3f}deg ex_drift={st4["ex_drift_deg"]:+.3f}deg '
              f'max_spd={st4["max_spd"]:.3f}rad/s T={st4["temp_start"]}->{st4["temp_end"]}C(wind {st4["sensor_end"]}C)')
    finally:
        b.put('ctl_mode', 0)
        b.put('ctl_kp', 0.0)
        b.put('ctl_kd', 0.0)
        b.settle(0.3)
        end = b.snap()

    rx_d, tx_d, crc_d = end['rx_ok'] - d0['rx_ok'], end['tx_count'] - d0['tx_count'], end['crc_err'] - d0['crc_err']
    print(f'done: locked mode={end["fb_mode"]} merror=0x{end["fb_merror"]:X} V={end["fb_vol"]:.1f}V '
          f'T={end["fb_temp"]}C/{end["fb_sensor"]}C comm={rx_d}/{tx_d} crc+{crc_d} uart_err=0x{end["uart_err"]:X}')
    p = log_path('camtest')
    p.write_text(json.dumps({'params': {'sid': sid, 'kp': kp, 'kd': kd}, 'start': d0, 'end': end,
                             'results': results, 'trace': trace}, default=str, indent=1))
    print('saved:', p)


def main():
    cmd = sys.argv[1] if len(sys.argv) > 1 else 'status'
    args = sys.argv[2:]
    if cmd == 'flash':
        return cmd_flash()
    table = {'status': cmd_status, 'scan': cmd_scan,
             'read': lambda b: cmd_read(b, *(int(args[0]),) if args else (), *(float(args[1]),) if len(args) > 1 else ()),
             'step': lambda b: cmd_step(b, int(args[0]) if args else 0),
             'range': lambda b: cmd_range(b, int(args[0]) if args else 0,
                                          float(args[1]) if len(args) > 1 else 4.0,
                                          float(args[2]) if len(args) > 2 else 0.15,
                                          float(args[3]) if len(args) > 3 else 180.0),
             'camtest': lambda b: cmd_camtest(b, int(args[0]) if args else 0,
                                              float(args[1]) if len(args) > 1 else 8.0,
                                              float(args[2]) if len(args) > 2 else 0.25)}
    with_bench(table[cmd])


if __name__ == '__main__':
    main()
