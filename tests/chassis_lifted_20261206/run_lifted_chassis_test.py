"""Lifted-wheel closed-loop chassis test via motor_tuning_example SWD mailbox.

Keeps a single pyOCD session open to avoid mid-test SWD halt/resume timing faults.
Tests:
1. Clear prior SWD timing fault, disarm S288 to keep servo cool, confirm IDLE + zero PWM.
2. Single-wheel individual test: A_FR, B_FL, C_RL, D_RR each +30 RPM for 1.0 s (checks isolation & feedback).
3. Four-wheel body-velocity tests (1.2 s each):
   - Forward (+0.10 m/s) & Backward (-0.10 m/s)
   - Strafe Left (+0.10 m/s) & Strafe Right (-0.10 m/s)
   - Rotate CCW (+0.50 rad/s) & Rotate CW (-0.50 rad/s)
4. Always stop in finally and verify IDLE, zero PWM, zero faults.
"""
import json
import struct
import time
from datetime import datetime
from pathlib import Path

from elftools.elf.elffile import ELFFile
from pyocd.core.helpers import ConnectHelper

ROOT = Path(__file__).resolve().parents[2]
AXF = ROOT / 'MDK-ARM' / 'TB6612' / 'TB6612.axf'
OUT_DIR = Path(__file__).resolve().parent

MOTOR_FB_FMT = '<H2xiq18fhbb4x'
WHEEL_NAMES = ('A_FR', 'B_FL', 'C_RL', 'D_RR')


def load_syms():
    want = (
        'g_motor_feedback', 'g_motor_clear_request', 'g_motor_stop_request',
        'g_tuning_request_seq', 'g_tuning_ack_seq', 'g_tuning_channel',
        'g_tuning_state', 'g_tuning_result', 'g_tuning_rpm',
        'g_tuning_mode', 'g_tuning_vx_mps', 'g_tuning_vy_mps', 'g_tuning_yaw_rad_s',
        'g_d24a_voltage_filtered_mv', 'req_disarm', 'g_rtos_stats',
    )
    syms = {}
    with AXF.open('rb') as f:
        for sym in ELFFile(f).get_section_by_name('.symtab').iter_symbols():
            if sym.name in want:
                syms[sym.name] = (sym['st_value'], sym['st_size'])
    return syms


def write_f32(t, addr, val):
    t.write32(addr, struct.unpack('<I', struct.pack('<f', float(val)))[0])


def read_motor(t, syms):
    mraw = bytes(t.read_memory_block8(syms['g_motor_feedback'][0], syms['g_motor_feedback'][1]))
    wheels = []
    for i, name in enumerate(WHEEL_NAMES):
        v = struct.unpack_from(MOTOR_FB_FMT, mraw, i * 96)
        wheels.append({
            'wheel': name,
            'total_count': v[2],
            'target_rpm': round(v[3], 2),
            'ramp_rpm': round(v[4], 2),
            'raw_rpm': round(v[5], 2),
            'filtered_rpm': round(v[6], 2),
            'control_rpm': round(v[8], 2),
            'pwm_permille': v[21],
        })
    time_ms, faults, fault_ch = struct.unpack_from('<3I', mraw, 384)
    mode = mraw[396]
    return {
        'time_ms': time_ms,
        'mode': mode,
        'faults': faults,
        'fault_channels': fault_ch,
        'tim5_ccr': [t.read32(0x40000C34 + 4 * i) for i in range(4)],
        'voltage_v': round(t.read32(syms['g_d24a_voltage_filtered_mv'][0]) / 1000.0, 3),
        'tuning_state': t.read32(syms['g_tuning_state'][0]),
        'tuning_result': t.read8(syms['g_tuning_result'][0]),
        'wheels': wheels,
    }


def stop_and_settle(t, syms, wait_s=0.45):
    t.write32(syms['g_motor_stop_request'][0], 1)
    time.sleep(wait_s)
    return read_motor(t, syms)


def run_phase(t, syms, name, mode, *, channel=4, rpm=0.0, vx=0.0, vy=0.0, yaw=0.0, duration_s=1.1):
    before = read_motor(t, syms)
    seq = t.read32(syms['g_tuning_request_seq'][0]) + 1
    t.write32(syms['g_tuning_mode'][0], mode)
    if mode == 0:
        t.write32(syms['g_tuning_channel'][0], channel)
        write_f32(t, syms['g_tuning_rpm'][0], rpm)
    else:
        write_f32(t, syms['g_tuning_vx_mps'][0], vx)
        write_f32(t, syms['g_tuning_vy_mps'][0], vy)
        write_f32(t, syms['g_tuning_yaw_rad_s'][0], yaw)
    t.write32(syms['g_tuning_request_seq'][0], seq)

    # Sample steady-state near end of run
    samples = []
    t0 = time.monotonic()
    while time.monotonic() - t0 < duration_s:
        time.sleep(0.15)
        st = read_motor(t, syms)
        samples.append(st)
        if st['faults'] != 0:
            break

    steady = samples[-1] if samples else read_motor(t, syms)
    after = stop_and_settle(t, syms, wait_s=0.5)
    deltas = [after['wheels'][i]['total_count'] - before['wheels'][i]['total_count'] for i in range(4)]
    rpms = [steady['wheels'][i]['filtered_rpm'] for i in range(4)]
    tgts = [steady['wheels'][i]['target_rpm'] for i in range(4)]
    pwms = [steady['wheels'][i]['pwm_permille'] for i in range(4)]
    summary = {
        'name': name,
        'faults': steady['faults'] or after['faults'],
        'fault_channels': steady['fault_channels'] or after['fault_channels'],
        'tuning_state': steady['tuning_state'],
        'tuning_result': steady['tuning_result'],
        'voltage_v': steady['voltage_v'],
        'target_rpm': tgts,
        'steady_filtered_rpm': rpms,
        'steady_pwm_permille': pwms,
        'encoder_deltas': deltas,
        'stopped_mode': after['mode'],
        'stopped_tim5_ccr': after['tim5_ccr'],
    }
    print(f"{name:14s} | tgt={tgts} | rpm={rpms} | pwm={pwms} | dcnt={deltas} | fault={summary['faults']} | V={summary['voltage_v']}V")
    return summary


def main():
    syms = load_syms()
    results = []
    with ConnectHelper.session_with_chosen_probe(
        target_override='stm32h743xx', connect_mode='attach', options={'frequency': 4000000}
    ) as s:
        t = s.target
        uid = s.probe.unique_id
        try:
            # Disarm S288 so it stays cool; clear prior SWD timing fault
            t.write8(syms['req_disarm'][0], 1)
            t.write32(syms['g_motor_stop_request'][0], 1)
            time.sleep(0.15)
            t.write32(syms['g_motor_clear_request'][0], 1)
            time.sleep(0.25)
            init = read_motor(t, syms)
            print('INIT:', json.dumps({'mode': init['mode'], 'faults': init['faults'],
                                       'tim5_ccr': init['tim5_ccr'], 'voltage_v': init['voltage_v']}))
            if init['faults'] != 0:
                raise RuntimeError(f"Motor faults remained after clear: {init['faults']}")

            # 1. Individual wheels (+30 RPM each)
            for ch, wname in enumerate(WHEEL_NAMES):
                res = run_phase(t, syms, f'wheel_{wname}', mode=0, channel=ch, rpm=30.0, duration_s=1.0)
                results.append(res)
                if res['faults']:
                    break

            # 2. Four-wheel body-velocity closed-loop tests
            if not any(r['faults'] for r in results):
                body_cases = [
                    ('forward',      +0.10,  0.00,  0.00),
                    ('backward',     -0.10,  0.00,  0.00),
                    ('strafe_left',   0.00, +0.10,  0.00),
                    ('strafe_right',  0.00, -0.10,  0.00),
                    ('rotate_ccw',    0.00,  0.00, +0.50),
                    ('rotate_cw',     0.00,  0.00, -0.50),
                ]
                for cname, vx, vy, yaw in body_cases:
                    res = run_phase(t, syms, cname, mode=1, vx=vx, vy=vy, yaw=yaw, duration_s=1.2)
                    results.append(res)
                    if res['faults']:
                        break
        finally:
            final = stop_and_settle(t, syms, wait_s=0.5)
            rtos_vals = struct.unpack('<10I', bytes(t.read_memory_block8(syms['g_rtos_stats'][0], 40)))
            rtos = {
                'overruns': rtos_vals[2],
                'control_max_us': round(rtos_vals[4] / 400.0, 3),
                'latency_max_us': round(rtos_vals[5] / 400.0, 3),
            }
            print('FINAL:', json.dumps({'mode': final['mode'], 'faults': final['faults'],
                                        'tim5_ccr': final['tim5_ccr'],
                                        'rpms': [w['filtered_rpm'] for w in final['wheels']],
                                        'voltage_v': final['voltage_v'], 'rtos': rtos}))

    report = {
        'timestamp': datetime.now().isoformat(timespec='seconds'),
        'probe_uid': uid,
        'init': init,
        'phases': results,
        'final': final,
        'rtos': rtos,
    }
    out = OUT_DIR / f"lifted_chassis_{datetime.now().strftime('%H%M%S')}.json"
    out.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding='utf-8')
    print('SAVED:', out)


if __name__ == '__main__':
    main()
