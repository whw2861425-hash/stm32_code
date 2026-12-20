"""Encoder-only steady speed and timed-pulse metrics; no device access."""
import math
import statistics

from pid_bench_metrics import PERIMETER_M, count_speed
LEVER_M=.2152  # Historical captures without geometry metadata.
CURRENT_ORDER = ['FL', 'RL', 'RR', 'FR']
CURRENT_LEVER_M = .1654


def wheel_targets(vx, vy, yaw):
    turn = CURRENT_LEVER_M * yaw
    return [v/(PERIMETER_M*1000/60) for v in
            (vx-vy-turn, vx+vy-turn, vx-vy+turn, vx+vy+turn)]


def _motion(values, yaw_sign, order, lever):
    a,b,c,d = values
    if order == CURRENT_ORDER:
        return (-a+b-c+d)/4, (-a-b+c+d)/(4*lever)
    return (a-b+c-d)/4, yaw_sign*(-a+b+c-d)/(4*lever)


def _geometry(capture):
    return dict(yaw_sign=capture.get('wheel_yaw_sign', 1),
                order=capture.get('wheel_order'), lever=capture.get('yaw_lever_m', LEVER_M))


def body_delta(first,last,yaw_sign=1, order=None, lever=LEVER_M):
    d=[b-a for a,b in zip(first['distance_m'],last['distance_m'])]
    left, yaw = _motion(d, yaw_sign, order, lever)
    return {'body_dx_m':sum(d)/4,'body_dy_m':left,
            'yaw_rad':yaw}


def intervals(rows, period=.1, yaw_sign=1, order=None, lever=LEVER_M):
    output=[]
    first=rows[0]
    for row in rows[1:]:
        dt=row['time_s']-first['time_s']
        if dt>=period-.001:
            rpm=[count_speed(first,row,ch) for ch in range(4)]
            scale=PERIMETER_M/60
            left, yaw = _motion(rpm, yaw_sign, order, lever)
            output.append({'time_s':row['time_s'],'wheel_rpm':rpm,
                'vx_mm_s':sum(rpm)*scale*250,
                'vy_mm_s':left*scale*1000,
                'yaw_rad_s':yaw*scale})
            first=row
    return output


def selected_rows(capture, phase):
    return [r for r in capture['samples'] if
            phase['first_frame_index']<=r['frame_index']<=phase['last_frame_index']]


def steady_metrics(capture):
    output=[]
    for p in capture['phases']:
        if 'expected_rpm' not in p:continue
        rows=selected_rows(capture,p)
        stable=[r for r in rows if r['time_s']>=rows[0]['time_s']+3]
        if len(stable)<400:raise ValueError('Need >=8s stable observation after excluding 3s startup')
        bins=intervals(stable,**_geometry(capture))
        means=[count_speed(stable[0],stable[-1],ch) for ch in range(4)]
        wheels=[]
        for ch in range(4):
            speeds=[b['wheel_rpm'][ch] for b in bins]
            wheels.append({'wheel':'ABCD'[ch],'target_rpm':p['expected_rpm'][ch],
                'mean_rpm':means[ch],'mean_error_rpm':means[ch]-p['expected_rpm'][ch],
                'count_100ms_std_rpm':statistics.pstdev(speeds),
                'count_100ms_min_rpm':min(speeds),'count_100ms_max_rpm':max(speeds)})
        mean_v=sum(means)*PERIMETER_M/60*250
        speeds=[b['vx_mm_s'] for b in bins]
        delta=p['encoder_motion_after_STOP']
        output.append({'label':p['label'],'target_mm_s':p['vx_mm_s'],
            'board_motion_observed_s':rows[-1]['time_s']-rows[0]['time_s'],
            'steady_window_s':stable[-1]['time_s']-stable[0]['time_s'],
            'steady_mean_encoder_mm_s':mean_v,'mean_error_mm_s':mean_v-p['vx_mm_s'],
            'body_100ms_std_mm_s':statistics.pstdev(speeds),
            'body_100ms_min_mm_s':min(speeds),'body_100ms_max_mm_s':max(speeds),
            'wheel_mean_spread_rpm':max(means)-min(means),'wheels':wheels,
            'total_encoder_dx_m':delta['body_dx_m'],'total_encoder_dy_mm':delta['body_dy_m']*1000,
            'total_encoder_yaw_deg':math.degrees(delta['yaw_rad']),
            'steady_pwm_peak_permille':max(abs(v) for r in stable for v in r['pwm']),
            'steady_pwm_cap_samples':sum(any(abs(v)>=300 for v in r['pwm']) for r in stable),
            'plot_bins':[{'elapsed_s':b['time_s']-rows[0]['time_s'],
                          'speed_magnitude_mm_s':math.copysign(1,p['vx_mm_s'])*b['vx_mm_s']}
                         for b in bins]})
    return output


def pulse_metrics(capture):
    records=[]
    for p in capture['phases']:
        if 'expected_rpm' not in p:continue
        sign=math.copysign(1,p['vx_mm_s'])
        stop=next(s for s in capture['phases'] if s['label']==p['label']+'_STOP')
        all_rows=[r for r in capture['samples'] if
                  p['first_frame_index']<=r['frame_index']<=stop['last_frame_index']]
        zero=next(r for r in all_rows if r['mode']==0 and not any(r['target']))
        final=all_rows[-1]
        coast=body_delta(zero,final,**_geometry(capture))
        active=[r for r in all_rows if r['frame_index']<zero['frame_index']]
        bins=intervals(active,**_geometry(capture))
        peak=max((sign*b['vx_mm_s'] for b in bins),default=0)
        travel=sign*p['encoder_motion_after_STOP']['body_dx_m']*1000
        nominal=abs(p['vx_mm_s'])*p['requested_seconds']
        records.append({'label':p['label'],'direction':'forward' if sign>0 else 'reverse',
            'requested_seconds':p['requested_seconds'],
            'observed_active_target_s':zero['time_s']-all_rows[0]['time_s'],
            'nominal_speed_times_time_mm':nominal,'encoder_progress_mm':travel,
            'encoder_shortfall_from_nominal_mm':nominal-travel,
            'encoder_sideways_mm':p['encoder_motion_after_STOP']['body_dy_m']*1000,
            'encoder_yaw_deg':math.degrees(p['encoder_motion_after_STOP']['yaw_rad']),
            'encoder_net_coast_after_zero_target_mm':sign*coast['body_dx_m']*1000,
            'peak_100ms_speed_mm_s':peak})
    groups=[]
    for seconds in sorted({r['requested_seconds'] for r in records}):
        for direction in ('forward','reverse'):
            runs=[r for r in records if r['requested_seconds']==seconds and r['direction']==direction]
            travel=[r['encoder_progress_mm'] for r in runs]
            if len(runs)<3:raise ValueError('At least three repeats required for repeatability')
            groups.append({'seconds':seconds,'direction':direction,'repeats':len(runs),
                'nominal_mm':runs[0]['nominal_speed_times_time_mm'],
                'mean_encoder_progress_mm':statistics.mean(travel),
                'sample_std_encoder_progress_mm':statistics.stdev(travel),
                'min_encoder_progress_mm':min(travel),'max_encoder_progress_mm':max(travel),
                'range_encoder_progress_mm':max(travel)-min(travel),
                'mean_encoder_shortfall_mm':runs[0]['nominal_speed_times_time_mm']-statistics.mean(travel),
                'max_abs_encoder_sideways_mm':max(abs(r['encoder_sideways_mm']) for r in runs),
                'max_abs_encoder_yaw_deg':max(abs(r['encoder_yaw_deg']) for r in runs),
                'min_active_target_s':min(r['observed_active_target_s'] for r in runs),
                'max_active_target_s':max(r['observed_active_target_s'] for r in runs),
                'mean_net_encoder_coast_mm':statistics.mean(r['encoder_net_coast_after_zero_target_mm'] for r in runs)})
    return {'runs':records,'groups':groups,
            'scope':'Encoder repeatability and timed-command travel deficit; no external position accuracy truth'}
