"""Extract actual ULog schemas. Retain timestamps, parameters and reset metadata."""
import argparse
import json
import math
from pathlib import Path

TOPICS = {
    'vehicle_attitude', 'vehicle_local_position', 'target_hold_status',
    'ir_camera_report', 'pos_control_health',
}


def clean(value):
    if hasattr(value, 'item'):
        value = value.item()
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, bytes):
        return value.decode('utf-8', errors='replace')
    return value


def convert(path):
    from pyulog import ULog
    u = ULog(str(path), message_name_filter_list=list(TOPICS))
    streams = {}
    for d in u.data_list:
        if d.name not in TOPICS or d.multi_id != 0:
            continue
        streams[d.name] = [dict(t=(int(d.data['timestamp'][i])-u.start_timestamp)/1e6,
            **{k: clean(v[i]) for k, v in d.data.items() if k != 'timestamp'})
            for i in range(len(d.data['timestamp']))]
        streams[d.name].sort(key=lambda row: row['t'])
    if not streams.get('vehicle_attitude') or not streams.get('vehicle_local_position'):
        raise ValueError('Log needs vehicle_attitude and vehicle_local_position (instance 0).')
    return dict(version=1, name=Path(path).name, duration=(u.last_timestamp-u.start_timestamp)/1e6,
        streams=streams, parameters={k: clean(v) for k,v in u.initial_parameters.items()},
        parameterChanges=[dict(t=(int(t)-u.start_timestamp)/1e6, name=k, value=clean(v))
            for t,k,v in u.changed_parameters],
        info={k: clean(v) for k,v in u.msg_info_dict.items()},
        warnings=['PX4 estimates, not independent ground truth.',
          'Only uORB instance 0 is imported. Attitude/position must refer to the same estimator.',
          'IR valid can include driver-held observations; capture freshness is not available.',
          'Source filename may describe a repaired or partial log; successful parsing is not proof of completeness.'],
        dropoutCount=len(u.dropouts))

if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('input', type=Path)
    p.add_argument('output', type=Path)
    args = p.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(convert(args.input), allow_nan=False, separators=(',', ':')))
