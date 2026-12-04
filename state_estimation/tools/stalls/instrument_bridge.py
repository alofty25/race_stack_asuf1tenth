# Temporarily add timing logs to the AutoDRIVE bridge (diagnosis only). Usage: _instrument_bridge.py on|off
import os, sys, shutil
p = os.path.expanduser('~/ws/src/race_stack/base_system/simulators/autodrive/autodrive_devkit/autodrive_devkit/autodrive_roboracer/autodrive_bridge.py')
bak = p + '.orig'
if sys.argv[1] == 'off':
    if os.path.exists(bak): shutil.move(bak, p); print('restored')
    sys.exit()
if not os.path.exists(bak): shutil.copy(p, bak)
s = open(bak).read()
s = s.replace("""@sio.on('Bridge')
def bridge(sid, data):
    # Global declarations
    global autodrive, autodrive_bridge, cv_bridge, publishers, transform_broadcaster
""", """import time as _t
_BT = {'rows': [], 'f': open('/tmp/bridge_timing.csv', 'w')}
def _bt_mark(row):
    _BT['rows'].append(row)
    if len(_BT['rows']) >= 50:
        _BT['f'].write(''.join(','.join(f'{v:.4f}' for v in r) + chr(10) for r in _BT['rows'])); _BT['f'].flush(); _BT['rows'] = []
@sio.on('Bridge')
def bridge(sid, data):
    _t0 = _t.monotonic()
    try:
        return _bridge(sid, data, _t0)
    finally:
        _bt_mark((_t0, _BT.get('t1', _t0) - _t0, _BT.get('t2', _t0) - _t0, _t.monotonic() - _t0))

def _bridge(sid, data, _t0):
    # Global declarations
    global autodrive, autodrive_bridge, cv_bridge, publishers, transform_broadcaster
""")
s = s.replace("""        # Actuator feedbacks
        publish_actuator_feedbacks(autodrive.throttle, autodrive.steering)""", """        _BT['t1'] = _t.monotonic()
        # Actuator feedbacks
        publish_actuator_feedbacks(autodrive.throttle, autodrive.steering)""")
s = s.replace("""        sio.emit('Bridge', data={""", """        _BT['t2'] = _t.monotonic()
        sio.emit('Bridge', data={""")
s = s.replace("""@sio.on('Bridge')
def bridge(sid, data):
    _t0 = _t.monotonic()""", """import rclpy.publisher as _rp
_orig_pub = _rp.Publisher.publish
_slow = open('/tmp/bridge_slow_pub.log', 'w')
def _timed_pub(self, msg):
    a = _t.monotonic(); _orig_pub(self, msg); d = _t.monotonic() - a
    if d > 0.02:
        _slow.write(f'{a:.3f} {d*1000:.0f} ms {self.topic_name} subs={self.get_subscription_count()}' + chr(10)); _slow.flush()
_rp.Publisher.publish = _timed_pub
import gc as _gc
_gcs = {}
def _gc_cb(phase, info):
    if phase == 'start': _gcs['t'] = _t.monotonic()
    else:
        d = _t.monotonic() - _gcs.get('t', _t.monotonic())
        if d > 0.01: _slow.write(f'{_gcs["t"]:.3f} {d*1000:.0f} ms GC gen{info["generation"]} collected={info["collected"]} objects={len(_gc.get_objects()) if info["generation"]==2 else -1}' + chr(10)); _slow.flush()
_gc.callbacks.append(_gc_cb)
@sio.on('Bridge')
def bridge(sid, data):
    _t0 = _t.monotonic()""")
assert s.count('_BT[') >= 4 and '_timed_pub' in s
open(p, 'w').write(s); print('instrumented')
