#!/usr/bin/env python
"""Drive the upstream robot_controller through its keyboard interface (FIFO on its stdin) and check that the
UR3 end effector follows the moving target with the sinusoidal-jerk OTG (Gazebo, MoveIt servo).

Keys (upstream Main.cpp manualRun): q/w/e select x/y/z translation; ESC[A = +0.5 mm, ESC[B = -0.5 mm per press.
Each key press moves the Gazebo 'targetCylinder' and robot_controller re-plans the OTG from the current
(moving) state -> exercises the 'arbitrary initial state' online re-planning of the paper.
"""
import sys, time, math, os
import rospy, tf2_ros
from gazebo_msgs.msg import ModelStates

FIFO = sys.argv[1]
TOL = 0.004   # m
VMAX = 0.03   # robot_controller max_linear_velocity [m/s] per axis

rospy.init_node('otg_sim_check', anonymous=True)
buf = tf2_ros.Buffer(); tf2_ros.TransformListener(buf)
fifo = open(FIFO, 'w', 0)
cyl = [None]
def ms_cb(m):
    if 'targetCylinder' in m.name:
        q = m.pose[m.name.index('targetCylinder')].position
        cyl[0] = [q.x, q.y, q.z]
rospy.Subscriber('/gazebo/model_states', ModelStates, ms_cb)

def ee():
    t = buf.lookup_transform('world', 'tool0', rospy.Time(0), rospy.Duration(2.0)).transform.translation
    return [t.x, t.y, t.z]

samples = []
def sample_for(sec, period=0.02):
    end = time.time() + sec
    while time.time() < end and not rospy.is_shutdown():
        try:
            samples.append((time.time(), ee()))
        except Exception:
            pass
        time.sleep(period)

def press(axis_key, n, sign, gap=0.01):
    fifo.write(axis_key)
    code = '\x1b[A' if sign > 0 else '\x1b[B'
    for _ in range(n):
        fifo.write(code); time.sleep(gap)
        samples.append((time.time(), ee()))

time.sleep(2.0)
p0 = ee()
c0 = list(cyl[0])
print('[sim] initial EE (tool0) position: %.4f %.4f %.4f, targetCylinder: %.4f %.4f %.4f' % tuple(p0 + c0)); sys.stdout.flush()
results = []
steps = [
    ('key q x80 up (+40 mm along cylinder x)', [('q', 80, +1)], 8.0),
    ('key e x60 down, then w x40 up while still moving (online re-target)', [('e', 60, -1), ('w', 40, +1)], 9.0),
    ('key q x50 down then e x50 up', [('q', 50, -1), ('e', 50, +1)], 8.0),
]
idx = {'q': 0, 'w': 1, 'e': 2}
for name, keys, settle in steps:
    t_start = time.time(); s0 = len(samples)
    for k, n, sgn in keys:
        press(k, n, sgn)
        sample_for(0.5)
    sample_for(settle)
    p = ee()
    # robot_controller tracks the Gazebo targetCylinder (moved by the keys in the cylinder's own frame):
    # compare EE displacement with the cylinder displacement in world
    expected = [p0[i] + cyl[0][i] - c0[i] for i in range(3)]
    err = math.sqrt(sum((a - b) ** 2 for a, b in zip(p, expected)))
    seg = samples[s0:]
    vmax = 0.0
    for (ta, pa), (tb, pb) in zip(seg[:-1], seg[1:]):
        if tb - ta > 1e-3:
            vmax = max(vmax, max(abs(b - a) for a, b in zip(pa, pb)) / (tb - ta))
    ok = err < TOL
    results.append(ok)
    print('[sim] step "%s": EE=(%.4f %.4f %.4f) target(EE0 + cylinder displacement)=(%.4f %.4f %.4f) error=%.1f mm peak axis speed=%.3f m/s -> %s'
          % (name, p[0], p[1], p[2], expected[0], expected[1], expected[2], err * 1000, vmax, 'OK' if ok else 'FAIL'))
    sys.stdout.flush()

moved = math.sqrt(sum((a - b) ** 2 for a, b in zip(ee(), p0)))
print('[sim] %d/%d target steps reached within %.0f mm (net EE displacement %.1f mm)' % (sum(results), len(results), TOL * 1000, moved * 1000))
print('[sim] RESULT: %s' % ('PASS' if all(results) else 'FAIL'))
sys.stdout.flush()
os._exit(0 if all(results) else 1)
