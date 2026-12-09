#!/usr/bin/env python
"""OSRR replication: play a TUM RGB-D sequence as the topics/TF that the
upstream skimap_live.launch expects (the sample tiago_lar.bag is no longer
downloadable). Publishes odom -> xtion_rgb_optical_frame from groundtruth.txt,
/xtion/rgb/image_raw (bgr8) and /xtion/depth/image_raw (16UC1, millimetres),
and listens to /skimap_live/live_map and live_map_2d to report the map size.
Usage: tum_player.py <tum_dir> [step=10] [max_frames=60] [rate_hz=2]"""
import sys, bisect, time
import rospy, tf, cv2, numpy as np
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from visualization_msgs.msg import Marker


def read_list(fn):
    out = []
    for l in open(fn):
        if l.startswith('#') or not l.strip():
            continue
        p = l.split()
        out.append((float(p[0]), p[1:]))
    return out


def nearest(lst, keys, t):
    i = bisect.bisect_left(keys, t)
    best = None
    for j in (i - 1, i):
        if 0 <= j < len(lst) and (best is None or abs(keys[j] - t) < abs(keys[best] - t)):
            best = j
    return lst[best] if best is not None and abs(keys[best] - t) < 0.02 else None


stats = {'map': 0, 'map2d': 0, 'msgs': 0}


def on_map(m):
    stats['map'] = len(m.points)
    stats['msgs'] += 1


def on_map2d(m):
    stats['map2d'] = len(m.points)


def main():
    d = sys.argv[1]
    step = int(sys.argv[2]) if len(sys.argv) > 2 else 10
    nmax = int(sys.argv[3]) if len(sys.argv) > 3 else 60
    hz = float(sys.argv[4]) if len(sys.argv) > 4 else 2.0
    rospy.init_node('tum_player')
    br = tf.TransformBroadcaster()
    bridge = CvBridge()
    prgb = rospy.Publisher('/xtion/rgb/image_raw', Image, queue_size=5)
    pdep = rospy.Publisher('/xtion/depth/image_raw', Image, queue_size=5)
    rospy.Subscriber('/skimap_live/live_map', Marker, on_map)
    rospy.Subscriber('/skimap_live/live_map_2d', Marker, on_map2d)
    depths = read_list(d + '/depth.txt')
    rgbs = read_list(d + '/rgb.txt'); rk = [x[0] for x in rgbs]
    gts = read_list(d + '/groundtruth.txt'); gk = [x[0] for x in gts]
    time.sleep(3.0)  # let skimap_live subscribe
    sent = 0
    rate = rospy.Rate(hz)
    for k in range(0, len(depths), step):
        if sent >= nmax or rospy.is_shutdown():
            break
        t, (dfile,) = depths[k]
        r = nearest(rgbs, rk, t); g = nearest(gts, gk, t)
        if r is None or g is None:
            continue
        tx, ty, tz, qx, qy, qz, qw = [float(v) for v in g[1]]
        dep = cv2.imread(d + '/' + dfile, -1)
        rgb = cv2.imread(d + '/' + r[1][0], 1)
        dep_mm = (dep.astype(np.float32) / 5.0).astype(np.uint16)  # 5000/m -> mm
        stamp = rospy.Time.now()
        for _ in range(3):  # TF must arrive before the synchronized images
            br.sendTransform((tx, ty, tz), (qx, qy, qz, qw), stamp,
                             'xtion_rgb_optical_frame', 'odom')
            rospy.sleep(0.03)
        mr = bridge.cv2_to_imgmsg(rgb, 'bgr8'); mr.header.stamp = stamp
        md = bridge.cv2_to_imgmsg(dep_mm, '16UC1'); md.header.stamp = stamp
        mr.header.frame_id = md.header.frame_id = 'xtion_rgb_optical_frame'
        prgb.publish(mr); pdep.publish(md)
        sent += 1
        rate.sleep()
    rospy.sleep(3.0)
    print('[player] frames sent: %d, map messages received: %d, '
          'last 3D map voxels: %d, last 2D map tiles: %d'
          % (sent, stats['msgs'], stats['map'], stats['map2d']))
    ok = sent > 0 and stats['msgs'] >= sent // 2 and stats['map'] > 1000
    print('[player] %s' % ('OK' if ok else 'FAIL'))
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
