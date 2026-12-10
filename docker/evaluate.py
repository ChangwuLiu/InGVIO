#!/usr/bin/env python3
"""Record InGVIO outputs and compare them with the RTK ground truth (both in the GVIO 'world' frame).

Subscribes /ingvio_estimator/pose_w (filter), pose_gt (RTK, transformed by the GNSS-VIO aligner),
pose_spp (single point positioning). On shutdown writes CSVs to $OUT_DIR and prints a summary.
"""
import os, sys, json, math
import numpy as np
import rospy
from nav_msgs.msg import Odometry

OUT = os.environ.get("OUT_DIR", "/tmp/ingvio_out")
os.makedirs(OUT, exist_ok=True)
data = {"w": [], "gt": [], "spp": []}

def cb(key):
    def f(m):
        p, v = m.pose.pose.position, m.twist.twist.linear
        data[key].append((m.header.stamp.to_sec(), p.x, p.y, p.z, v.x, v.y, v.z))
    return f

def interp(src, t):
    src = np.asarray(src)
    return np.stack([np.interp(t, src[:, 0], src[:, i]) for i in (1, 2, 3)], axis=1)

def summary():
    res = {k: len(v) for k, v in data.items()}
    for k, v in data.items():
        if v:
            np.savetxt(os.path.join(OUT, "pose_%s.csv" % k), np.asarray(v), delimiter=",",
                       header="t,x,y,z,vx,vy,vz", comments="", fmt="%.6f")
    w = np.asarray(data["w"]); gt = np.asarray(data["gt"])
    if len(w):
        res["duration_s"] = float(w[-1, 0] - w[0, 0])
        res["path_length_m"] = float(np.sum(np.linalg.norm(np.diff(w[:, 1:4], axis=0), axis=1)))
        res["final_pos"] = [round(float(x), 3) for x in w[-1, 1:4]]
        res["nan"] = int(np.isnan(w).sum())
    if len(w) > 1 and len(gt) > 1:
        g = gt[(gt[:, 0] >= w[0, 0]) & (gt[:, 0] <= w[-1, 0])]
        if len(g) > 1:
            e = np.linalg.norm(interp(w, g[:, 0]) - g[:, 1:4], axis=1)
            eh = np.linalg.norm(interp(w, g[:, 0])[:, :2] - g[:, 1:3], axis=1)
            res.update(gt_matched=int(len(g)), gt_span_s=float(g[-1, 0] - g[0, 0]),
                       gt_path_m=float(np.sum(np.linalg.norm(np.diff(g[:, 1:4], axis=0), axis=1))),
                       ate_rmse_m=float(np.sqrt(np.mean(e ** 2))), ate_max_m=float(e.max()),
                       horiz_rmse_m=float(np.sqrt(np.mean(eh ** 2))), final_err_m=float(e[-1]))
            sp = np.asarray(data["spp"])
            if len(sp) > 1:
                s = sp[(sp[:, 0] >= g[0, 0]) & (sp[:, 0] <= g[-1, 0])]
                if len(s) > 1:
                    es = np.linalg.norm(s[:, 1:4] - interp(gt, s[:, 0]), axis=1)
                    res["spp_rmse_m"] = float(np.sqrt(np.mean(es ** 2)))
    with open(os.path.join(OUT, "summary.json"), "w") as f:
        json.dump(res, f, indent=1)
    print("[eval] " + json.dumps(res), flush=True)

if __name__ == "__main__":
    rospy.init_node("ingvio_eval", disable_signals=False)
    for k, topic in (("w", "pose_w"), ("gt", "pose_gt"), ("spp", "pose_spp")):
        rospy.Subscriber("/ingvio_estimator/" + topic, Odometry, cb(k), queue_size=1000)
    rospy.on_shutdown(summary)
    rospy.spin()
