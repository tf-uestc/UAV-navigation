"""Gazebo-only, read-only ROS camera recorder. Sample at up to 5 frames/s."""
import csv
from pathlib import Path
import signal
import sys
import threading
import time

import cv2
from cv_bridge import CvBridge
import rospy
from sensor_msgs.msg import Image


def record(folder):
    rospy.init_node("adaptive_camera", anonymous=True, disable_signals=True)
    if not rospy.get_param("/use_sim_time", False):
        raise RuntimeError("simulation required")
    stop = threading.Event()
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda *_: stop.set())
    pipe = ("appsrc ! videoconvert ! video/x-raw,format=I420 ! "
            "x264enc bitrate=900 speed-preset=ultrafast tune=zerolatency ! "
            "video/x-h264,profile=baseline ! mp4mux ! filesink location=" + str(folder / "camera.mp4"))
    writer = cv2.VideoWriter(pipe, cv2.CAP_GSTREAMER, 0, 5.0, (640, 480))
    if not writer.isOpened():
        raise RuntimeError("GStreamer x264 unavailable")
    bridge, latest = CvBridge(), [None]
    sub = rospy.Subscriber("/iris_depth_camera/camera/rgb/image_raw", Image,
                           lambda im: latest.__setitem__(0, im), queue_size=1, buff_size=2**22)
    try:
        with (folder / "camera.csv").open("w", newline="") as f:
            data = csv.writer(f)
            data.writerow(["frame", "sim_s", "epoch_s"])
            seq, last = 0, None
            while not rospy.is_shutdown() and not stop.wait(.04):
                msg = latest[0]
                if msg is None or msg is last:
                    continue
                frame = bridge.imgmsg_to_cv2(msg, "bgr8")
                writer.write(cv2.resize(frame, (640, 480)))
                data.writerow([seq, msg.header.stamp.to_sec(), time.time()])
                last, seq = msg, seq + 1
                stop.wait(.15)
    finally:
        sub.unregister()
        writer.release()


if __name__ == "__main__":
    record(Path(sys.argv[1]).resolve())
