"""
This script is used to sync both recordings (rosbag of lidar, insta360) based on the defined constant VIDEO_DELAY

!!!
    source /opt/ros/jazzy/setup.bash
    source ~/ws_livox/install/setup.bash
    source ~/fastlio_ws/install/setup.bash
"""

# --------------------------------------------------
# IMPORTS
# --------------------------------------------------

import os
import shutil
import cv2
import yaml
import rclpy
from rclpy.serialization import serialize_message
from sensor_msgs.msg import CompressedImage
import rosbag2_py

# --------------------------------------------------
# CONFIGURATION
# --------------------------------------------------

# Lidar Recording as ROS2bag
INPUT_BAG_DIR = "/home/jakoblesny/Documents/Bachelorarbeit/outdoar/ar-visualization-pipeline/1_Camera_Pointcloud_Alignment/Mid360_SIM/mid360_bag"

# Insta360 Recording as mp4 (panoramic video, 30fps, 5.7K)
VIDEO_PATH = "/home/jakoblesny/Documents/Bachelorarbeit/outdoar/ar-visualization-pipeline/1_Camera_Pointcloud_Alignment/Insta360_SIM/INPUT/VID_20250919_211039_00_015.mp4"

# Merged Output as ROS2bag
OUTPUT_BAG_DIR = "/home/jakoblesny/Documents/Bachelorarbeit/outdoar/ar-visualization-pipeline/1_Camera_Pointcloud_Alignment/Insta360_SIM/OUTPUT/synced_lidar_with_video_bag"

VIDEO_TOPIC = "/video/image/compressed"
FRAME_ID = "camera" 

BAG_PLAY_OFFSET = 5.0  # unit is seconds
VIDEO_DELAY = 1.85     # unit is seconds

JPEG_QUALITY = 20 # [0, 100] je höher, desto bessere Qualität und größere Datei
FALLBACK_FPS = 30.0

# --------------------------------------------------
# HELPER METHODS
# --------------------------------------------------

def load_metadata(bag_dir):
    with open(os.path.join(bag_dir, "metadata.yaml"), "r") as f:
        return yaml.safe_load(f)


def get_bag_info(meta):
    info = meta["rosbag2_bagfile_information"]

    storage_id = info["storage_identifier"]

    st = info["starting_time"]
    start_ns = int(st["nanoseconds_since_epoch"])

    return storage_id, start_ns


def open_video(path):
    cap = cv2.VideoCapture(path)
    if not cap.isOpened():
        raise RuntimeError("Video kann nicht geöffnet werden")

    fps = cap.get(cv2.CAP_PROP_FPS)

    frame_count = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    return cap, fps, frame_count


def make_msg(frame, ts_ns):
    ok, enc = cv2.imencode(
        ".jpg",
        frame,
        [int(cv2.IMWRITE_JPEG_QUALITY), JPEG_QUALITY]
    )
    if not ok:
        raise RuntimeError("Encoding fehlgeschlagen")

    msg = CompressedImage()
    msg.header.frame_id = FRAME_ID
    msg.header.stamp.sec = int(ts_ns // 1_000_000_000)
    msg.header.stamp.nanosec = int(ts_ns % 1_000_000_000)
    msg.format = "jpeg"
    msg.data = enc.tobytes()
    return msg

# --------------------------------------------------
# MAIN
# --------------------------------------------------

def main():

    # overwrite exitsting output bag
    if os.path.exists(OUTPUT_BAG_DIR):
        shutil.rmtree(OUTPUT_BAG_DIR)

    # load Lidar Recording as ROS2bag
    meta = load_metadata(INPUT_BAG_DIR)
    storage_id, bag_start_ns = get_bag_info(meta)

    # some debug output
    total_offset_sec = BAG_PLAY_OFFSET + VIDEO_DELAY
    print("--------------------------------------------------")
    print("Start merging video into ROS2 bag")
    print("--------------------------------------------------")
    print("Input bag:       ", INPUT_BAG_DIR)
    print("Video:           ", VIDEO_PATH)
    print("Output bag:      ", OUTPUT_BAG_DIR)
    print("Bag start [ns]:  ", bag_start_ns)
    print("Play offset [s]: ", BAG_PLAY_OFFSET)
    print("Video delay [s]: ", VIDEO_DELAY)
    print("Total offset [s]:", total_offset_sec)
    print()

    # create ROS2Bag reader (reads Lidar Recording as ROS2bag) and writer (for merged output)
    rclpy.init()

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=INPUT_BAG_DIR, storage_id=storage_id),
        rosbag2_py.ConverterOptions("", "")
    )

    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=OUTPUT_BAG_DIR, storage_id=storage_id),
        rosbag2_py.ConverterOptions("", "")
    )

    # create all topics in merged ros2bag that are in the Lidar Recording ROS2bag
    topics = reader.get_all_topics_and_types()
    topic_names = {t.name for t in topics}
    for t in topics:
        writer.create_topic(t)

    # add the topics for the video frames to the merged ros2bag
    writer.create_topic(
        rosbag2_py.TopicMetadata(
            id=0,
            name=VIDEO_TOPIC,
            type="sensor_msgs/msg/CompressedImage",
            serialization_format="cdr",
            offered_qos_profiles=[],
            type_description_hash=""
        )
    )

    # get metadata from video
    cap, fps, total_video_frames = open_video(VIDEO_PATH)

    # calculate first video timestamp
    next_ts = bag_start_ns + int((BAG_PLAY_OFFSET + VIDEO_DELAY) * 1e9)

    print("FPS:             ", fps)
    print("Video frames:    ", total_video_frames)
    print("First video ts:  ", next_ts)
    print("--------------------------------------------------")
    print()

    copied_msgs = 0
    written_frames = 0
    last_bag_ts = None
    frame_dt = int(1e9 / fps)

    def write_frame(ts):
        nonlocal written_frames

        ok, frame = cap.read()
        if not ok:
            return False

        msg = make_msg(frame, ts)
        writer.write(VIDEO_TOPIC, serialize_message(msg), ts)
        written_frames += 1

        return True


    # merge loop
    # first video frame has next_ts as timestamp
    # next frame has next_ts + frame_dt as timestamp and so on
    # SEQUENTIAL WRITTER
    while reader.has_next():
        topic, data, ts = reader.read_next()

        while next_ts <= ts:
            if not write_frame(next_ts):
                break
            next_ts += frame_dt

        writer.write(topic, data, ts)
        copied_msgs += 1

        if copied_msgs % 5000 == 0:
            print(
                f"[BAG] Messages copied: {copied_msgs} | "
                f"Videoframes written: {written_frames}"
            )

    # restliche frames, wont pass because in our run2 petzen 2026 02 28 always video shorter than bag, but just for completeness
    while write_frame(next_ts):
        next_ts += frame_dt

    cap.release()
    rclpy.shutdown()

    print()
    print("--------------------------------------------------")
    print("Finished")
    print("--------------------------------------------------")
    print("Output bag:                 ", OUTPUT_BAG_DIR)
    print("Copied bag messages:        ", copied_msgs)
    print("Written video frames:       ", written_frames)



if __name__ == "__main__":
    main()