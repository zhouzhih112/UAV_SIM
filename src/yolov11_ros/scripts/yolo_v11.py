#!/usr/bin/env python3

import os
import threading

import cv2
import rospy
import torch
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import Image
from ultralytics import YOLO

from yolov11_ros_msgs.msg import BoundingBox, BoundingBoxes


class YoloV11Node:
    def __init__(self):
        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.busy = False

        self.use_gpu = bool(rospy.get_param("~use_gpu", True))
        self.weight_path = os.path.expanduser(
            rospy.get_param("~weight_path", "yolo11n.pt")
        )
        self.image_topic = rospy.get_param(
            "~image_topic", "/typhoon_h480_0/cgo3_camera/image_raw"
        )
        self.pub_topic = rospy.get_param(
            "~pub_topic", "/yolov11/BoundingBoxes"
        )
        self.visualization_topic = rospy.get_param(
            "~visualization_topic", "/yolov11/detection_image"
        )
        self.camera_frame = rospy.get_param(
            "~camera_frame", "cgo3_camera_optical_frame"
        )
        self.visualize = bool(rospy.get_param("~visualize", True))
        self.enable_tracking = bool(rospy.get_param("~enable_tracking", True))
        self.tracker = rospy.get_param("~tracker", "bytetrack.yaml")
        self.conf = float(rospy.get_param("~conf", 0.3))
        self.iou = float(rospy.get_param("~iou", 0.5))
        self.image_size = int(rospy.get_param("~image_size", 640))

        if self.use_gpu and torch.cuda.is_available():
            self.device = "0"
            rospy.loginfo("YOLO11 inference device: CUDA (%s)", torch.cuda.get_device_name(0))
        else:
            self.device = "cpu"
            if self.use_gpu:
                rospy.logwarn("GPU requested but torch.cuda.is_available() is false; using CPU")
            else:
                rospy.loginfo("YOLO11 inference device: CPU")

        if not os.path.isfile(self.weight_path):
            raise rospy.ROSInitException(
                "YOLO11 weight file does not exist: {}".format(self.weight_path)
            )

        rospy.loginfo("Loading YOLO11 weights: %s", self.weight_path)
        self.model = YOLO(self.weight_path)

        self.boxes_pub = rospy.Publisher(
            self.pub_topic, BoundingBoxes, queue_size=1
        )
        self.image_pub = rospy.Publisher(
            self.visualization_topic, Image, queue_size=1
        )
        self.image_sub = rospy.Subscriber(
            self.image_topic,
            Image,
            self.image_callback,
            queue_size=1,
            buff_size=2 ** 24,
        )

        rospy.loginfo("YOLO11 subscribed image topic: %s", self.image_topic)
        rospy.loginfo("YOLO11 bounding boxes topic: %s", self.pub_topic)
        rospy.loginfo("YOLO11 visualization topic: %s", self.visualization_topic)

    def image_callback(self, image_msg):
        with self.lock:
            if self.busy:
                return
            self.busy = True

        try:
            frame = self.bridge.imgmsg_to_cv2(image_msg, desired_encoding="bgr8")

            inference_args = dict(
                source=frame,
                conf=self.conf,
                iou=self.iou,
                imgsz=self.image_size,
                device=self.device,
                verbose=False,
            )
            if self.enable_tracking:
                results = self.model.track(
                    persist=True, tracker=self.tracker, **inference_args
                )
            else:
                results = self.model.predict(**inference_args)

            result = results[0]
            boxes_msg = BoundingBoxes()
            boxes_msg.header.stamp = rospy.Time.now()
            boxes_msg.header.frame_id = self.camera_frame
            boxes_msg.image_header = image_msg.header

            boxes = result.boxes
            if boxes is not None and len(boxes) > 0:
                xyxy = boxes.xyxy.detach().cpu().numpy()
                confidences = boxes.conf.detach().cpu().numpy()
                class_ids = boxes.cls.detach().cpu().numpy().astype(int)
                track_ids = None
                if boxes.id is not None:
                    track_ids = boxes.id.detach().cpu().numpy().astype(int)

                for index, coords in enumerate(xyxy):
                    box_msg = BoundingBox()
                    box_msg.header = image_msg.header
                    box_msg.probability = float(confidences[index])
                    box_msg.xmin = int(coords[0])
                    box_msg.ymin = int(coords[1])
                    box_msg.xmax = int(coords[2])
                    box_msg.ymax = int(coords[3])
                    box_msg.id = int(class_ids[index])
                    box_msg.Class = str(result.names[int(class_ids[index])])
                    box_msg.track_id = int(track_ids[index]) if track_ids is not None else -1
                    boxes_msg.bounding_boxes.append(box_msg)

            self.boxes_pub.publish(boxes_msg)

            if self.visualize:
                annotated = result.plot()
                annotated_msg = self.bridge.cv2_to_imgmsg(annotated, encoding="bgr8")
                annotated_msg.header = image_msg.header
                self.image_pub.publish(annotated_msg)

        except CvBridgeError as exc:
            rospy.logerr_throttle(5.0, "cv_bridge conversion failed: %s", exc)
        except Exception as exc:
            rospy.logerr_throttle(5.0, "YOLO11 inference failed: %s", exc)
        finally:
            with self.lock:
                self.busy = False


def main():
    rospy.init_node("yolov11_ros", anonymous=False)
    try:
        YoloV11Node()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
    except Exception as exc:
        rospy.logfatal("Unable to start YOLO11 node: %s", exc)
        raise


if __name__ == "__main__":
    main()
