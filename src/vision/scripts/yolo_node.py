#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import cv2
import numpy as np
import onnxruntime as ort
import threading
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError

class YoloDetector:
    def __init__(self):
        rospy.init_node('yolo_vision_node', anonymous=False)
        self.uav_id = rospy.get_param('~uav_id', 0)
        
        model_path = '/home/lu/catkin_ws/src/vision/models/best.onnx'
        rospy.loginfo(f"[UAV {self.uav_id}] 正在启动 ONNX Runtime 异步引擎: {model_path}")
        
        # 优化推理参数，防止 6 路并发占满 CPU
        sess_options = ort.SessionOptions()
        sess_options.intra_op_num_threads = 2
        self.session = ort.InferenceSession(model_path, sess_options, providers=['CPUExecutionProvider'])
        self.input_name = self.session.get_inputs()[0].name
        
        self.bridge = CvBridge()
        
        # 异步线程共享变量
        self.latest_boxes = []
        self.latest_confidences = []
        self.current_frame = None
        self.new_frame_event = threading.Event()
        
        # 【核心修复】：增加线程锁保护共享数据
        self.data_lock = threading.Lock()
        
        # 开启后台 AI 推理专属线程
        self.infer_thread = threading.Thread(target=self.inference_loop)
        self.infer_thread.daemon = True
        self.infer_thread.start()
        
        input_topic = f"/plane_{self.uav_id}/plane_{self.uav_id}/gimbal/camera/image_raw"
        output_topic = f"/plane_{self.uav_id}/yolo_result"
        
        # 核心修复：设置 queue_size=1 和 buff_size，抛弃堆积的旧画面，保证云台画面 0 延迟
        self.image_sub = rospy.Subscriber(input_topic, Image, self.image_callback, queue_size=1, buff_size=2**24)
        self.image_pub = rospy.Publisher(output_topic, Image, queue_size=1)
        
        rospy.loginfo(f"[UAV {self.uav_id}] 异步视觉节点已启动！视频流 30FPS 直通准备就绪。")

    def image_callback(self, data):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(data, "bgr8")
        except CvBridgeError as e:
            return

        # 1. 把最新画面喂给后台的 AI 线程
        self.current_frame = cv_image.copy()
        self.new_frame_event.set()

        # 【核心修复】：加锁安全读取数据，防止列表长度不匹配导致 IndexError
        with self.data_lock:
            safe_boxes = list(self.latest_boxes)
            safe_confidences = list(self.latest_confidences)

        # 2. 直接在当前最新帧上绘制已知的最新识别框（不等待 AI 算完，保证视频流丝滑连贯）
        draw_img = cv_image.copy()
        for i, box in enumerate(safe_boxes):
            if i >= len(safe_confidences):  # 二重保险，防止越界
                break
            x, y, w, h = box
            cv2.rectangle(draw_img, (x, y), (x + w, y + h), (0, 255, 0), 2)
            cv2.putText(draw_img, f"Target: {safe_confidences[i]:.2f}", (x, y - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

        # 3. 光速发布视频
        try:
            self.image_pub.publish(self.bridge.cv2_to_imgmsg(draw_img, "bgr8"))
        except CvBridgeError:
            pass

    def inference_loop(self):
        """后台独立计算线程，全速运行 YOLO 识别"""
        while not rospy.is_shutdown():
            self.new_frame_event.wait()
            self.new_frame_event.clear()
            
            if self.current_frame is None:
                continue
                
            frame = self.current_frame.copy()
            img_h, img_w = frame.shape[:2]
            
            img_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            img_resized = cv2.resize(img_rgb, (640, 640))
            img_normalized = img_resized.astype(np.float32) / 255.0
            
            img_chw = np.transpose(img_normalized, (2, 0, 1))
            input_tensor = np.expand_dims(img_chw, axis=0)

            preds = self.session.run(None, {self.input_name: input_tensor})[0]
            predictions = np.squeeze(preds)
            
            conf_threshold = 0.5
            boxes = []
            confidences = []
            
            for pred in predictions:
                if pred[4] > conf_threshold:
                    x_center, y_center, w, h = pred[0]*img_w/640, pred[1]*img_h/640, pred[2]*img_w/640, pred[3]*img_h/640
                    x1 = int(x_center - w / 2)
                    y1 = int(y_center - h / 2)
                    boxes.append([x1, y1, int(w), int(h)])
                    confidences.append(float(pred[4]))
            
            indices = cv2.dnn.NMSBoxes(boxes, confidences, conf_threshold, 0.4)
            
            new_boxes = []
            new_confs = []
            if len(indices) > 0:
                for i in indices.flatten():
                    new_boxes.append(boxes[i])
                    new_confs.append(confidences[i])
                    
            # 【核心修复】：加锁安全写入数据，确保坐标和置信度同进同出
            with self.data_lock:
                self.latest_boxes = new_boxes
                self.latest_confidences = new_confs

if __name__ == '__main__':
    try:
        detector = YoloDetector()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
