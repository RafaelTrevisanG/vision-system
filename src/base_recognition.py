#!/usr/bin/env python3

import cv2
import numpy as np
import supervision as sv
from ultralytics import YOLO
from collections import Counter, defaultdict
import torch

import rclpy
from rclpy.node import Node

from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from hera_msgs.msg import BoundingBox, DetectionWithMask, DetectionArray, Point
from hera_msgs.srv import Detect

import os

class BaseRecognitionNode(Node):
    def __init__(self):
        super().__init__('base_recognition_node')

        self.current_image = None
        self.last_detections = None

        self.declare_parameter('model_path', os.path.join(os.path.expanduser('~'), 'hera_ws', 'src', 'hera_vision', 'models'))
        self.model_path = self.get_parameter('model_path').get_parameter_value().string_value

        self.current_model = None
        self.current_model_name = ""

        self.models = {
            "yolo": os.path.join(self.model_path, "yolo11n-seg.pt"),
            "groceries": os.path.join(self.model_path, "modelooo.pt"),
            "bag": os.path.join(self.model_path, "bag.pt"),
            "roupas": os.path.join(self.model_path, "roupas.pt"),
            "sabao": os.path.join(self.model_path, "sabao.pt"),
            "handle": os.path.join(self.model_path, "handle.pt"),
        }
        
        self.bridge = CvBridge()

        self.label_annotator = sv.LabelAnnotator(text_position=sv.Position.CENTER)
        self.box_annotator = sv.BoxAnnotator()

        self.image_subscriber = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            10
        )

        self.image_publisher = self.create_publisher(
            Image,
            'base_recognition/annotated_image',
            10
        )

        self.detection_service = self.create_service(
            Detect,
            'detect_objects',
            self.process_image
        )

        self._ensure_model_loaded('yolo')
        
        self.get_logger().warn('Base Recognition Node ready.')

    def _ensure_model_loaded(self, model_type_requested: str) -> bool:
        if self.current_model_name == model_type_requested:
            return True
            
        if model_type_requested not in self.models:
            self.get_logger().error(f"Modelo inválido: '{model_type_requested}'")
            return False

        self.get_logger().warn(f"Carregando modelo: '{model_type_requested}'...")
        if self.current_model is not None:
            del self.current_model
            torch.cuda.empty_cache()
        
        try:
            self.current_model = YOLO(self.models[model_type_requested]) 
            self.current_model_name = model_type_requested  
            self.get_logger().info(f"Modelo '{self.current_model_name}' carregado.")
            return True
        
        except Exception as e:
            self.get_logger().error(f"Erro ao carregar modelo: {e}")
            self.current_model = None
            return False
    
    def image_callback(self, msg):
        self.current_image = msg
        cv_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')

        results = self.current_model(cv_image, conf=0.4, verbose=False)[0]
        detections = sv.Detections.from_ultralytics(results)

        self.last_detections = DetectionArray()

        labels = [
            f"{cls} {conf:.2f}"
            for cls, conf in zip(detections['class_name'], detections.confidence)
        ]

        annotated = self.label_annotator.annotate(
            scene=cv_image.copy(),
            detections=detections,
            labels=labels
        )
        annotated = self.box_annotator.annotate(
            scene=annotated,
            detections=detections
        )

        for xyxy, mask, confidence, class_id, tracker_id, data in detections:
            x1, y1, x2, y2 = map(int, xyxy)

            mask_uint8 = (mask > 0).astype(np.uint8)

            mask_roi = mask_uint8[y1:y2, x1:x2]

            det = DetectionWithMask()
            det.detection.class_name = data["class_name"]
            det.detection.confidence = float(confidence)

            det.detection.bbox = BoundingBox(
                x1=x1,
                y1=y1,
                x2=x2,
                y2=y2
            )

            det.detection.bbox.center = Point(
                x=float((x1 + x2) / 2.0),
                y=float((y1 + y2) / 2.0)
            )

            det.mask_width = mask_roi.shape[1]
            det.mask_height = mask_roi.shape[0]
            det.mask = mask_roi.flatten().tolist()

            self.last_detections.detections.append(det)

        class_counters = defaultdict(int)
        for det in self.last_detections.detections:
            det.detection.track_id = class_counters[det.detection.class_name]
            class_counters[det.detection.class_name] += 1
            
        self.image_publisher.publish(
            self.bridge.cv2_to_imgmsg(annotated, 'bgr8')
        )

    def process_image(self, request, response):
        if self.last_detections is None:
            return response
        
        self._ensure_model_loaded(request.model)

        response.detections = self.last_detections
        return response


def main(args=None):
    rclpy.init(args=args)
    node = BaseRecognitionNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
