#!/usr/bin/env python3

# Copyright (c) 2024, sunrise.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os
import cv2
import numpy as np
import hbm_runtime
from time import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
from cv_bridge import CvBridge
import logging
import requests

logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)


class SORT:
    def __init__(self, max_age=30, min_hits=3, iou_threshold=0.3):
        self.max_age = max_age
        self.min_hits = min_hits
        self.iou_threshold = iou_threshold
        self.tracks = []
        self.track_id_count = 0

    def update(self, detections):
        if len(detections) == 0:
            # 处理空检测
            for track in self.tracks:
                track['age'] += 1
            self.tracks = [t for t in self.tracks if t['age'] < self.max_age]
            return np.array([])

        boxes = np.array([d[:4] for d in detections])
        scores = np.array([d[4] for d in detections])

        if len(self.tracks) == 0:
            # 初始化新跟踪
            for i in range(len(detections)):
                self.tracks.append({
                    'id': self.track_id_count,
                    'box': boxes[i],
                    'score': scores[i],
                    'age': 0,
                    'hits': 1
                })
                self.track_id_count += 1
            return self._get_output()

        # 使用向量化 IOU 计算，比循环更快
        ious = self._compute_iou(boxes, np.array([t['box'] for t in self.tracks]))

        matched = np.zeros(len(detections), dtype=bool)
        # 按 IOU 分数排序匹配
        for t, track in enumerate(self.tracks):
            if matched.all():
                break
            # 找到最高 IOU 的检测
            iou_scores = ious[:, t]
            m = np.argmax(iou_scores)
            if iou_scores[m] > self.iou_threshold and not matched[m]:
                track['box'] = boxes[m]
                track['score'] = scores[m]
                track['age'] = 0
                track['hits'] += 1
                matched[m] = True

        # 添加未匹配的检测作为新跟踪
        for d in range(len(detections)):
            if not matched[d]:
                self.tracks.append({
                    'id': self.track_id_count,
                    'box': boxes[d],
                    'score': scores[d],
                    'age': 0,
                    'hits': 1
                })
                self.track_id_count += 1

        # 更新跟踪年龄并过滤
        for track in self.tracks:
            track['age'] += 1
        self.tracks = [t for t in self.tracks if t['age'] < self.max_age]

        return self._get_output()

    def _compute_iou(self, boxes1, boxes2):
        # 向量化 IOU 计算
        boxes1 = np.array(boxes1)
        boxes2 = np.array(boxes2)
        
        x11, y11, x12, y12 = boxes1[:, 0], boxes1[:, 1], boxes1[:, 2], boxes1[:, 3]
        x21, y21, x22, y22 = boxes2[:, 0], boxes2[:, 1], boxes2[:, 2], boxes2[:, 3]
        
        # 计算交集
        xA = np.maximum(x11[:, None], x21)
        yA = np.maximum(y11[:, None], y21)
        xB = np.minimum(x12[:, None], x22)
        yB = np.minimum(y12[:, None], y22)
        
        interArea = np.maximum(0, xB - xA) * np.maximum(0, yB - yA)
        
        # 计算并集
        box1Area = (x12 - x11) * (y12 - y11)
        box2Area = (x22 - x21) * (y22 - y21)
        unionArea = box1Area[:, None] + box2Area - interArea
        
        # 计算 IOU
        iou = interArea / unionArea
        iou[unionArea == 0] = 0
        
        return iou

    def _get_output(self):
        # 过滤并返回有效跟踪
        result = []
        for t in self.tracks:
            if t['hits'] >= self.min_hits:
                result.append([t['box'][0], t['box'][1], t['box'][2], t['box'][3], t['score'], t['id']])
        return np.array(result) if result else np.array([]).reshape(0, 6)


class TrackPeopleNode(Node):
    def __init__(self):
        super().__init__('track_people_node')

        # ========== 模型参数 ==========
        self.model_path = '/home/sunrise/yolo11n_pose_bayese_640x640_nv12.bin'
        self.model = hbm_runtime.HB_HBMRuntime(self.model_path)

        self.model_name = self.model.model_names[0]
        self.input_names = self.model.input_names[self.model_name]
        self.output_names = self.model.output_names[self.model_name]
        self.input_shapes = self.model.input_shapes[self.model_name]
        self.output_quants = self.model.output_quants[self.model_name]

        self.input_H = self.input_shapes[self.input_names[0]][2]
        self.input_W = self.input_shapes[self.input_names[0]][3]

        # ========== 检测参数 ==========
        self.score_thres = 0.45
        self.conf_thres_raw = -np.log(1 / self.score_thres - 1)
        self.nms_thresh = 0.5
        self.resize_type = 1
        self.reg = 16
        self.strides = [8, 16, 32]
        self.anchor_sizes = [80, 40, 20]
        self.weights_static = np.arange(self.reg, dtype=np.float32)[np.newaxis, np.newaxis, :]

        # ========== 跟踪器参数 ==========
        self.tracker = SORT(max_age=30, min_hits=3, iou_threshold=0.3)
        self.bridge = CvBridge()

        # ========== 图像话题 ==========
        self.image_sub = self.create_subscription(
            Image,
            '/camera/color/image_raw',
            self.image_callback,
            10
        )

        # ========== FPS 计算 ==========
        self.frame_count = 0
        self.fps = 0.0
        self.fps_start_time = self.get_clock().now()

        # ========== 性能优化：跳帧减少CPU负载 ==========
        self.viz_skip = 3          # 每N帧发布一次可视化结果
        self.fall_detect_skip = 2  # 每N帧做一次跌倒检测
        self.frame_idx = 0

        # ========== 深度相机 ==========
        self.depth_image = None
        self.depth_sub = self.create_subscription(
            Image,
            '/camera/depth/image_raw',
            self.depth_callback,
            10
        )

        # ========== 速度控制参数（可轻松调整）==========
        # 前后移动控制
        self.declare_parameter('target_distance', 1.0)  # 目标距离（米）
        self.declare_parameter('distance_threshold', 0.2)  # 距离容差（米）
        self.declare_parameter('linear_speed', 0.4)  # 前后移动速度

        # 左右移动控制
        self.declare_parameter('horizontal_threshold', 30)  # 水平偏移阈值（像素）
        self.declare_parameter('angular_speed', 0.25)  # 转向角速度
        self.declare_parameter('auto_angular', True)  # 是否启用自动角速度调节
        self.declare_parameter('min_angular', 0.1)  # 最小角速度
        self.declare_parameter('max_angular', 0.5)  # 最大角速度
        self.declare_parameter('angular_smooth', 0.5)  # 角速度平滑因子 (0-1，越小越平滑)

        # 安全参数
        self.declare_parameter('enable_control', True)  # 是否启用速度控制

        # 跟丢检测参数
        self.declare_parameter('lost_timeout', 0)  # 跟丢超时时间（秒）
        self.declare_parameter('search_angular_speed', 0.6)  # 搜索时的角速度
        self.declare_parameter('search_duration', 12)  # 单方向搜索持续时间（秒）

        # 跌倒检测参数（三规则并行检测）
        self.declare_parameter('enable_fall_detection', True)
        
        # 规则1：宽高比检测
        self.declare_parameter('fall_ratio_threshold',0.8)  # 宽高比阈值 R>1.0表示躺倒
        
        # 规则2：倾斜角检测
        self.declare_parameter('fall_angle_threshold', 45.0)  # 倾斜角阈值（度）
        
        # 规则3：肩部高度检测
        self.declare_parameter('fall_shoulder_ratio', 0.5)  # 肩部高度比例阈值
        self.declare_parameter('fall_shoulder_diff_ratio', 0.3)  # 双肩高度差比例阈值
        
        # 规则4：快速跌落检测
        self.declare_parameter('fall_drop_threshold', 100)  # 重心下降阈值（像素）
        self.declare_parameter('fall_drop_time_window', 2.0)  # 时间窗口（秒）
        
        # 其他参数
        self.declare_parameter('kpt_conf_threshold', 0.2)

        # 获取参数值
        self.target_distance = self.get_parameter('target_distance').value
        self.distance_threshold = self.get_parameter('distance_threshold').value
        self.linear_speed = self.get_parameter('linear_speed').value
        self.horizontal_threshold = self.get_parameter('horizontal_threshold').value
        self.angular_speed = self.get_parameter('angular_speed').value
        self.enable_control = self.get_parameter('enable_control').value
        self.auto_angular = self.get_parameter('auto_angular').value
        self.min_angular = self.get_parameter('min_angular').value
        self.max_angular = self.get_parameter('max_angular').value
        self.angular_smooth_factor = self.get_parameter('angular_smooth').value

        # 跟丢检测相关变量
        self.lost_timeout = self.get_parameter('lost_timeout').value
        self.search_angular_speed = self.get_parameter('search_angular_speed').value
        self.search_duration = self.get_parameter('search_duration').value
        
        # 跟丢状态跟踪
        self.last_detected_time = None  # 最后检测到人的时间
        self.is_lost = False  # 是否处于跟丢状态
        self.search_start_time = None  # 开始搜索的时间
        self.search_direction = 1  # 搜索方向: 1为逆时针(左转), -1为顺时针(右转)
        self.last_target_position = None  # 最后检测到的目标位置

        # 跌倒检测相关变量
        self.enable_fall_detection = self.get_parameter('enable_fall_detection').value
        self.fall_ratio_threshold = self.get_parameter('fall_ratio_threshold').value
        self.fall_angle_threshold = self.get_parameter('fall_angle_threshold').value
        self.fall_shoulder_ratio = self.get_parameter('fall_shoulder_ratio').value
        self.fall_shoulder_diff_ratio = self.get_parameter('fall_shoulder_diff_ratio').value
        self.fall_drop_threshold = self.get_parameter('fall_drop_threshold').value
        self.fall_drop_time_window = self.get_parameter('fall_drop_time_window').value
        self.kpt_conf_threshold = self.get_parameter('kpt_conf_threshold').value

        # 存储每个人的跌倒检测状态
        self.fall_detection_state = {}
        # 报警信息存储
        self.fall_alert_sent = False
        # Web报警相关
        self.declare_parameter('web_alert_url', 'http://192.168.3.223:8080/fall_alert')
        self.web_alert_url = self.get_parameter('web_alert_url').value

        self.image_center = None
        self.last_angular = 0.0  # 用于平滑计算

        # ========== 速度控制发布者 ==========
        self.cmd_vel_pub = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )
        
        # ========== 跟踪结果图像发布者 ==========
        self.track_image_pub = self.create_publisher(
            Image,
            '/track_people/image_raw',
            10
        )

        # ========== 蜂鸣器控制发布者（跌倒报警） ==========
        self.buzzer_pub = self.create_publisher(
            Bool,
            'buzzer_control',
            10
        )
        self.buzzer_active = False  # 蜂鸣器当前状态

        # ========== 跌倒报警去重 ==========

        logger.info('===========================================')
        logger.info('Track People Node initialized')
        logger.info(f'Model: {self.model_path}')
        logger.info(f'Input size: {self.input_W}x{self.input_H}')
        logger.info('-------------------------------------------')
        logger.info('[Control Parameters]')
        logger.info(f'  target_distance:    {self.target_distance} m')
        logger.info(f'  distance_threshold: {self.distance_threshold} m')
        logger.info(f'  linear_speed:       {self.linear_speed}')
        logger.info(f'  horizontal_threshold: {self.horizontal_threshold} pixels')
        logger.info(f'  angular_speed:      {self.angular_speed}')
        logger.info(f'  enable_control:     {self.enable_control}')
        logger.info('-------------------------------------------')
        logger.info('[Search Parameters]')
        logger.info(f'  lost_timeout:            {self.lost_timeout}s')
        logger.info(f'  search_angular_speed:    {self.search_angular_speed}')
        logger.info(f'  search_duration:         {self.search_duration}s')
        logger.info('-------------------------------------------')
        logger.info('[Fall Detection Parameters]')
        logger.info(f'  enable_fall_detection:    {self.enable_fall_detection}')
        logger.info(f'  fall_ratio_threshold:     {self.fall_ratio_threshold}')
        logger.info(f'  fall_angle_threshold:    {self.fall_angle_threshold}°')
        logger.info(f'  fall_shoulder_ratio:     {self.fall_shoulder_ratio}')
        logger.info(f'  fall_shoulder_diff_ratio: {self.fall_shoulder_diff_ratio}')
        logger.info(f'  fall_drop_threshold:      {self.fall_drop_threshold} pixels')
        logger.info(f'  fall_drop_time_window:    {self.fall_drop_time_window}s')
        logger.info(f'  kpt_conf_threshold:       {self.kpt_conf_threshold}')
        logger.info('===========================================')

    def depth_callback(self, msg):
        try:
            # 将深度图像转换为 numpy 数组
            self.depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        except Exception as e:
            logger.error(f'Error processing depth image: {str(e)}')

    def preprocess(self, img):
        self.img_h, self.img_w = img.shape[:2]

        # 固定使用 640x640 输入尺寸（与模型名称一致）
        target_h, target_w = 640, 640

        # 计算缩放比例和偏移
        scale = min(1.0 * target_h / self.img_h, 1.0 * target_w / self.img_w)
        self.scale = scale

        new_w = int(self.img_w * scale)
        new_h = int(self.img_h * scale)

        self.x_shift = (target_w - new_w) // 2
        self.y_shift = (target_h - new_h) // 2

        # 使用 INTER_LINEAR 插值进行 resize，比默认的 INTER_LINEAR 更快
        resized = cv2.resize(img, (new_w, new_h), interpolation=cv2.INTER_LINEAR)
        
        # 创建 letterbox 图像
        letterbox = np.full((target_h, target_w, 3), 127, dtype=np.uint8)
        letterbox[self.y_shift:self.y_shift+new_h, self.x_shift:self.x_shift+new_w] = resized

        # BGR -> NV12: YUV444 then resize UV to half resolution
        yuv = cv2.cvtColor(letterbox, cv2.COLOR_BGR2YUV)
        y = yuv[:,:,0]
        u = cv2.resize(yuv[:,:,1], (target_w//2, target_h//2), interpolation=cv2.INTER_LINEAR)
        v = cv2.resize(yuv[:,:,2], (target_w//2, target_h//2), interpolation=cv2.INTER_LINEAR)
        
        # Build NV12 UV interleaved plane
        uv = np.zeros((target_h//2, target_w), dtype=np.uint8)
        uv[:, ::2] = u
        uv[:, 1::2] = v
        
        # Combine Y and UV
        nv12 = np.concatenate([y.flatten(), uv.flatten()])
        nv12 = nv12.reshape((1, target_h * 3 // 2, target_w, 1))

        input_tensor = {
            self.model_name: {
                self.input_names[0]: nv12
            }
        }
        return input_tensor, (self.img_w, self.img_h)

    def dequantize_outputs(self, outputs):
        fp32_outputs = {}
        for name, output in outputs.items():
            quant = self.output_quants[name]
            scale = quant.scale
            zero_point = quant.zero_point
            if len(scale) == 1 and len(zero_point) == 1:
                scale = float(scale[0])
                zero_point = float(zero_point[0])
                fp32_outputs[name] = (output.astype(np.float32) - zero_point) * scale
            else:
                fp32_outputs[name] = output.astype(np.float32)
        return fp32_outputs

    def filter_classification(self, cls_output, conf_thres_raw):
        scores = 1.0 / (1.0 + np.exp(-cls_output))
        scores = scores.flatten()
        valid_indices = np.where(scores > self.score_thres)[0]
        ids = np.full(len(valid_indices), 0)
        return scores[valid_indices], ids, valid_indices

    def gen_anchor(self, grid_size):
        x = np.tile(np.linspace(0.5, grid_size - 0.5, grid_size), reps=grid_size)
        y = np.repeat(np.linspace(0.5, grid_size - 0.5, grid_size), grid_size)
        return np.stack([x, y], axis=1)

    def softmax(self, x, axis=-1):
        exp_x = np.exp(x - np.max(x, axis=axis, keepdims=True))
        return exp_x / np.sum(exp_x, axis=axis, keepdims=True)

    def decode_boxes(self, box_output, valid_indices, anchor_size, stride, weights_static):
        grid_size = box_output.shape[2]
        bboxes = box_output.reshape(-1, box_output.shape[-1])
        bboxes_float32 = bboxes[valid_indices]
        ltrb = np.sum(self.softmax(bboxes_float32.reshape(-1, 4, 16), axis=2) * weights_static, axis=2)
        anchor = self.gen_anchor(grid_size)[valid_indices]
        x1y1 = anchor - ltrb[:, 0:2]
        x2y2 = anchor + ltrb[:, 2:4]
        return np.hstack([x1y1, x2y2]) * stride

    def decode_kpts(self, kpts_output, valid_indices, anchor_size, stride):
        grid_size = kpts_output.shape[2]
        kpts = kpts_output.reshape(-1, kpts_output.shape[-1])
        kpts = kpts[valid_indices].reshape(-1, 17, 3)
        anchor = self.gen_anchor(grid_size)[valid_indices]
        kpts_xy = (kpts[:, :, :2] * 2.0 + (anchor[:, None, :] - 0.5)) * stride
        kpts_score = kpts[:, :, 2:3]
        return kpts_xy, kpts_score

    def NMS(self, boxes, scores, ids, nms_thresh):
        if len(boxes) == 0:
            return []
        
        # 使用 OpenCV 的 NMS 实现，比自定义的更快
        boxes_xywh = np.concatenate([(boxes[:, :2] + boxes[:, 2:]) / 2, boxes[:, 2:] - boxes[:, :2]], axis=1)
        indices = cv2.dnn.NMSBoxes(boxes_xywh.tolist(), scores.tolist(), self.score_thres, nms_thresh)
        return indices.flatten() if len(indices) > 0 else []

    def scale_coords_back(self, boxes, img_w, img_h):
        # 批量处理坐标转换
        pad_w = self.x_shift
        pad_h = self.y_shift
        scale = self.scale
        
        # 向量化操作，比循环更快
        boxes[:, [0, 2]] = (boxes[:, [0, 2]] - pad_w) / scale
        boxes[:, [1, 3]] = (boxes[:, [1, 3]] - pad_h) / scale
        
        # 批量裁剪
        boxes[:, [0, 2]] = np.clip(boxes[:, [0, 2]], 0, img_w)
        boxes[:, [1, 3]] = np.clip(boxes[:, [1, 3]], 0, img_h)
        
        return boxes.astype(np.int32)

    def scale_keypoints(self, kpts_xy, kpts_score, boxes, img_w, img_h):
        # 批量处理关键点坐标转换
        pad_w = self.x_shift
        pad_h = self.y_shift
        scale = self.scale
        
        # 向量化操作
        kpts_xy[:, :, 0] = (kpts_xy[:, :, 0] - pad_w) / scale
        kpts_xy[:, :, 1] = (kpts_xy[:, :, 1] - pad_h) / scale
        
        # 批量裁剪
        kpts_xy[:, :, 0] = np.clip(kpts_xy[:, :, 0], 0, img_w)
        kpts_xy[:, :, 1] = np.clip(kpts_xy[:, :, 1], 0, img_h)
        
        return kpts_xy, kpts_score

    def postprocess(self, outputs, img_h, img_w):
        fp32_outputs = self.dequantize_outputs(outputs)

        all_dbboxes = []
        all_scores = []
        all_ids = []
        all_kpts_xy = []
        all_kpts_score = []

        for i, (stride, anchor_size) in enumerate(zip(self.strides, self.anchor_sizes)):
            cls_key = self.output_names[3 * i]
            box_key = self.output_names[3 * i + 1]
            kpts_key = self.output_names[3 * i + 2]

            if cls_key not in fp32_outputs or box_key not in fp32_outputs:
                continue

            scores, ids, valid_indices = self.filter_classification(fp32_outputs[cls_key], self.conf_thres_raw)

            if len(valid_indices) == 0:
                continue

            dbboxes = self.decode_boxes(fp32_outputs[box_key], valid_indices, anchor_size, stride, self.weights_static)
            kpts_xy, kpts_score = self.decode_kpts(fp32_outputs[kpts_key], valid_indices, anchor_size, stride)

            if len(dbboxes) > 0:
                all_dbboxes.append(dbboxes)
                all_scores.append(scores)
                all_ids.append(ids)
                all_kpts_xy.append(kpts_xy)
                all_kpts_score.append(kpts_score)

        if not all_dbboxes:
            return np.array([], dtype=int), np.array([]), np.array([]).reshape(0, 4), np.array([]).reshape(0, 17, 2), np.array([]).reshape(0, 17)

        dbboxes = np.concatenate(all_dbboxes, axis=0)
        scores = np.concatenate(all_scores, axis=0)
        ids = np.concatenate(all_ids, axis=0)
        kpts_xy = np.concatenate(all_kpts_xy, axis=0)
        kpts_score = np.concatenate(all_kpts_score, axis=0)

        keep = self.NMS(dbboxes, scores, ids, self.nms_thresh)

        if len(keep) == 0:
            return np.array([], dtype=int), np.array([]), np.array([]).reshape(0, 4), np.array([]).reshape(0, 17, 2), np.array([]).reshape(0, 17)

        keep = np.array(keep, dtype=int)
        xyxy = self.scale_coords_back(dbboxes[keep], img_w, img_h)
        kpts_xy, kpts_score = self.scale_keypoints(kpts_xy[keep], kpts_score[keep], xyxy, img_w, img_h)

        scores_2d = scores[keep].reshape(-1, 1).astype(np.float32)
        detections = np.concatenate([xyxy.astype(np.float32), scores_2d], axis=1)

        tracked = self.tracker.update(detections)

        if len(tracked) == 0:
            return np.array([], dtype=int), np.array([]), np.array([]).reshape(0, 4), np.array([]).reshape(0, 17, 2), np.array([]).reshape(0, 17)

        track_ids = tracked[:, 5].astype(int)
        tracked_boxes = tracked[:, :4].astype(np.int32)
        tracked_scores = tracked[:, 4].astype(np.float32)

        return track_ids, tracked_scores, tracked_boxes, kpts_xy, kpts_score

    def get_distance(self, box):
        """计算检测框中心点的深度距离"""
        if self.depth_image is None:
            return None
        
        try:
            x1, y1, x2, y2 = box
            # 计算中心点坐标
            center_x = (x1 + x2) // 2
            center_y = (y1 + y2) // 2
            
            # 确保坐标在深度图像范围内
            depth_h, depth_w = self.depth_image.shape
            center_x = max(0, min(center_x, depth_w - 1))
            center_y = max(0, min(center_y, depth_h - 1))
            
            # 获取深度值（单位：毫米）
            depth_value = self.depth_image[center_y, center_x]
            
            # 转换为米
            distance = depth_value / 1000.0
            
            # 过滤无效值
            if distance > 0 and distance < 10.0:  # 假设最大有效距离为10米
                return distance
            return None
        except Exception as e:
            logger.error(f'Error calculating distance: {str(e)}')
            return None

    def calculate_adaptive_angular_speed(self, horizontal_error, image_width):
        """根据水平偏移量自动计算合适的角速度
        
        Args:
            horizontal_error: 水平偏移量（像素）
            image_width: 图像宽度（像素）
            
        Returns:
            自动计算的角速度值
        """
        try:
            # 获取当前参数值
            auto_angular = self.get_parameter('auto_angular').value
            min_angular = self.get_parameter('min_angular').value
            max_angular = self.get_parameter('max_angular').value
            horizontal_threshold = self.get_parameter('horizontal_threshold').value
            
            if not auto_angular:
                # 如果未启用自动调节，返回固定角速度
                return self.get_parameter('angular_speed').value
            
            # 将偏移量归一化到 [-1, 1] 范围
            normalized_error = horizontal_error / (image_width / 2)
            normalized_error = np.clip(normalized_error, -1, 1)
            
            # 使用指数函数映射，实现非线性调节
            # 偏移越大，角速度增长越快
            speed_factor = np.abs(normalized_error) ** 0.7  # 0.7次方使曲线更平缓
            
            # 计算基础角速度
            base_angular = min_angular + (max_angular - min_angular) * speed_factor
            
            # 根据方向添加符号（目标在右边时左转，在左边时右转）
            angular_speed = -base_angular if normalized_error >= 0 else base_angular
            
            # 添加平滑处理，避免角速度突变
            smoothed_angular = (self.angular_smooth_factor * self.last_angular + 
                               (1 - self.angular_smooth_factor) * angular_speed)
            
            # 更新上一次的角速度值
            self.last_angular = smoothed_angular
            
            return smoothed_angular
            
        except Exception as e:
            logger.error(f'Error calculating adaptive angular speed: {str(e)}')
            return self.get_parameter('angular_speed').value

    def control_movement(self, box):
        """综合控制小车的距离和左右移动（适配麦克纳姆轮）"""
        try:
            # 检查是否启用控制
            if not self.get_parameter('enable_control').value:
                return

            x1, y1, x2, y2 = box

            # 获取当前参数值
            target_distance = self.get_parameter('target_distance').value
            distance_threshold = self.get_parameter('distance_threshold').value
            linear_speed = self.get_parameter('linear_speed').value
            horizontal_threshold = self.get_parameter('horizontal_threshold').value

            # 计算人体中心点
            center_x = (x1 + x2) // 2
            center_y = (y1 + y2) // 2

            # 获取深度距离
            distance = self.get_distance(box)

            # 创建速度控制消息
            twist = Twist()

            # 初始化速度为0
            twist.linear.x = 0.0
            twist.linear.y = 0.0  # 麦克纳姆轮横向移动
            twist.angular.z = 0.0

            # 距离控制
            if distance is not None:
                distance_error = distance - target_distance

                if abs(distance_error) > distance_threshold:
                    # 距离小于目标，向后移动；距离大于目标，向前移动
                    twist.linear.x = -linear_speed if distance_error < 0 else linear_speed
                else:
                    twist.linear.x = 0.0

            # 左右移动控制（适配麦克纳姆轮）
            if self.image_center is not None:
                horizontal_error = center_x - self.image_center

                if abs(horizontal_error) > horizontal_threshold:
                    # 计算横向移动分量（麦克纳姆轮特性）
                    # 人体偏左，向左横向移动；人体偏右，向右横向移动
                    twist.linear.y = -linear_speed * 0.8 if horizontal_error < 0 else linear_speed * 0.8
                    
                    # 使用自适应角速度计算
                    twist.angular.z = self.calculate_adaptive_angular_speed(horizontal_error, self.img_w)
                else:
                    twist.linear.y = 0.0
                    twist.angular.z = 0.0
                    # 重置平滑角速度
                    self.last_angular = 0.0

            # 发布速度控制命令
            self.cmd_vel_pub.publish(twist)

        except Exception as e:
            logger.error(f'Error controlling movement: {str(e)}')

    def detect_fall(self, track_id, box, kpts, kpts_score):
        """检测人体是否跌倒（四规则并行检测）
        
        规则1: 人体外接矩形宽高比 R = height / width
               站立时 R<1，躺倒时 R>1
        规则2: 人体中心线倾斜角 θ（肩部中心与髋部中心的连线与垂直方向夹角）
               站立时 θ≈0°，跌倒时 θ>阈值
        规则3: 肩部关键点低于检测框高度的比例阈值
               躺倒时肩膀低于正常高度
        规则4: 快速重心跌落（短时间内重心大幅下降）
        
        四规则并行检测，任一满足即判定为跌倒
        
        Args:
            track_id: 跟踪ID
            box: 边界框 [x1, y1, x2, y2]
            kpts: 关键点坐标 [17, 2]
            kpts_score: 关键点置信度 [17]
            
        Returns:
            tuple: (is_fallen, rule1_fallen, R, rule2_fallen, theta, rule3_fallen, rule4_fallen, drop_distance)
        """
        try:
            if not self.enable_fall_detection:
                return False, False, 1.0, False, 0.0, False, False, 0
            
            current_time = time()
            x1, y1, x2, y2 = box
            height = y2 - y1
            width = x2 - x1
            
            if width == 0 or height == 0:
                return False, False, 1.0, False, 0.0, False, False, 0
            
            if track_id not in self.fall_detection_state:
                self.fall_detection_state[track_id] = {
                    'fall_detected': False,
                    'center_history': []
                }
            
            state = self.fall_detection_state[track_id]
            
            shoulder_indices = [5, 6]
            hip_indices = [11, 12]
            
            shoulders = []
            for idx in shoulder_indices:
                if kpts_score[idx] > self.kpt_conf_threshold:
                    shoulders.append(kpts[idx])
            
            hips = []
            for idx in hip_indices:
                if kpts_score[idx] > self.kpt_conf_threshold:
                    hips.append(kpts[idx])
            
            # 规则1: 人体外接矩形宽高比 R = height / width
            R = height/width if height > 0 else 1.0
            rule1_fallen = R < self.fall_ratio_threshold
            
            # 规则2: 人体中心线倾斜角 θ
            rule2_fallen = False
            theta = 0.0
            hip_center = None
            if len(shoulders) >= 2 and len(hips) >= 2:
                shoulder_center = np.mean(shoulders, axis=0)
                hip_center = np.mean(hips, axis=0)
                dx = abs(shoulder_center[0] - hip_center[0])
                dy = abs(shoulder_center[1] - hip_center[1])
                if dy > 0:
                    theta = np.degrees(np.arctan2(dx, dy))
                    rule2_fallen = theta > self.fall_angle_threshold
            
            # 规则3: 肩部关键点高度
            rule3_fallen = False
            if len(shoulders) >= 1:
                shoulder_heights = [s[1] for s in shoulders]
                min_shoulder_y = min(shoulder_heights)
                box_threshold_y = y1 + height * self.fall_shoulder_ratio
                if min_shoulder_y > box_threshold_y:
                    rule3_fallen = True
                if len(shoulders) >= 2:
                    shoulder_diff = abs(shoulder_heights[0] - shoulder_heights[1])
                    if shoulder_diff > height * self.fall_shoulder_diff_ratio:
                        rule3_fallen = True
            
            # 规则4: 快速重心跌落检测
            rule4_fallen = False
            drop_distance = 0
            if hip_center is not None:
                state['center_history'].append((current_time, hip_center[1]))
                state['center_history'] = [(t, y) for t, y in state['center_history']
                                           if current_time - t <= self.fall_drop_time_window]
                if len(state['center_history']) >= 2:
                    first_y = state['center_history'][0][1]
                    last_y = state['center_history'][-1][1]
                    drop_distance = last_y - first_y
                    rule4_fallen = drop_distance > self.fall_drop_threshold
            
            is_fallen = rule1_fallen or rule2_fallen or rule3_fallen or rule4_fallen
            
            if is_fallen and not state['fall_detected']:
                state['fall_detected'] = True
            
            if not is_fallen:
                state['fall_detected'] = False
            
            return is_fallen, rule1_fallen, R, rule2_fallen, theta, rule3_fallen, rule4_fallen, drop_distance
            
        except Exception as e:
            logger.error(f'Error in fall detection: {str(e)}')
            return False, False, 1.0, False, 0.0, False, False, 0
    
    def save_fall_image(self, image, track_id):
        """保存跌倒时的图像
        
        Args:
            image: 原始图像
            track_id: 跟踪ID
        """
        try:
            # 创建保存目录
            save_dir = '/home/sunrise/fall_images'
            if not os.path.exists(save_dir):
                os.makedirs(save_dir)
            
            # 生成文件名
            timestamp = time()
            filename = f'fall_{track_id}_{int(timestamp)}.jpg'
            filepath = os.path.join(save_dir, filename)
            
            # 保存图像
            cv2.imwrite(filepath, image)
            logger.info(f'Saved fall image: {filepath}')
            return filepath
            
        except Exception as e:
            logger.error(f'Error saving fall image: {str(e)}')
            return None
    
    def send_web_alert(self, track_id, image_path):
        """发送Web报警信息
        
        Args:
            track_id: 跟踪ID
            image_path: 跌倒图像路径
        """
        try:
            # 准备报警数据
            alert_data = {
                'track_id': track_id,
                'timestamp': int(time()),
                'alert_type': 'fall_detection',
                'message': f'Person {track_id} has fallen!',
                'image_path': image_path
            }
            
            # 发送HTTP请求
            response = requests.post(self.web_alert_url, json=alert_data, timeout=5)
            
            if response.status_code == 200:
                logger.info(f'Sent web alert for track ID {track_id}')
                return True
            else:
                logger.warning(f'Failed to send web alert: {response.status_code}')
                return False
                
        except Exception as e:
            logger.error(f'Error sending web alert: {str(e)}')
            return False
    
    def draw_results(self, image, track_ids, scores, boxes, kpts_xy, kpts_score, fps):
        # 批量处理绘制操作
        any_fall_this_frame = False

        for i, (box, track_id, score, kpts, kpts_s) in enumerate(zip(boxes, track_ids, scores, kpts_xy, kpts_score)):
            x1, y1, x2, y2 = box
            # 生成颜色
            color = ((int(track_id * 50) % 200 + 55, int(track_id * 80) % 200 + 55, int(track_id * 110) % 200 + 55))
            
            # 跌倒检测
            is_fall_detected = False
            rule1_fallen = False
            R = 1.0
            rule2_fallen = False
            theta = 0.0
            rule3_fallen = False
            rule4_fallen = False
            drop_distance = 0
            
            if self.enable_fall_detection:
                result = self.detect_fall(track_id, box, kpts, kpts_s)
                is_fall_detected, rule1_fallen, R, rule2_fallen, theta, rule3_fallen, rule4_fallen, drop_distance = result
            
            # 如果检测到跌倒，使用红色边框并加粗
            if is_fall_detected:
                any_fall_this_frame = True
                cv2.rectangle(image, (x1, y1), (x2, y2), (0, 0, 255), 4)
                cv2.rectangle(image, (x1 - 2, y1 - 45), (x1 + 120, y1 - 10), (0, 0, 255), -1)
                cv2.putText(image, 'FALL DETECTED!', (x1 + 5, y1 - 20),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
                
                center_x = (x1 + x2) // 2
                center_y = (y1 + y2) // 2
                cv2.circle(image, (center_x, center_y), 30, (0, 0, 255), 3)
                cv2.line(image, (center_x - 15, center_y), (center_x + 15, center_y), (0, 0, 255), 3)
                cv2.line(image, (center_x, center_y - 15), (center_x, center_y + 15), (0, 0, 255), 3)
                
                image_path = self.save_fall_image(image, track_id)
                if image_path:
                    self.send_web_alert(track_id, image_path)
            else:
                cv2.rectangle(image, (x1, y1), (x2, y2), color, 2)
            
            # 绘制规则检测结果（在检测框右侧）
            rule_text_y = y1 + 25
            rule_text_x = x2 + 10
            
            # 规则1: 宽高比
            rule1_color = (0, 0, 255) if rule1_fallen else (0, 255, 0)
            cv2.putText(image, f'R:{R:.2f}', (rule_text_x, rule_text_y),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, rule1_color, 1)
            
            # 规则2: 倾斜角
            rule_text_y += 18
            rule2_color = (0, 0, 255) if rule2_fallen else (0, 255, 0)
            cv2.putText(image, f'Theta:{theta:.1f}°', (rule_text_x, rule_text_y),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, rule2_color, 1)
            
            # 规则3: 肩部高度
            rule_text_y += 18
            rule3_color = (0, 0, 255) if rule3_fallen else (0, 255, 0)
            cv2.putText(image, f'Shoulder:{rule3_fallen}', (rule_text_x, rule_text_y),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, rule3_color, 1)
            
            # 规则4: 跌落距离
            rule_text_y += 18
            rule4_color = (0, 0, 255) if rule4_fallen else (0, 255, 0)
            cv2.putText(image, f'Drop:{drop_distance:.0f}', (rule_text_x, rule_text_y),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, rule4_color, 1)
            
            # 计算距离
            distance = self.get_distance(box)
            
            # 绘制 ID、分数和距离
            text_lines = [f'ID:{track_id}']
            text_lines.append(f'{score:.2f}')
            if distance is not None:
                text_lines.append(f'Dist: {distance:.2f}m')
            
            if not is_fall_detected:
                for j, text in enumerate(text_lines):
                    y_pos = max(0, y1 - 10 - j * 20)
                    cv2.putText(image, text, (x1, y_pos),
                               cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
            
            # 绘制关键点
            for j, ((kx, ky), ks) in enumerate(zip(kpts, kpts_s)):
                if ks > 0.3:
                    cv2.circle(image, (int(kx), int(ky)), 2, (0, 0, 255), -1)
        
        # 绘制 FPS
        cv2.putText(image, f'FPS: {fps:.1f}', (10, 30),
                   cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)

        # 蜂鸣器控制：跌倒则响，恢复则停（带去重）
        if any_fall_this_frame and not self.buzzer_active:
            self.buzzer_pub.publish(Bool(data=True))
            self.buzzer_active = True
            logger.info('[Buzzer] Fall detected, buzzer ON')
        elif not any_fall_this_frame and self.buzzer_active:
            self.buzzer_pub.publish(Bool(data=False))
            self.buzzer_active = False
            logger.info('[Buzzer] No fall, buzzer OFF')

        return image

    def image_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            img_h, img_w = cv_image.shape[:2]

            # 初始化图像中心点
            if self.image_center is None:
                self.image_center = img_w // 2

            input_tensor, (orig_w, orig_h) = self.preprocess(cv_image)

            start_time = time()
            outputs = self.model.run(input_tensor)
            inference_time = time() - start_time

            model_outputs = outputs[self.model_name]

            track_ids, scores, boxes, kpts_xy, kpts_score = self.postprocess(model_outputs, orig_h, orig_w)

            self.frame_count += 1
            current_time = self.get_clock().now()
            elapsed = (current_time - self.fps_start_time).nanoseconds / 1e9
            if elapsed >= 1.0:
                self.fps = self.frame_count / elapsed
                self.frame_count = 0
                self.fps_start_time = current_time

            # 性能优化：每 viz_skip 帧才绘制和发布一次可视化结果
            self.frame_idx += 1
            if self.frame_idx % self.viz_skip == 0:
                output_image = self.draw_results(cv_image.copy(), track_ids, scores, boxes, kpts_xy, kpts_score, self.fps)

                # 发布跟踪结果图像到 /track_people/image_raw 话题
                try:
                    output_msg = self.bridge.cv2_to_imgmsg(output_image, 'bgr8')
                    output_msg.header = msg.header
                    self.track_image_pub.publish(output_msg)
                except Exception as e:
                    logger.error(f'Error publishing image: {str(e)}')

            # 综合控制逻辑（距离和左右移动）
            twist = Twist()
            twist.linear.x = 0.0
            twist.linear.y = 0.0
            twist.angular.z = 0.0
            
            if len(boxes) > 0:
                # 检测到人，更新状态
                self.last_detected_time = time()
                self.is_lost = False
                self.search_start_time = None
                
                # 记录最后检测到的目标位置（用于智能搜索方向）
                x1, y1, x2, y2 = boxes[0]
                self.last_target_position = ((x1 + x2) // 2, (y1 + y2) // 2)
                
                # 使用第一个检测到的人进行控制
                self.control_movement(boxes[0])
            else:
                # 没有检测到人，检查是否需要进入搜索模式
                self.handle_lost_state(twist)

        except Exception as e:
            import traceback
            logger.error(f'Error processing image: {str(e)}')
            logger.error(traceback.format_exc())

    def handle_lost_state(self, twist):
        """处理跟丢状态，智能旋转寻找目标"""
        if not self.get_parameter('enable_control').value:
            self.cmd_vel_pub.publish(twist)
            return
        
        current_time = time()
        
        # 检查是否首次进入跟丢状态
        if self.last_detected_time is None:
            # 从未检测到过人，保持静止
            self.cmd_vel_pub.publish(twist)
            return
        
        # 计算跟丢时间
        lost_time = current_time - self.last_detected_time
        
        if lost_time < self.lost_timeout:
            # 跟丢时间未超过阈值，保持静止等待
            self.cmd_vel_pub.publish(twist)
            return
        
        # 进入搜索模式
        if not self.is_lost:
            # 首次进入搜索模式，智能选择搜索方向
            self.is_lost = True
            self.search_start_time = current_time
            
            # 智能选择搜索方向
            if self.last_target_position is not None and self.image_center is not None:
                last_x = self.last_target_position[0]
                # 如果目标最后在画面左侧，优先向右转（顺时针）
                # 如果目标最后在画面右侧，优先向左转（逆时针）
                if last_x < self.image_center - 50:
                    # 目标在左侧，顺时针转（向右）
                    self.search_direction = 1
                    logger.info(f"[Search] Target lost! Last seen on left side, searching clockwise")
                elif last_x > self.image_center + 50:
                    # 目标在右侧，逆时针转（向左）
                    self.search_direction = -1
                    logger.info(f"[Search] Target lost! Last seen on right side, searching counter-clockwise")
                else:
                    # 目标在中间，保持上次方向或默认向左
                    logger.info(f"[Search] Target lost! Last seen in center, searching with direction: {self.search_direction}")
            else:
                logger.info(f"[Search] Target lost! Starting search with direction: {self.search_direction}")
        
        # 执行搜索旋转
        if self.search_start_time is not None:
            search_elapsed = current_time - self.search_start_time
            
            # 检查是否需要切换搜索方向
            if search_elapsed >= self.search_duration:
                # 切换方向继续搜索
                self.search_direction *= -1
                self.search_start_time = current_time
                direction_text = "counter-clockwise" if self.search_direction == 1 else "clockwise"
                logger.info(f"[Search] Switching direction to {direction_text}")
            
            # 设置旋转速度
            twist.angular.z = self.search_angular_speed * self.search_direction
            
        self.cmd_vel_pub.publish(twist)

def main(args=None):
    rclpy.init(args=args)
    track_people_node = TrackPeopleNode()

    try:
        rclpy.spin(track_people_node)
    except KeyboardInterrupt:
        pass
    finally:
        track_people_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
