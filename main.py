import gc
import os
import sys
import time
import json


_module_paths = [
    '/sdcard/K230_IoT_Engineering',
    '/sdcard',
]
for _path in _module_paths:
    if _path not in sys.path:
        sys.path.insert(0, _path)

from config import *

from logger_manager import init_logger, get_logger
from task_manager import *
from wifi_manager import *
from mqtt_manager import (
    mqtt_connect, mqtt_disconnect, mqtt_subscribe, mqtt_unsubscribe,
    mqtt_publish, mqtt_process, register_message_callback,
    unregister_message_callback, send_property, send_property_batch,
    is_connected, check_and_reconnect
    # send_command_response, parse_command_message
)
from camera_manager import *
from display_manager import *
from upload_manager import init_upload_manager, upload_image
from serial_manager import *
from file_upload_manager import init_file_upload_manager, upload_image_to_onenet
# 颜色检测（使用跌倒检测替代）
# from color_detector import init_color_detector, detect_red, get_detection_count
from camera_manager import start_camera, stop_camera
import camera_manager

from ybUtils.YbKey import YbKey

# 导入 image 模块
try:
    import image
    IMAGE_MODULE_AVAILABLE = True
except ImportError:
    IMAGE_MODULE_AVAILABLE = False
    print("[WARN] image module not available")

# 图片压缩函数 - 返回 JPEG bytes
def compress_image_to_bytes(img, quality=50):
    """
    压缩图像并返回 JPEG bytes

    Args:
        img: 摄像头图像对象 (Image 或 ndarray)
        quality: 压缩质量 (0-100)

    Returns:
        JPEG 字节数据或 None（如果失败）
    """
    try:
        import os
        import time

        # 检查是否是 ndarray (PipeLine 模式)
        if hasattr(img, 'shape') and hasattr(img, 'tobytes'):
            # 这是 ndarray，需要先转换为 Image
            logger.info("Converting ndarray to Image for compression...")
            try:
                # 使用全局导入的 image 模块
                if not IMAGE_MODULE_AVAILABLE:
                    raise ImportError("image module not available")

                # 创建 Image 对象
                if len(img.shape) == 3:
                    h, w = img.shape[1], img.shape[2]
                else:
                    h, w = img.shape[0], img.shape[1]

                # 尝试使用 image.Image (使用 ALLOC_REF 直接引用数据)
                img_obj = image.Image(w, h, image.RGB888, alloc=image.ALLOC_REF, data=img.tobytes())

                # 使用 compress() 方法压缩图像
                if hasattr(img_obj, 'compress'):
                    logger.info("Compressing image with quality {}...".format(quality))
                    compressed = img_obj.compress(quality=quality)
                    logger.info("Compressed image created, returning for upload...")
                    return compressed

                # 返回 Image 对象，让 file_upload_manager 使用 save 方法
                logger.info("Image object created, returning for upload...")
                return img_obj
            except Exception as e:
                logger.warning("Failed to convert ndarray: {}".format(e))
                # 回退到原始 tobytes
                logger.warning("Using raw tobytes (may not be supported by OneNET)")
                return img.tobytes()

        # 对于 Image 对象，直接返回，让 file_upload_manager 处理
        if hasattr(img, 'save'):
            logger.info("Image object has save method, returning directly...")
            return img

        # 方法3：使用 to_jpeg
        elif hasattr(img, 'to_jpeg'):
            logger.info("Using to_jpeg method...")
            data = img.to_jpeg(quality=quality)
            logger.info("JPEG image size: {} bytes".format(len(data)))
            return data

        # 方法4：使用 tobytes
        elif hasattr(img, 'tobytes'):
            logger.warning("Using raw tobytes (may not be supported by OneNET)")
            data = img.tobytes()
            logger.info("Raw image size: {} bytes".format(len(data)))
            return data

        else:
            logger.error("No compression method available")
            return None

    except Exception as e:
        logger.warning("Image compression failed: {}".format(e))
        return None

# 导入床边跌倒检测模块（优先使用 V3）
FALL_DETECTION_AVAILABLE = False
FALL_DETECTOR_VERSION = None
try:
    from fall_detector_v3 import BedsideFallDetectorV3 as BedsideFallDetector
    FALL_DETECTION_AVAILABLE = True
    FALL_DETECTOR_VERSION = 3
    print("[INFO] Fall detector V3 imported")
except ImportError:
    try:
        from fall_detector_v2 import BedsideFallDetectorV2 as BedsideFallDetector
        FALL_DETECTION_AVAILABLE = True
        FALL_DETECTOR_VERSION = 2
        print("[INFO] Fall detector V2 imported")
    except ImportError:
        try:
            from bedside_fall_detector import BedsideFallDetector
            FALL_DETECTION_AVAILABLE = True
            FALL_DETECTOR_VERSION = 1
            print("[INFO] Fall detector V1 imported")
        except ImportError:
            print("[WARN] Fall detector import failed")
            FALL_DETECTION_AVAILABLE = False

# 导入关键点检测集成模块
KEYPOINT_FALL_AVAILABLE = False
try:
    from keypoint_fall_integration import KeypointFallDetector
    KEYPOINT_FALL_AVAILABLE = True
    print("[INFO] Keypoint fall integration imported")
except ImportError as e:
    print("[WARN] Keypoint fall integration not available: {}".format(e))
    KEYPOINT_FALL_AVAILABLE = False

logger = init_logger("K230", get_logger().INFO)

KEY_STATE_IDLE = 0
KEY_STATE_PRESSED = 1
KEY_STATE_RELEASED = 2
key = YbKey()
key_state = KEY_STATE_IDLE

# ============================================================
# 上行数据（STM32 → K230 → OneNET 云平台）
# 这些数据由STM32发送，K230接收后定时上报到云平台
# ============================================================

# 电机实际角度数据（从STM32获取，定时上报）
# 只反映STM32反馈的实际电机角度，不受云平台下发影响
motor1_angle = 0
motor2_angle = 0
motor3_angle = 0

# 电机目标角度数据（从云平台获取，下发给STM32）
# 只反映云平台下发的期望角度，用于控制STM32
motor1_target = 0
motor2_target = 0
motor3_target = 0

# STM32传感器数据（从STM32获取，定时上报）
stm32_sensor_value = 0


red_detected = False
red_detected_image_id = None
last_red_detected_time = 0

# 跌倒检测状态
fall_detected = False
fall_detected_image_id = None
last_fall_detect_time = 0
fall_detector = None  # 跌倒检测器实例
fall_visualizer = None  # 跌倒可视化器实例
keypoint_fall_detector = None  # 关键点跌倒检测集成实例
keypoint_detector = None  # 关键点检测模型实例

# 模拟关键点数据（从 config.py 导入配置）
try:
    from config import SIMULATE_KEYPOINTS
except ImportError:
    SIMULATE_KEYPOINTS = False  # 默认使用真实模型

# 预定义床区域显示配置
SHOW_BED_REGION = True  # 显示床区域
SHOW_RISK_ZONE = True   # 显示危险区域

# PipeLine 显示模式（从 config.py 导入配置）
# True=使用PipeLine（效果更好），False=使用传统lcd_show
try:
    from config import USE_PIPELINE_DISPLAY
except ImportError:
    USE_PIPELINE_DISPLAY = True  # 默认启用

pl = None  # PipeLine 实例（如果使用PipeLine模式）

# 安全的 PipeLine 显示函数
def safe_show_image(pipeline, max_retries=3):
    """安全地调用 PipeLine 的 show_image，带重试机制"""
    if pipeline is None or pipeline.osd_img is None:
        return False

    for i in range(max_retries):
        try:
            pipeline.show_image()
            return True
        except Exception as e:
            if i < max_retries - 1:
                time.sleep_ms(10)
            else:
                logger.warning("show_image failed after {} retries: {}".format(max_retries, e))
                return False
    return False

# 关键点颜色
KPS_COLORS = [
    (255, 128, 0), (255, 153, 51), (255, 178, 102), (230, 230, 0), (255, 153, 204),
    (0, 191, 255), (255, 102, 51), (0, 255, 0), (255, 128, 0), (255, 0, 0),
    (0, 255, 0), (255, 0, 0), (0, 191, 255), (255, 102, 51), (0, 255, 0),
    (255, 0, 0), (0, 191, 255)
]

# 骨骼颜色
LIMB_COLORS = [
    (0, 255, 0), (0, 255, 0), (0, 255, 0), (0, 255, 0), (0, 255, 0),
    (255, 102, 51), (255, 102, 51), (255, 102, 51), (255, 102, 51), (255, 102, 51),
    (255, 102, 51), (255, 102, 51), (0, 255, 0), (0, 255, 0), (255, 51, 51),
    (255, 51, 51), (255, 51, 51), (255, 51, 51), (255, 51, 51)
]

# 骨骼连接
SKELETON = [
    (16, 14), (14, 12), (17, 15), (15, 13), (12, 13),
    (6, 12), (7, 13), (6, 7), (6, 8), (7, 9),
    (8, 10), (9, 11), (2, 3), (1, 2), (1, 3),
    (2, 4), (3, 5), (4, 6), (5, 7)
]

def get_keypoints_from_image(img):
    """
    从图像获取人体关键点

    支持两种方式：
    1. 模拟数据（测试用）
    2. 真实模型（需要 yolov8n-pose.kmodel）

    Args:
        img: 摄像头图像

    Returns:
        list: 17个关键点 [(x, y, score), ...] 或 None
    """
    global keypoint_detector

    if SIMULATE_KEYPOINTS:
        # 模拟数据：返回一个躺在床上的人的关键点
        # 这些坐标基于640x480分辨率
        return [
            (320, 250, 0.9),   # 鼻子
            (310, 240, 0.8),   # 左眼
            (330, 240, 0.8),   # 右眼
            (300, 230, 0.7),   # 左耳
            (340, 230, 0.7),   # 右耳
            (280, 280, 0.9),   # 左肩
            (360, 280, 0.9),   # 右肩
            (260, 320, 0.8),   # 左肘
            (380, 320, 0.8),   # 右肘
            (240, 360, 0.7),   # 左手腕
            (400, 360, 0.7),   # 右手腕
            (290, 350, 0.9),   # 左髋
            (350, 350, 0.9),   # 右髋
            (280, 400, 0.8),   # 左膝
            (360, 400, 0.8),   # 右膝
            (270, 450, 0.7),   # 左脚踝
            (370, 450, 0.7),   # 右脚踝
        ]

    # 使用真实关键点检测模型
    if keypoint_detector is not None and img is not None:
        try:
            # 使用 PersonKeyPointApp 进行检测
            res = keypoint_detector.run(img)
            if res and res[0]:
                # 提取第一个人的关键点
                kpses = res[1]
                person_idx = 0

                keypoints = []
                for k in range(17):
                    x = kpses[person_idx][k][0]
                    y = kpses[person_idx][k][1]
                    score = kpses[person_idx][k][2]
                    keypoints.append((x, y, score))

                return keypoints
        except Exception as e:
            logger.error("关键点检测错误: {}".format(e))

    return None


def init_keypoint_detector():
    """
    初始化关键点检测模型

    使用 apps/ai_body/person_keypoint_det_core 中的 PersonKeyPointApp
    """
    global keypoint_detector

    if SIMULATE_KEYPOINTS:
        logger.info("使用模拟关键点数据")
        return False

    try:
        from apps.ai_body.person_keypoint_det_core.person_keypoint_detect import PersonKeyPointApp

        keypoint_detector = PersonKeyPointApp(
            kmodel_path="/sdcard/kmodel/yolov8n-pose.kmodel",
            model_input_size=[320, 320],
            confidence_threshold=0.2,
            nms_threshold=0.5,
            rgb888p_size=[WIDTH, HEIGHT],
            display_size=[WIDTH, HEIGHT],
            debug_mode=0
        )
        keypoint_detector.config_preprocess()

        logger.info("✓ 关键点检测模型初始化成功")
        return True

    except Exception as e:
        logger.error("✗ 关键点检测模型初始化失败: {}".format(e))
        logger.info("将使用模拟关键点数据")
        return False


def draw_bed_region_on_image(img):
    """
    在图像上绘制预定义床区域和危险区域

    Args:
        img: 图像对象
    """
    if img is None:
        return

    try:
        bed = BED_REGION
        rt = FALL_RISK_THRESHOLD

        if SHOW_BED_REGION:
            img.draw_rectangle(
                bed["x_min"], bed["y_min"],
                bed["x_max"] - bed["x_min"],
                bed["y_max"] - bed["y_min"],
                color=(0, 255, 0), thickness=2
            )
            img.draw_string(
                bed["x_min"], bed["y_min"] - 20,
                "BED",
                color=(0, 255, 0), scale=1
            )

        if SHOW_RISK_ZONE:
            inner_x_min = bed["x_min"] + rt
            inner_x_max = bed["x_max"] - rt
            inner_y_min = bed["y_min"] + rt
            inner_y_max = bed["y_max"] - rt

            _draw_dashed_line(img, inner_x_min, inner_y_min, inner_x_max, inner_y_min, (255, 255, 0))
            _draw_dashed_line(img, inner_x_min, inner_y_max, inner_x_max, inner_y_max, (255, 255, 0))
            _draw_dashed_line(img, inner_x_min, inner_y_min, inner_x_min, inner_y_max, (255, 255, 0))
            _draw_dashed_line(img, inner_x_max, inner_y_min, inner_x_max, inner_y_max, (255, 255, 0))

            img.draw_string(
                inner_x_min, inner_y_min - 15,
                "RISK",
                color=(255, 255, 0), scale=1
            )

    except Exception as e:
        logger.warning("绘制床区域错误: {}".format(e))


def _draw_dashed_line(img, x1, y1, x2, y2, color, dash_length=10):
    """绘制虚线"""
    try:
        dx = x2 - x1
        dy = y2 - y1
        length = (dx ** 2 + dy ** 2) ** 0.5

        if length == 0:
            return

        dashes = int(length / (dash_length * 2))

        for i in range(dashes):
            start_x = int(x1 + dx * i * 2 * dash_length / length)
            start_y = int(y1 + dy * i * 2 * dash_length / length)
            end_x = int(x1 + dx * (i * 2 + 1) * dash_length / length)
            end_y = int(y1 + dy * (i * 2 + 1) * dash_length / length)

            img.draw_line(start_x, start_y, end_x, end_y, color=color, thickness=1)
    except:
        pass


def draw_bed_region_on_osd(osd_img):
    """在OSD层绘制床区域（PipeLine模式）"""
    if osd_img is None:
        return

    try:
        bed = BED_REGION
        rt = FALL_RISK_THRESHOLD

        # 半透明绿色填充
        bed_w = bed["x_max"] - bed["x_min"]
        bed_h = bed["y_max"] - bed["y_min"]

        # 绘制半透明填充（使用RGB格式）
        for i in range(0, bed_h, 4):
            osd_img.draw_line(bed["x_min"], bed["y_min"] + i,
                             bed["x_max"], bed["y_min"] + i,
                             color=(0, 255, 0), thickness=1)

        # 边框（使用RGB格式）
        osd_img.draw_rectangle(bed["x_min"], bed["y_min"], bed_w, bed_h,
                              color=(0, 255, 0), thickness=3)

        # 标签背景（使用RGB格式）
        osd_img.draw_rectangle(bed["x_min"], bed["y_min"] - 25, 100, 25,
                              color=(0, 255, 0), thickness=-1)
        osd_img.draw_string_advanced(bed["x_min"] + 5, bed["y_min"] - 22, 18,
                                    " BED AREA ", color=(255, 255, 255))

        # 危险区域（黄色虚线，使用RGB格式）
        inner_x_min = bed["x_min"] + rt
        inner_x_max = bed["x_max"] - rt
        inner_y_min = bed["y_min"] + rt
        inner_y_max = bed["y_max"] - rt

        dash = 10
        for x in range(inner_x_min, inner_x_max, dash * 2):
            osd_img.draw_line(x, inner_y_min, min(x + dash, inner_x_max), inner_y_min,
                             color=(255, 255, 0), thickness=2)
            osd_img.draw_line(x, inner_y_max, min(x + dash, inner_x_max), inner_y_max,
                             color=(255, 255, 0), thickness=2)

        for y in range(inner_y_min, inner_y_max, dash * 2):
            osd_img.draw_line(inner_x_min, y, inner_x_min, min(y + dash, inner_y_max),
                             color=(255, 255, 0), thickness=2)
            osd_img.draw_line(inner_x_max, y, inner_x_max, min(y + dash, inner_y_max),
                             color=(255, 255, 0), thickness=2)

    except Exception as e:
        logger.warning("Draw bed region on OSD error: {}".format(e))


def draw_keypoints_on_osd(osd_img, keypoints):
    """在OSD层绘制关键点和骨骼（PipeLine模式）"""
    if osd_img is None or not keypoints:
        return

    try:
        # 绘制关键点
        for k in range(17):
            if k < len(keypoints):
                kp = keypoints[k]
                if len(kp) >= 3 and kp[2] > 0.0:
                    kps_x = round(kp[0])
                    kps_y = round(kp[1])
                    kps_s = kp[2]

                    # 坐标转换
                    kps_x1 = int(float(kps_x) * WIDTH // WIDTH)
                    kps_y1 = int(float(kps_y) * HEIGHT // HEIGHT)

                    if kps_s > 0:
                        color = KPS_COLORS[k] if k < len(KPS_COLORS) else (255, 255, 255)
                        # 使用RGB格式
                        if len(color) == 4:
                            color = (color[0], color[1], color[2])
                        osd_img.draw_circle(kps_x1, kps_y1, 5, color, 4)

        # 绘制骨骼
        for k, ske in enumerate(SKELETON):
            idx1, idx2 = ske[0] - 1, ske[1] - 1
            if idx1 < len(keypoints) and idx2 < len(keypoints):
                kp1, kp2 = keypoints[idx1], keypoints[idx2]
                if len(kp1) >= 3 and len(kp2) >= 3:
                    if kp1[2] > 0.0 and kp2[2] > 0.0:
                        pos1_x = round(kp1[0])
                        pos1_y = round(kp1[1])
                        pos1_x_ = int(float(pos1_x) * WIDTH // WIDTH)
                        pos1_y_ = int(float(pos1_y) * HEIGHT // HEIGHT)

                        pos2_x = round(kp2[0])
                        pos2_y = round(kp2[1])
                        pos2_x_ = int(float(pos2_x) * WIDTH // WIDTH)
                        pos2_y_ = int(float(pos2_y) * HEIGHT // HEIGHT)

                        color = LIMB_COLORS[k] if k < len(LIMB_COLORS) else (0, 255, 0)
                        # 使用RGB格式
                        if len(color) == 4:
                            color = (color[0], color[1], color[2])
                        osd_img.draw_line(pos1_x_, pos1_y_, pos2_x_, pos2_y_, color, 4)
    except Exception as e:
        logger.warning("Draw keypoints on OSD error: {}".format(e))


def draw_keypoints_on_osd_from_kpses(osd_img, kpses, person_idx=0):
    """在OSD层绘制关键点（使用官方例程的原始kpses格式）"""
    if osd_img is None or not kpses:
        return

    try:
        # 绘制关键点
        for k in range(17):
            kps_x = round(kpses[person_idx][k][0])
            kps_y = round(kpses[person_idx][k][1])
            kps_s = kpses[person_idx][k][2]

            # 坐标转换
            kps_x1 = int(float(kps_x) * WIDTH // WIDTH)
            kps_y1 = int(float(kps_y) * HEIGHT // HEIGHT)

            if kps_s > 0:
                color = KPS_COLORS[k] if k < len(KPS_COLORS) else (255, 255, 255)
                # 使用RGB格式
                if len(color) == 4:
                    color = (color[0], color[1], color[2])
                osd_img.draw_circle(kps_x1, kps_y1, 5, color, 4)

        # 绘制骨骼
        for k, ske in enumerate(SKELETON):
            pos1_x = round(kpses[person_idx][ske[0]-1][0])
            pos1_y = round(kpses[person_idx][ske[0]-1][1])
            pos1_x_ = int(float(pos1_x) * WIDTH // WIDTH)
            pos1_y_ = int(float(pos1_y) * HEIGHT // HEIGHT)

            pos2_x = round(kpses[person_idx][ske[1]-1][0])
            pos2_y = round(kpses[person_idx][ske[1]-1][1])
            pos2_x_ = int(float(pos2_x) * WIDTH // WIDTH)
            pos2_y_ = int(float(pos2_y) * HEIGHT // HEIGHT)

            pos1_s = kpses[person_idx][ske[0]-1][2]
            pos2_s = kpses[person_idx][ske[1]-1][2]

            if pos1_s > 0.0 and pos2_s > 0.0:
                color = LIMB_COLORS[k] if k < len(LIMB_COLORS) else (0, 255, 0)
                # 使用RGB格式
                if len(color) == 4:
                    color = (color[0], color[1], color[2])
                osd_img.draw_line(pos1_x_, pos1_y_, pos2_x_, pos2_y_, color, 4)
    except Exception as e:
        logger.warning("Draw keypoints from kpses error: {}".format(e))


def draw_fall_info_on_osd(osd_img, result, pose, edge_info=None):
    """在OSD层绘制跌倒信息（PipeLine模式）"""
    if osd_img is None:
        return

    try:
        # 使用RGB格式
        colors = {"SAFE": (0, 255, 0), "WARNING": (255, 255, 0),
                 "FALL": (255, 0, 0), "FALL_CONFIRMED": (255, 0, 0),
                 "UNKNOWN": (128, 128, 128)}
        color = colors.get(result, (255, 255, 255))

        # 背景
        osd_img.draw_rectangle(5, 5, 200, 130, color=(0, 0, 0), thickness=-1)
        osd_img.draw_rectangle(5, 5, 200, 130, color=color, thickness=2)

        # 结果
        osd_img.draw_string_advanced(10, 10, 20, "Result: {}".format(result), color=color)

        # 姿态
        if pose:
            osd_img.draw_string_advanced(10, 35, 14,
                "Posture: {}".format(pose.get("posture", "unknown")),
                color=(255, 255, 255))
            osd_img.draw_string_advanced(10, 55, 14,
                "Angle: {:.1f}".format(pose.get("body_angle", 0)),
                color=(255, 255, 255))

        # 边缘信息（V3特有）
        if edge_info:
            score = edge_info.get("fall_risk_score", 0)
            score_color = (0, 255, 0) if score < 30 else (255, 255, 0) if score < 70 else (255, 0, 0)
            osd_img.draw_string_advanced(10, 75, 14, "Risk: {}".format(score), color=score_color)

            position = edge_info.get("position", "unknown")
            osd_img.draw_string_advanced(10, 95, 14, "Pos: {}".format(position), color=(255, 255, 255))

            closest_edge = edge_info.get("closest_edge")
            if closest_edge:
                osd_img.draw_string_advanced(10, 115, 14,
                    "Edge: {}".format(closest_edge), color=(255, 255, 0))
    except Exception as e:
        logger.warning("Draw fall info on OSD error: {}".format(e))


def log_startup():
    """打印启动信息"""
    logger.info("=" * 50)
    logger.info("K230 IoT Engineering System Starting")
    logger.info("=" * 50)
    logger.info("WiFi SSID: {}".format(WIFI_SSID))
    logger.info("MQTT Broker: {}:{}".format(MQTT_BROKER, MQTT_PORT))
    logger.info("Device ID: {}".format(DEVICE_ID))
    logger.info("=" * 50)


def execute_cloud_command(command, params):
    """
    执行云平台同步命令

    支持的命令:
    - upload_image: 上传图片
    - set_motor: 设置电机角度
    - set_motor_all: 设置所有电机角度
    - get_status: 获取设备状态
    - control_camera: 控制摄像头

    Args:
        command: 命令名称
        params: 命令参数

    Returns:
        dict: 命令执行结果
    """
    global motor1_target, motor2_target, motor3_target

    logger.info("执行命令: {}".format(command))
    logger.info("命令参数: {}".format(params))

    try:
        if command == "upload_image":
            img = camera_manager.get_frame_safe()

            if img is None:
                logger.error("✗ 无法采集图像")
                return {"success": False, "error": "无法采集图像"}

            # 压缩图片为 JPEG bytes
            img_bytes = compress_image_to_bytes(img, quality=50)
            if img_bytes is None:
                logger.error("✗ 图片压缩失败")
                return {"success": False, "error": "图片压缩失败"}

            if FILE_UPLOAD_ENABLED:
                fid = upload_image_to_onenet(img_bytes)
                if fid:
                    logger.info("✓ 图片上传成功，文件ID: {}".format(fid))
                    return {"success": True, "file_id": fid}
                else:
                    logger.error("✗ 图片上传失败")
                    return {"success": False, "error": "图片上传失败"}
            else:
                upload_image(img_bytes, target="onenet", property_name="cmd_upload_image")
                return {"success": True, "method": "mqtt"}

        elif command == "set_motor":
            motor_num = params.get("motor", 1)
            angle = params.get("angle", 0)

            if motor_num == 1:
                motor1_target = int(angle)
            elif motor_num == 2:
                motor2_target = int(angle)
            elif motor_num == 3:
                motor3_target = int(angle)

            send_motor_angles(motor1_target, motor2_target, motor3_target)
            logger.info("✓ 电机{}目标角度设置为: {}".format(motor_num, angle))

            return {
                "success": True,
                "motor": motor_num,
                "angle": angle,
                "target_angles": {
                    "motor1": motor1_target,
                    "motor2": motor2_target,
                    "motor3": motor3_target
                }
            }

        elif command == "set_motor_all":
            angles = params.get("angles", {})
            motor1_target = int(angles.get("motor1", motor1_target))
            motor2_target = int(angles.get("motor2", motor2_target))
            motor3_target = int(angles.get("motor3", motor3_target))

            send_motor_angles(motor1_target, motor2_target, motor3_target)
            logger.info("✓ 所有电机目标角度已更新")

            return {
                "success": True,
                "target_angles": {
                    "motor1": motor1_target,
                    "motor2": motor2_target,
                    "motor3": motor3_target
                }
            }

        elif command == "get_status":
            return {
                "success": True,
                "status": {
                    "motor1_angle": motor1_angle,      # 实际角度
                    "motor2_angle": motor2_angle,      # 实际角度
                    "motor3_angle": motor3_angle,      # 实际角度
                    "motor1_target": motor1_target,    # 目标角度
                    "motor2_target": motor2_target,    # 目标角度
                    "motor3_target": motor3_target,    # 目标角度
                    "stm32_sensor": stm32_sensor_value,
                    "wifi_signal": get_signal_strength() or 0,
                    "red_detected": red_detected
                }
            }

        elif command == "control_camera":
            action = params.get("action", "")
            if action == "start":
                start_camera()
                return {"success": True, "action": "start"}
            elif action == "stop":
                stop_camera()
                return {"success": True, "action": "stop"}
            else:
                return {"success": False, "error": "未知操作: {}".format(action)}

        else:
            logger.warning("⚠️ 未知命令: {}".format(command))
            return {"success": False, "error": "未知命令: {}".format(command)}

    except Exception as e:
        logger.error("❌ 命令执行失败: {}".format(e))
        return {"success": False, "error": str(e)}


# 注意：MQTT命令下发已禁用
# 以下函数保留但不再使用，所有控制通过物模型属性下发处理
# def on_mqtt_command_message(topic, message):
#     """
#     [已禁用] 处理OneNET同步命令下发 (synccmds)
#
#     当前使用物模型属性下发替代命令下发
#     请通过 thing/property/set 主题下发属性
#     """
#     pass

# 保留函数定义但添加禁用标记，防止其他代码引用时报错
def on_mqtt_command_message(topic, message):
    """
    [已禁用] MQTT命令下发处理函数

    说明：
    - 当前设备使用物模型协议
    - 所有控制命令通过属性下发（thing/property/set）处理
    - 如需使用命令下发，请切换到数据流协议设备

    Args:
        topic: MQTT主题
        message: 消息内容
    """
    logger.warning("⚠️ MQTT命令下发已禁用，收到命令被忽略: topic={}".format(topic))
    logger.info("ℹ️ 请使用物模型属性下发替代，订阅主题: $sys/{}/{}/thing/property/set".format(PRODUCT_ID, DEVICE_ID))


def on_mqtt_control_message(topic, message):
    """处理来自云平台的控制命令（物模型属性下发）"""
    global motor1_target, motor2_target, motor3_target

    logger.info("Control message received: {}".format(message))

    try:
        if isinstance(message, dict):
            msg_id = message.get("id", "")
            params = message.get("params", {})

            for key, value in params.items():
                logger.info("Parameter {}: {}".format(key, value))

                if key == "upload_image" and value:
                    logger.info("Cloud requested image upload")
                    try:
                        img = camera_manager.get_frame_safe()

                        if img is None:
                            logger.error("✗ 无法采集图像，摄像头可能未正常工作")
                            logger.info("尝试重新启动摄像头...")
                            camera_manager.stop_camera()
                            time.sleep_ms(100)
                            camera_manager.start_camera()
                            time.sleep_ms(100)
                        else:
                            logger.info("✓ 成功采集图像")

                        img = camera_manager.get_frame_safe()

                        if img:
                            # 压缩图片为 JPEG bytes
                            img_bytes = compress_image_to_bytes(img, quality=50)
                            if img_bytes is None:
                                logger.error("✗ 图片压缩失败")
                                return

                            if FILE_UPLOAD_ENABLED:
                                logger.info("使用OneNET文件上传API上传图片...")
                                fid = upload_image_to_onenet(img_bytes)
                                if fid:
                                    logger.info("✓ 图片上传成功，文件ID: {}".format(fid))

                                    logger.info("发送文件ID到OneNET...")
                                    result = send_property(
                                        MQTT_TOPIC_PUB,
                                        "cloud_trigger_image",
                                        fid
                                    )
                                    if result:
                                        logger.info("✓ 文件ID发送成功: {}".format(fid))
                                    else:
                                        logger.error("✗ 文件ID发送失败")
                                else:
                                    logger.error("✗ 图片上传失败")
                            else:
                                logger.info("文件上传未启用，使用MQTT上传...")
                                upload_image(img_bytes, target="onenet", property_name="cloud_trigger_image")
                        else:
                            logger.error("✗ 无法获取图像")

                    except Exception as e:
                        logger.error("Failed to upload image on cloud request: {}".format(e))

                elif key == "camera_control":
                    if value == 1 or value == "start":
                        start_camera()
                    else:
                        stop_camera()

                elif key == "motor1_angle":
                    motor1_target = int(value)
                    logger.info("📤 云平台下发motor1_angle目标值: {}".format(motor1_target))
                    try:
                        # 使用目标角度发送到STM32
                        send_motor_angles(motor1_target, motor2_target, motor3_target)
                        logger.info("✓ 目标角度已发送到STM32")
                    except Exception as e:
                        logger.error("✗ 发送到STM32失败: {}".format(e))

                elif key == "motor2_angle":
                    motor2_target = int(value)
                    logger.info("📤 云平台下发motor2_angle目标值: {}".format(motor2_target))
                    try:
                        send_motor_angles(motor1_target, motor2_target, motor3_target)
                        logger.info("✓ 目标角度已发送到STM32")
                    except Exception as e:
                        logger.error("✗ 发送到STM32失败: {}".format(e))

                elif key == "motor3_angle":
                    motor3_target = int(value)
                    logger.info("📤 云平台下发motor3_angle目标值: {}".format(motor3_target))
                    try:
                        send_motor_angles(motor1_target, motor2_target, motor3_target)
                        logger.info("✓ 目标角度已发送到STM32")
                    except Exception as e:
                        logger.error("✗ 发送到STM32失败: {}".format(e))

                elif key == "motor_all_angles":
                    try:
                        if isinstance(value, dict):
                            motor1_target = int(value.get("motor1", motor1_target))
                            motor2_target = int(value.get("motor2", motor2_target))
                            motor3_target = int(value.get("motor3", motor3_target))
                            logger.info("📤 云平台下发所有电机目标角度: motor1={}, motor2={}, motor3={}".format(
                                motor1_target, motor2_target, motor3_target))
                            # 使用目标角度发送到STM32
                            send_motor_angles(motor1_target, motor2_target, motor3_target)
                            logger.info("✓ 目标角度已发送到STM32")
                    except Exception as e:
                        logger.error("✗ 发送到STM32失败: {}".format(e))
        else:
            logger.warning("Unexpected message format: {}".format(message))
    except Exception as e:
        logger.error("Error processing control message: {}".format(e))


def process_serial_data():
    """处理串口数据 - 在主循环中频繁调用"""
    try:
        process_packets()
    except Exception as e:
        logger.error("Error processing serial packets: {}".format(e))


def on_serial_data_received(packet):
    """处理来自STM32的串口数据"""
    logger.info("Serial data received: type={}, data={}".format(packet.cmd_type, packet.data))

    global motor1_angle, motor2_angle, motor3_angle, motor1_target, motor2_target, motor3_target, stm32_sensor_value

    try:
        if packet.cmd_type == "SENSOR":
            sensor_value = packet.data.get("value", 0)
            stm32_sensor_value = sensor_value
            logger.info("📡 Sensor value from STM32: {}".format(sensor_value))

            send_property(
                MQTT_TOPIC_PUB,
                "stm32_sensor",
                sensor_value
            )

        elif packet.cmd_type == "MOTOR_ANGLES":
            # 只更新实际角度，不更新目标角度
            old_motor1 = motor1_angle
            old_motor2 = motor2_angle
            old_motor3 = motor3_angle

            motor1_angle = packet.data.get("motor1", motor1_angle)
            motor2_angle = packet.data.get("motor2", motor2_angle)
            motor3_angle = packet.data.get("motor3", motor3_angle)

            logger.info("📡 STM32反馈实际角度: motor1={}, motor2={}, motor3={}".format(
                motor1_angle, motor2_angle, motor3_angle))

            # 立即上报到云平台（确保实时性）
            try:
                send_property(MQTT_TOPIC_PUB, "motor1_angle", motor1_angle)
                send_property(MQTT_TOPIC_PUB, "motor2_angle", motor2_angle)
                send_property(MQTT_TOPIC_PUB, "motor3_angle", motor3_angle)
                logger.info("✓ 实际角度已上报到云平台: [{}, {}, {}]".format(
                    motor1_angle, motor2_angle, motor3_angle))
            except Exception as e:
                logger.error("❌ 上报实际角度失败: {}".format(e))

            # 检查实际角度与目标角度是否一致
            if abs(motor1_angle - motor1_target) > 2 or \
               abs(motor2_angle - motor2_target) > 2 or \
               abs(motor3_angle - motor3_target) > 2:
                logger.info("⚠️ 实际角度与目标角度不一致: 目标=[{},{},{}], 实际=[{},{},{}]".format(
                    motor1_target, motor2_target, motor3_target,
                    motor1_angle, motor2_angle, motor3_angle))

        elif packet.cmd_type == "UPLOAD_IMAGE":
            logger.info("📷 STM32 requested image upload")
            try:
                img = camera_manager.get_frame_safe()

                if img is None:
                    logger.error("✗ 无法采集图像，摄像头可能未正常工作")
                    logger.error("请检查摄像头是否已正确初始化")

                    logger.info("尝试重新启动摄像头...")
                    camera_manager.stop_camera()
                    time.sleep_ms(100)
                    camera_manager.start_camera()
                    time.sleep_ms(100)

                    img = camera_manager.get_frame_safe()
                    if img is None:
                        logger.error("✗ 重新启动后仍然无法采集图像")
                    else:
                        logger.info("✓ 重新启动后成功采集图像")
                else:
                    # 压缩图片为 JPEG bytes
                    img_bytes = compress_image_to_bytes(img, quality=50)
                    if img_bytes is None:
                        logger.error("✗ 图片压缩失败")
                        return

                    if FILE_UPLOAD_ENABLED:
                        logger.info("使用OneNET文件上传API上传图片...")
                        fid = upload_image_to_onenet(img_bytes)
                        if fid:
                            logger.info("✓ 图片上传成功，文件ID: {}".format(fid))

                            logger.info("发送文件ID到OneNET...")
                            result = send_property(
                                MQTT_TOPIC_PUB,
                                "stm32_trigger_image",
                                fid
                            )
                            if result:
                                logger.info("✓ 文件ID发送成功: {}".format(fid))
                            else:
                                logger.error("✗ 文件ID发送失败")
                        else:
                            logger.error("✗ 图片上传失败")
                    else:
                        logger.info("文件上传未启用，使用MQTT上传...")
                        upload_image(img_bytes, target="onenet", property_name="stm32_trigger_image")

            except Exception as e:
                logger.error("Failed to upload image on STM32 request: {}".format(e))

        elif packet.cmd_type == "test" or packet.cmd_type == "TEST":
            test_value = packet.data.get("value", "no_value")
            logger.info("✅ Test command received: value={}".format(test_value))

            logger.info("准备发送到OneNET: stm32_test = {}".format(test_value))
            result = send_property(
                MQTT_TOPIC_PUB,
                "stm32_test",
                test_value
            )
            if result:
                logger.info("✓ 成功发送到OneNET: stm32_test = {}".format(test_value))
            else:
                logger.error("✗ 发送到OneNET失败: stm32_test = {}".format(test_value))

        else:
            logger.warning("⚠️ Unknown command from STM32: {}".format(packet.cmd_type))

    except Exception as e:
        logger.error("Error processing serial data: {}".format(e))


def init_system():
    """初始化整个系统"""

    log_startup()

    set_state(SYS_INIT)
    logger.info("System state: SYS_INIT")

    set_state(SYS_WIFI)
    logger.info("System state: SYS_WIFI")
    try:
        logger.info("Connecting to WiFi: {}...".format(WIFI_SSID))
        if wifi_connect(WIFI_SSID, WIFI_PASSWORD):
            logger.info("✓ WiFi connected")
            sync_time()
        else:
            logger.error("✗ WiFi connection failed")
            set_state(SYS_ERROR)
            return False
    except Exception as e:
        logger.error("✗ WiFi connection exception: {}".format(e))
        set_state(SYS_ERROR)
        return False

    # 初始化显示和摄像头（仅在非 PipeLine 模式下）
    if not USE_PIPELINE_DISPLAY:
        try:
            logger.info("Initializing display...")
            display_init(WIDTH, HEIGHT)
            logger.info("✓ Display initialized")
        except Exception as e:
            logger.error("✗ Display initialization failed: {}".format(e))
            set_state(SYS_ERROR)
            return False

        try:
            logger.info("Initializing camera...")
            camera_init(WIDTH, HEIGHT)
            logger.info("✓ Camera configured")
        except Exception as e:
            logger.error("✗ Camera initialization failed: {}".format(e))
            set_state(SYS_ERROR)
            return False

        try:
            logger.info("Starting camera...")
            start_camera()
            logger.info("✓ Camera started")
        except Exception as e:
            logger.error("✗ Camera start failed: {}".format(e))
            set_state(SYS_ERROR)
            return False
    else:
        logger.info("PipeLine mode enabled, skipping traditional display/camera init")

    try:
        logger.info("Initializing serial port...")
        if serial_init(UART_BAUDRATE):
            logger.info("✓ Serial port initialized")
            register_callback("SENSOR", on_serial_data_received)
            register_callback("MOTOR_ANGLES", on_serial_data_received)
            register_callback("UPLOAD_IMAGE", on_serial_data_received)
            register_callback("test", on_serial_data_received)
            register_callback("TEST", on_serial_data_received)
        else:
            logger.warning("Serial port initialization returned False, but continuing...")
    except Exception as e:
        logger.error("Serial initialization error: {}".format(e))
        logger.warning("Continuing without serial support...")

    set_state(SYS_MQTT)
    logger.info("System state: SYS_MQTT")
    try:
        logger.info("Connecting to MQTT: {}:{}...".format(MQTT_BROKER, MQTT_PORT))
        mqtt_connect(
            DEVICE_ID,
            MQTT_BROKER,
            MQTT_PORT,
            PRODUCT_ID,
            DEVICE_KEY,
            KEEPALIVE
        )
        logger.info("✓ MQTT connected")

        from mqtt_manager import mqtt_client
        init_upload_manager(mqtt_client, DEVICE_ID, PRODUCT_ID)

        if FILE_UPLOAD_ENABLED:
            logger.info("Initializing file upload manager...")
            if init_file_upload_manager(PRODUCT_ID, DEVICE_ID, ONENET_API_TOKEN):
                logger.info("✓ File upload manager initialized")
            else:
                logger.warning("File upload manager initialization failed, continuing...")

        # 订阅物模型属性下发主题（用于接收云平台下发的属性设置）
        control_topic = "$sys/{}/{}/thing/property/set".format(PRODUCT_ID, DEVICE_ID)
        mqtt_subscribe(control_topic)
        register_message_callback(control_topic, on_mqtt_control_message)
        logger.info("✓ 已订阅属性下发主题: {}".format(control_topic))

        # 注意：MQTT命令下发已禁用，仅使用物模型属性下发
        # 所有控制命令通过属性下发（thing/property/set）处理
        logger.info("ℹ️ 当前使用物模型协议属性下发，MQTT命令下发已禁用")

        # 打印当前所有订阅的主题（调试用）
        logger.info("=" * 50)
        logger.info("当前MQTT订阅状态:")
        logger.info("  属性下发: {}".format(control_topic))
        logger.info("  设备ID: {}".format(DEVICE_ID))
        logger.info("  设备名称: {}".format(DEVICE_NAME))
        logger.info("  协议类型: 物模型协议")
        logger.info("  命令下发: 已禁用")
        logger.info("=" * 50)

    except Exception as e:
        logger.error("✗ MQTT connection failed: {}".format(e))
        set_state(SYS_ERROR)
        return False

    # 初始化关键点检测模型（用于跌倒检测）
    global keypoint_detector
    keypoint_detector = None

    if FALL_DETECTION_ENABLED and not SIMULATE_KEYPOINTS:
        try:
            logger.info("Initializing keypoint detection model...")
            try:
                sys.path.append('/sdcard/apps/ai_body/person_keypoint_det_core')
                from person_keypoint_detect import PersonKeyPointApp

                # 初始化关键点检测器
                keypoint_detector = PersonKeyPointApp(
                    kmodel_path="/sdcard/kmodel/yolov8n-pose.kmodel",
                    model_input_size=[320, 320],
                    confidence_threshold=0.2,
                    nms_threshold=0.5,
                    rgb888p_size=[WIDTH, HEIGHT],
                    display_size=[WIDTH, HEIGHT],
                    debug_mode=0
                )
                keypoint_detector.config_preprocess()
                logger.info("✓ Keypoint detection model loaded (PersonKeyPointApp)")
            except Exception as e:
                logger.warning("Failed to load PersonKeyPointApp: {}".format(e))
                logger.info("Will use simulated keypoints for testing")
                keypoint_detector = None
        except Exception as e:
            logger.error("Keypoint detector initialization error: {}".format(e))
            keypoint_detector = None
    elif SIMULATE_KEYPOINTS:
        logger.info("Using simulated keypoints (SIMULATE_KEYPOINTS=True)")

    try:
        logger.info("Initializing color detector...")
        if COLOR_DETECTION_ENABLED:
            if init_color_detector():
                logger.info("✓ Color detector initialized")
            else:
                logger.warning("Color detector initialization failed, continuing...")
        else:
            logger.info("Color detection disabled in config")
    except Exception as e:
        logger.error("Color detector initialization error: {}".format(e))
        logger.warning("Continuing without color detection...")

    try:
        logger.info("Sending initialization message...")
        send_property(MQTT_TOPIC_PUB, "system_status", "initialized")
        send_property(MQTT_TOPIC_PUB, "test", 20)

        # 上报跌倒检测状态
        if FALL_DETECTION_ENABLED:
            send_property(MQTT_TOPIC_PUB, "fall_detection_enabled", True)
            send_property(MQTT_TOPIC_PUB, "fall_detection_status", "initialized")

        logger.info("✓ Initialization message sent")
    except Exception as e:
        logger.error("✗ Failed to send initialization message: {}".format(e))

    set_state(SYS_RUN)
    logger.info("System state: SYS_RUN")
    logger.info("=" * 50)
    logger.info("System initialization complete!")
    logger.info("=" * 50)

    return True


def main_loop():
    """主循环 - 处理视频流、MQTT消息和串口数据"""
    global key_state, red_detected, red_detected_image_id, last_red_detected_time
    global fall_detected, fall_detected_image_id, last_fall_detect_time, fall_detector, fall_visualizer

    frame_count = 0
    pipeline_fail_count = 0  # PipeLine 获取帧失败计数
    MAX_PIPELINE_FAIL = 10   # 最大允许失败次数
    last_status_time = time.ticks_ms()
    last_wifi_check_time = time.ticks_ms()
    last_mqtt_check_time = time.ticks_ms()

    STATUS_INTERVAL = 3000
    WIFI_CHECK_INTERVAL = 5000
    MQTT_CHECK_INTERVAL = 5000

    # 初始化关键点检测模型
    if not SIMULATE_KEYPOINTS:
        init_keypoint_detector()

    # 初始化 PipeLine（如果使用PipeLine显示模式）
    global pl, USE_PIPELINE_DISPLAY
    if USE_PIPELINE_DISPLAY:
        try:
            logger.info("Initializing PipeLine display...")
            from libs.PipeLine import PipeLine

            # 初始化 PipeLine
            # 使用 config.py 中的 PipeLine 分辨率配置
            rgb888p_size = [WIDTH, HEIGHT]
            display_size = [WIDTH, HEIGHT]
            try:
                import config
                if hasattr(config, 'PIPELINE_RGB888P_SIZE'):
                    rgb888p_size = config.PIPELINE_RGB888P_SIZE
                    logger.info("Using PIPELINE_RGB888P_SIZE from config: {}".format(rgb888p_size))
                if hasattr(config, 'PIPELINE_DISPLAY_SIZE'):
                    display_size = config.PIPELINE_DISPLAY_SIZE
                    logger.info("Using PIPELINE_DISPLAY_SIZE from config: {}".format(display_size))
            except Exception as e:
                logger.warning("Failed to load PipeLine config: {}".format(e))

            logger.info("Creating PipeLine with rgb888p_size: {}, display_size: {}".format(
                rgb888p_size, display_size))
            pl = PipeLine(
                rgb888p_size=rgb888p_size,
                display_size=display_size,
                display_mode="lcd",
                debug_mode=0
            )
            logger.info("PipeLine object created, calling create()...")
            pl.create()
            logger.info("✓ PipeLine initialized (display size: {}x{})".format(
                pl.display_size[0], pl.display_size[1]))

            # 测试 PipeLine 获取帧
            logger.info("Testing PipeLine frame capture...")
            test_img = None
            for i in range(3):  # 尝试3次
                test_img = pl.get_frame()
                if test_img is not None:
                    logger.info("✓ PipeLine frame capture test passed (attempt {})".format(i+1))
                    logger.info("  Frame type: {}".format(type(test_img)))
                    if hasattr(test_img, 'shape'):
                        logger.info("  Frame shape: {}".format(test_img.shape))
                    break
                else:
                    logger.warning("PipeLine get_frame() returned None (attempt {})".format(i+1))
                    time.sleep_ms(200)

            if test_img is None:
                logger.error("✗ PipeLine frame capture test failed after 3 attempts")
                raise Exception("PipeLine cannot capture frames")

        except Exception as e:
            logger.error("✗ PipeLine init failed: {}".format(e))
            logger.info("Falling back to traditional display mode")
            USE_PIPELINE_DISPLAY = False
            pl = None
            # 初始化传统摄像头
            try:
                logger.info("Initializing traditional camera...")
                camera_init(WIDTH, HEIGHT)
                start_camera()
                logger.info("✓ Traditional camera started")
            except Exception as e2:
                logger.error("Failed to start traditional camera: {}".format(e2))

    # 初始化跌倒检测器
    if FALL_DETECTION_ENABLED and FALL_DETECTION_AVAILABLE:
        try:
            fall_detector = BedsideFallDetector(
                bed_region=BED_REGION,
                risk_threshold=FALL_RISK_THRESHOLD,
                fall_confirm_frames=FALL_CONFIRM_FRAMES,
                debug_mode=FALL_DETECTION_DEBUG
            )
            logger.info("✓ 跌倒检测器 V{} 初始化成功".format(FALL_DETECTOR_VERSION))
        except Exception as e:
            logger.error("✗ 跌倒检测器初始化失败: {}".format(e))
            fall_detector = None

    # 初始化可视化器（仅非PipeLine模式使用）
    if FALL_DETECTION_ENABLED and FALL_DETECTION_AVAILABLE and not USE_PIPELINE_DISPLAY:
        try:
            from fall_visualizer import FallVisualizer
            fall_visualizer = FallVisualizer(
                bed_region=BED_REGION,
                risk_threshold=FALL_RISK_THRESHOLD
            )
            logger.info("✓ 跌倒可视化器初始化成功")
        except Exception as e:
            logger.error("✗ 跌倒可视化器初始化失败: {}".format(e))
            fall_visualizer = None

    logger.info("Entering main loop...")
    logger.info("Bed region: {}".format(BED_REGION))
    logger.info("Risk threshold: {} px".format(FALL_RISK_THRESHOLD))
    logger.info("Using {} keypoints".format("simulated" if SIMULATE_KEYPOINTS else "real model"))
    logger.info("Display mode: {}".format("PipeLine" if USE_PIPELINE_DISPLAY else "Traditional"))

    # 测试显示是否正常
    if USE_PIPELINE_DISPLAY and pl is not None:
        # PipeLine 模式测试
        try:
            test_img = pl.get_frame()
            if test_img is not None:
                logger.info("✓ PipeLine frame capture test passed")
                # 在 OSD 层绘制测试文字
                try:
                    pl.osd_img.clear()
                    pl.osd_img.draw_rectangle(10, 10, 300, 100, color=(0, 255, 0, 200), thickness=2)
                    pl.osd_img.draw_string_advanced(20, 20, 24, "System Ready (PipeLine)", color=(255, 255, 255, 255))
                    pl.osd_img.draw_string_advanced(20, 50, 18, "Width: {} Height: {}".format(WIDTH, HEIGHT), color=(0, 255, 0, 255))
                    if safe_show_image(pl):
                        logger.info("✓ PipeLine display test passed")
                    else:
                        logger.warning("PipeLine display test failed, but continuing...")
                    time.sleep_ms(500)  # 显示500ms
                except Exception as e:
                    logger.error("✗ PipeLine display test failed: {}".format(e))
                    logger.info("Falling back to traditional display mode")
                    USE_PIPELINE_DISPLAY = False
                    # 重新启动传统摄像头
                    try:
                        camera_manager.start_camera()
                        logger.info("Camera restarted for traditional mode")
                    except Exception as e2:
                        logger.error("Failed to restart camera: {}".format(e2))
            else:
                logger.error("✗ PipeLine frame capture test failed")
                logger.info("Falling back to traditional display mode")
                USE_PIPELINE_DISPLAY = False
                # 重新启动传统摄像头
                try:
                    camera_manager.start_camera()
                    logger.info("Camera restarted for traditional mode")
                except Exception as e:
                    logger.error("Failed to restart camera: {}".format(e))
        except Exception as e:
            logger.error("✗ PipeLine display test failed: {}".format(e))
            logger.info("Falling back to traditional display mode")
            USE_PIPELINE_DISPLAY = False
            try:
                camera_manager.start_camera()
                logger.info("Camera restarted for traditional mode")
            except Exception as e2:
                logger.error("Failed to restart camera: {}".format(e2))
    else:
        # 传统模式测试
        try:
            test_img = get_frame()
            if test_img is not None:
                logger.info("✓ Camera frame capture test passed")
                # 绘制测试文字
                test_img.draw_string_advanced(10, 10, 20, "System Ready", color=(0, 255, 0))
                lcd_show(test_img)
                logger.info("✓ Display test passed")
            else:
                logger.error("✗ Camera frame capture test failed")
        except Exception as e:
            logger.error("✗ Display test failed: {}".format(e))

    while True:
        try:
            os.exitpoint()

            current_time = time.ticks_ms()

            if current_time - last_wifi_check_time > WIFI_CHECK_INTERVAL:
                wifi_check_and_reconnect(WIFI_SSID, WIFI_PASSWORD)
                last_wifi_check_time = current_time

            if current_time - last_mqtt_check_time > MQTT_CHECK_INTERVAL:
                check_and_reconnect(DEVICE_ID, MQTT_BROKER, MQTT_PORT, PRODUCT_ID, DEVICE_KEY, KEEPALIVE)
                last_mqtt_check_time = current_time

            mqtt_process()

            # 处理串口数据（确保及时读取STM32发送的数据）
            process_serial_data()

            if key_state == KEY_STATE_IDLE:
                if key.is_pressed():
                    key_state = KEY_STATE_PRESSED
                    logger.info("[状态机] 状态: PRESSED(按下)")
            elif key_state == KEY_STATE_PRESSED:
                if not key.is_pressed():
                    key_state = KEY_STATE_RELEASED
                    logger.info("[状态机] 状态: RELEASED(释放)")
            elif key_state == KEY_STATE_RELEASED:
                logger.info("[操作] 按键触发图片上传...")
                try:
                    # 根据显示模式获取图像
                    if USE_PIPELINE_DISPLAY and pl is not None:
                        img = pl.get_frame()
                    else:
                        img = camera_manager.get_frame_safe()

                    if img is None:
                        logger.error("✗ 无法采集图像，摄像头可能未正常工作")
                        if not USE_PIPELINE_DISPLAY:
                            logger.info("尝试重新启动摄像头...")
                            camera_manager.stop_camera()
                            time.sleep_ms(100)
                            camera_manager.start_camera()
                            time.sleep_ms(100)
                            img = camera_manager.get_frame_safe()

                    if img:
                        # 压缩图片为 JPEG bytes
                        img_bytes = compress_image_to_bytes(img, quality=50)
                        if img_bytes is None:
                            logger.error("✗ 图片压缩失败")
                            return

                        if FILE_UPLOAD_ENABLED:
                            logger.info("使用OneNET文件上传API上传图片...")
                            fid = upload_image_to_onenet(img_bytes)
                            if fid:
                                logger.info("✓ 图片上传成功，文件ID: {}".format(fid))
                                result = send_property(
                                    MQTT_TOPIC_PUB,
                                    "key_pressed_image",
                                    fid
                                )
                                if result:
                                    logger.info("✓ 文件ID发送成功: {}".format(fid))
                                else:
                                    logger.error("✗ 文件ID发送失败")
                            else:
                                logger.error("✗ 图片上传失败")
                        else:
                            logger.info("文件上传未启用，使用MQTT上传...")
                            upload_image(img_bytes, target="onenet", property_name="key_pressed_image")
                    else:
                        logger.error("✗ 无法获取图像")

                except Exception as e:
                    logger.error("Failed to upload image on key press: {}".format(e))

                key_state = KEY_STATE_IDLE
                logger.info("[状态机] 状态: IDLE(空闲)")

            try:
                # 获取图像（根据显示模式选择方式）
                if USE_PIPELINE_DISPLAY and pl is not None:
                    # PipeLine模式：获取AI用的图像数据
                    img = pl.get_frame()
                    if img is None:
                        pipeline_fail_count += 1
                        if frame_count % 30 == 0:
                            logger.warning("PipeLine get_frame() returned None (fail count: {})".format(pipeline_fail_count))
                        # 尝试重新获取
                        time.sleep_ms(50)
                        img = pl.get_frame()
                        if img is not None:
                            pipeline_fail_count = 0  # 重置失败计数
                        elif pipeline_fail_count >= MAX_PIPELINE_FAIL:
                            # 连续失败次数过多，切换到传统模式
                            logger.error("PipeLine failed {} times, switching to traditional mode".format(pipeline_fail_count))
                            USE_PIPELINE_DISPLAY = False
                            try:
                                pl.sensor.stop()
                                logger.info("PipeLine sensor stopped")
                            except Exception as e:
                                logger.warning("Failed to stop PipeLine sensor: {}".format(e))
                            pl = None
                            # 启动传统摄像头
                            try:
                                camera_manager.start_camera()
                                logger.info("Camera started for traditional mode")
                            except Exception as e:
                                logger.error("Failed to start camera: {}".format(e))
                            pipeline_fail_count = 0
                    else:
                        pipeline_fail_count = 0  # 重置失败计数
                else:
                    # 传统模式
                    img = get_frame()
                    if img is None and frame_count % 30 == 0:
                        logger.warning("get_frame() returned None, camera may not be running")

                if img is not None:
                    # 跌倒检测（替代颜色检测）
                    if FALL_DETECTION_ENABLED and fall_detector is not None:
                        # 获取关键点数据（支持模拟数据或真实模型）
                        keypoints = None
                        kpses = None  # 用于PipeLine模式直接绘制

                        if SIMULATE_KEYPOINTS:
                            # 使用模拟数据
                            keypoints = get_keypoints_from_image(img)
                        elif keypoint_detector is not None:
                            # 使用真实模型检测
                            try:
                                res = keypoint_detector.run(img)
                                if res and res[0]:
                                    kpses = res[1]  # 保存原始结果用于绘制
                                    # 转换为关键点列表
                                    keypoints = []
                                    for k in range(17):
                                        x = kpses[0][k][0]
                                        y = kpses[0][k][1]
                                        score = kpses[0][k][2]
                                        keypoints.append((x, y, score))
                            except Exception as e:
                                logger.error("Keypoint detection error: {}".format(e))

                        if keypoints:
                            # 检测跌倒（兼容V2/V3）
                            detect_result = fall_detector.detect(keypoints)

                            # 兼容 V2/V3 返回值
                            if len(detect_result) == 3:
                                result, pose, edge_info = detect_result
                            else:
                                result, pose = detect_result
                                edge_info = None

                            # 根据显示模式绘制
                            if USE_PIPELINE_DISPLAY and pl is not None:
                                # PipeLine模式：在OSD层绘制
                                pl.osd_img.clear()

                                # 绘制床区域
                                if SHOW_BED_REGION or SHOW_RISK_ZONE:
                                    draw_bed_region_on_osd(pl.osd_img)

                                # 绘制关键点和骨骼
                                if kpses is not None:
                                    # 使用原始 kpses 数据绘制
                                    draw_keypoints_on_osd_from_kpses(pl.osd_img, kpses, 0)
                                elif keypoints:
                                    draw_keypoints_on_osd(pl.osd_img, keypoints)

                                # 绘制跌倒信息
                                draw_fall_info_on_osd(pl.osd_img, result, pose, edge_info)

                                # 显示（硬件合成视频层和OSD层）
                                safe_show_image(pl)
                            else:
                                # 传统模式：在图像上直接绘制
                                if SHOW_BED_REGION or SHOW_RISK_ZONE:
                                    draw_bed_region_on_image(img)

                                # 绘制可视化信息
                                if fall_visualizer is not None:
                                    fall_visualizer.draw_all(img, keypoints, pose, result)
                                elif FALL_DETECTION_DEBUG:
                                    fall_detector.draw_debug_info(img, pose, result, keypoints)

                                # 显示图像
                                lcd_show(img)

                            # 处理跌倒事件
                            if result in ["FALL", "FALL_CONFIRMED"]:
                                fall_detected = True
                                logger.warning("FALL DETECTED: {}".format(result))

                                time_since_last_upload = current_time - last_fall_detect_time

                                if time_since_last_upload > FALL_DETECT_INTERVAL or last_fall_detect_time == 0:
                                    logger.info("Reporting fall detection...")

                                    send_property(MQTT_TOPIC_PUB, "fall_detected", True)
                                    send_property(MQTT_TOPIC_PUB, "fall_status", result)
                                    if pose:
                                        send_property(MQTT_TOPIC_PUB, "fall_posture", pose.get("posture", "unknown"))
                                        send_property(MQTT_TOPIC_PUB, "fall_body_angle", pose.get("body_angle", 0))
                                    if edge_info:
                                        send_property(MQTT_TOPIC_PUB, "fall_risk_score", edge_info.get("fall_risk_score", 0))
                                        send_property(MQTT_TOPIC_PUB, "fall_position", edge_info.get("position", "unknown"))
                                        send_property(MQTT_TOPIC_PUB, "closest_edge", edge_info.get("closest_edge", "unknown"))

                                    logger.info("Fall detection reported: status={}, posture={}, risk_score={}, position={}".format(
                                        result,
                                        pose.get("posture", "unknown") if pose else "unknown",
                                        edge_info.get("fall_risk_score", 0) if edge_info else 0,
                                        edge_info.get("position", "unknown") if edge_info else "unknown"
                                    ))

                                    last_fall_detect_time = current_time
                            elif result == "WARNING":
                                logger.warning("Fall risk warning")
                                fall_detected = False
                                # 上报警告状态
                                send_property(MQTT_TOPIC_PUB, "fall_detected", False)
                                send_property(MQTT_TOPIC_PUB, "fall_status", "WARNING")
                            else:
                                fall_detected = False
                                fall_detected_image_id = None
                                # 上报安全状态
                                send_property(MQTT_TOPIC_PUB, "fall_detected", False)
                                send_property(MQTT_TOPIC_PUB, "fall_status", "SAFE")
                        else:
                            # 未检测到关键点
                            if USE_PIPELINE_DISPLAY and pl is not None:
                                pl.osd_img.clear()
                                if SHOW_BED_REGION or SHOW_RISK_ZONE:
                                    draw_bed_region_on_osd(pl.osd_img)
                                pl.osd_img.draw_string_advanced(WIDTH//2 - 60, HEIGHT//2, 20,
                                                               "No person detected",
                                                               color=(255, 255, 255, 200))
                                safe_show_image(pl)
                            else:
                                if SHOW_BED_REGION or SHOW_RISK_ZONE:
                                    draw_bed_region_on_image(img)
                                lcd_show(img)
                    else:
                        # 跌倒检测未启用，只显示图像
                        if USE_PIPELINE_DISPLAY and pl is not None:
                            pl.osd_img.clear()
                            if SHOW_BED_REGION or SHOW_RISK_ZONE:
                                draw_bed_region_on_osd(pl.osd_img)
                            safe_show_image(pl)
                        else:
                            if SHOW_BED_REGION or SHOW_RISK_ZONE:
                                draw_bed_region_on_image(img)
                            lcd_show(img)

                    frame_count += 1

                    # 颜色检测（已禁用）
                    if COLOR_DETECTION_ENABLED:
                        try:
                            from color_detector import detect_red
                            is_red = detect_red(img)

                            if is_red:
                                red_detected = True
                                logger.info("🔴 检测到红色")
                                send_property(MQTT_TOPIC_PUB, "red_detected", True)
                            else:
                                red_detected = False
                                red_detected_image_id = None
                                send_property(MQTT_TOPIC_PUB, "red_detected", False)
                        except Exception as e:
                            logger.error("颜色检测错误: {}".format(e))
                else:
                    time.sleep_ms(50)
            except Exception as e:
                logger.error("Error capturing/displaying frame: {}".format(e))

            if current_time - last_status_time > STATUS_INTERVAL:
                try:
                    gc.collect()
                    mem_free = gc.mem_free()

                    send_property(MQTT_TOPIC_PUB, "frame_count", frame_count)
                    send_property(MQTT_TOPIC_PUB, "memory_free", mem_free)
                    send_property(MQTT_TOPIC_PUB, "wifi_signal", get_signal_strength() or 0)

                    # 上报实际电机角度（从STM32获取）
                    send_property(MQTT_TOPIC_PUB, "motor1_angle", motor1_angle)
                    send_property(MQTT_TOPIC_PUB, "motor2_angle", motor2_angle)
                    send_property(MQTT_TOPIC_PUB, "motor3_angle", motor3_angle)

                    # 上报目标电机角度（从云平台获取，用于控制STM32）
                    motor_all_angles_data = {
                        "motor1": motor1_target,
                        "motor2": motor2_target,
                        "motor3": motor3_target
                    }
                    send_property(MQTT_TOPIC_PUB, "motor_all_angles", motor_all_angles_data)
                    logger.info("📤 上报目标角度 motor_all_angles: {}".format(motor_all_angles_data))

                    send_property(MQTT_TOPIC_PUB, "stm32_sensor", stm32_sensor_value)

                    # 上报跌倒检测状态
                    if FALL_DETECTION_ENABLED:
                        # 上报跌倒检测器状态
                        if fall_detector:
                            send_property(MQTT_TOPIC_PUB, "fall_detection_status",
                                        "active" if fall_detector else "inactive")
                            # 上报检测器版本
                            if FALL_DETECTOR_VERSION:
                                send_property(MQTT_TOPIC_PUB, "fall_detector_version",
                                            FALL_DETECTOR_VERSION)
                        # 上报V3特有的风险信息
                        if FALL_DETECTOR_VERSION == 3 and 'edge_info' in locals() and edge_info:
                            send_property(MQTT_TOPIC_PUB, "fall_risk_score",
                                        edge_info.get("fall_risk_score", 0))
                            send_property(MQTT_TOPIC_PUB, "fall_position",
                                        edge_info.get("position", "unknown"))

                    # 颜色检测
                    if COLOR_DETECTION_ENABLED:
                        send_property(MQTT_TOPIC_PUB, "red_detected", red_detected)

                    logger.info("Status sent: frames={}, mem_free={} bytes, 实际角度=[{},{},{}], 目标角度=[{},{},{}], sensor={}, fall_detected={}".format(
                        frame_count, mem_free,
                        motor1_angle, motor2_angle, motor3_angle,
                        motor1_target, motor2_target, motor3_target,
                        stm32_sensor_value, fall_detected))
                except Exception as e:
                    logger.error("Error sending status: {}".format(e))

                last_status_time = current_time

            time.sleep_ms(10)

        except KeyboardInterrupt:
            logger.info("Main loop interrupted by user")
            break
        except Exception as e:
            logger.critical("Unexpected error in main loop: {}".format(e))
            set_state(SYS_ERROR)
            time.sleep_ms(100)


def cleanup():
    """清理资源"""
    logger.info("Cleaning up resources...")

    try:
        serial_deinit()
    except:
        pass

    try:
        mqtt_disconnect()
    except:
        pass

    # 清理 PipeLine
    global pl
    if pl is not None:
        try:
            pl.sensor.stop()
            logger.info("PipeLine stopped")
        except:
            pass
        pl = None

    try:
        camera_deinit()
    except:
        pass

    try:
        display_deinit()
    except:
        pass

    logger.info("Cleanup complete")


def main():
    try:
        if init_system():
            main_loop()
        else:
            logger.critical("System initialization failed!")
    except Exception as e:
        logger.critical("Fatal error: {}".format(e))
    finally:
        cleanup()
        logger.info("System shutdown complete")


def start():
    main()


if __name__ == "__main__":
    start()