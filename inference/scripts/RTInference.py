#!/usr/bin/env python3

import json
import os
import tempfile
import ctypes

import colorful as cf
import cv2
import matplotlib.pyplot as plt
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException

_cusparselt_path = os.path.expanduser(
    '~/.local/lib/python3.10/site-packages/nvidia/cusparselt/lib/libcusparseLt.so.0'
)
if os.path.exists(_cusparselt_path):
    ctypes.CDLL(_cusparselt_path, mode=ctypes.RTLD_GLOBAL)

import torch
import torchvision.models as models
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from std_srvs.srv import Trigger
from wp_gen.msg import CropLine


class RTInference(Node):
    def __init__(self):
        super().__init__('RTinference_node')

        self.declare_parameter('model_path', './models')
        self.declare_parameter('run_id', '06-04-2024_21-22-37')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('lidar_plot_topic', '/lidar_plot')
        self.declare_parameter('crop_lines_topic', '/crop_lines')
        self.declare_parameter('start_recording_on_start', False)
        self.declare_parameter(
            'start_recording_service', '/data_recording/start_recording'
        )
        self.declare_parameter('rate_hz', 5.0)

        self.model_path = self.get_parameter('model_path').value
        self.run_id = self.get_parameter('run_id').value
        self.scan_topic = self.get_parameter('scan_topic').value
        self.lidar_plot_topic = self.get_parameter('lidar_plot_topic').value
        self.crop_lines_topic = self.get_parameter('crop_lines_topic').value

        self.device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
        self.get_logger().info(f'RTInferenceNode using device: {self.device}')

        self.model = self.load_model()
        self.mean, self.std = self.load_params(self.run_id)

        self.fig, _ = plt.subplots(figsize=(8, 5), frameon=True)
        self.image = np.zeros((224, 224))
        self.bridge = CvBridge()
        self.temp_image_path = os.path.join(
            tempfile.gettempdir(), f'crow_lidar_{os.getpid()}.png'
        )

        self.pub_image = self.create_publisher(Image, self.lidar_plot_topic, 1)
        self.pub_lines = self.create_publisher(CropLine, self.crop_lines_topic, 1)

        self.data = None
        self.response = [0.0, 0.0, 0.0, 0.0]
        self.lidar_sub = self.create_subscription(
            LaserScan,
            self.scan_topic,
            self.lidar_callback,
            qos_profile_sensor_data,
        )

        if self.get_parameter('start_recording_on_start').value:
            self.start_recording()

        rate_hz = self.get_parameter('rate_hz').value
        self.timer = self.create_timer(1.0 / rate_hz, self.run)

    def start_recording(self):
        service_name = self.get_parameter('start_recording_service').value
        client = self.create_client(Trigger, service_name)
        if not client.wait_for_service(timeout_sec=5.0):
            self.get_logger().warn(
                f'Recording service {service_name} is not available; continuing.'
            )
            return

        future = client.call_async(Trigger.Request())
        future.add_done_callback(
            lambda result: self.get_logger().info('Recording service triggered.')
        )

    def lidar_callback(self, data):
        self.data = data

    def run(self):
        crop_msg = CropLine()

        if self.data is None:
            return

        start_time = self.get_clock().now()

        try:
            self.generate_image(self.data)
            self.image, raw_image = self.get_image()
            crop_lines = self.inference(self.image)
            crop_msg.m1 = float(crop_lines[0])
            crop_msg.m2 = float(crop_lines[1])
            crop_msg.b1 = float(crop_lines[2])
            crop_msg.b2 = float(crop_lines[3])
            ros_image = self.plot(crop_lines, raw_image)
        except Exception as exc:
            self.get_logger().error(f'RTInference failed: {exc}')
            return

        elapsed_time = (self.get_clock().now() - start_time).nanoseconds / 1e6
        if elapsed_time > 500:
            self.get_logger().warn(str(cf.red(f'Max time ({elapsed_time})')))
            self.pub_image.publish(ros_image)
            return

        self.pub_image.publish(ros_image)
        self.pub_lines.publish(crop_msg)

    def rt_inference_service(self, req):
        self.get_logger().info(str(cf.yellow(f'Received request {req}')))

        m1, m2, b1, b2 = self.response
        print(f'm1={m1:.2f}, m2={m2:.2f}, b1={b1:.2f}, b2={b2:.2f}')

        line1 = CropLine(m1=m1, b1=b1)
        line2 = CropLine(m1=m2, b1=b2)

        if req.show:
            image = self.image.flatten().tolist()
            return line1, line2, image

        image = []
        return line1, line2, image

    def load_model(self):
        model = models.mobilenet_v2()
        model.features[0][0] = torch.nn.Conv2d(
            1, 32, kernel_size=3, stride=2, padding=1, bias=False
        )

        num_ftrs = model.classifier[1].in_features
        model.classifier[1] = torch.nn.Sequential(
            torch.nn.Linear(num_ftrs, 512),
            torch.nn.BatchNorm1d(512),
            torch.nn.ReLU(inplace=True),
            torch.nn.Linear(512, 3),
        )

        model_path = os.path.join(self.model_path, f'model_{self.run_id}.pth')
        checkpoint = torch.load(model_path, map_location='cpu', weights_only=True)
        model.load_state_dict(checkpoint)
        model.to(self.device)
        model.eval()

        return model

    def load_params(self, run_id):
        params_path = os.path.join(self.model_path, 'params.json')
        with open(params_path, 'r', encoding='utf-8') as file:
            data = json.load(file)
            for item in data:
                if item['id'] == run_id:
                    return [item[f'mean{i}'] for i in range(4)], [
                        item[f'std{i}'] for i in range(4)
                    ]

        raise RuntimeError(f'No parameters found for run ID {run_id}')

    def generate_image(self, data):
        lidar = np.asarray(data.ranges, dtype=np.float32)
        angle = np.linspace(data.angle_min, data.angle_max, len(lidar), endpoint=False)
        lidar = np.where(np.isfinite(lidar), lidar, 10.0)

        yl = lidar * np.cos(angle)
        xl = -lidar * np.sin(angle)

        if len(xl) == 0:
            raise RuntimeError('Received empty lidar scan')

        plt.cla()
        plt.plot(xl, yl, '.', markersize=18, color='black')
        plt.axis('off')
        plt.xlim([-1.5, 1.5])
        plt.ylim([0.0, 3.0])
        plt.grid(False)

        plt.gca().spines['top'].set_visible(False)
        plt.gca().spines['right'].set_visible(False)
        plt.gca().spines['bottom'].set_visible(False)
        plt.gca().spines['left'].set_visible(False)

        plt.tight_layout()
        plt.gcf().set_size_inches(5.07, 5.07)
        plt.gcf().canvas.draw()
        plt.savefig(self.temp_image_path)

    def get_image(self):
        image = cv2.imread(self.temp_image_path)
        if image is None:
            raise RuntimeError(f'Unable to read generated image {self.temp_image_path}')

        image = np.array(image)
        image = cv2.resize(image, (224, 224), interpolation=cv2.INTER_LINEAR)
        raw_image = image
        image = image[:, :, 1]

        image = np.expand_dims(image, axis=0)
        image = np.expand_dims(image, axis=0)

        image = torch.from_numpy(image).float().to(self.device)
        return image, raw_image

    def inference(self, image):
        with torch.no_grad():
            predictions = self.model(image)

        predictions = predictions.to('cpu').detach().numpy().tolist()[0]
        if len(predictions) == 3:
            w1, q1, q2 = predictions
            w2 = w1
        elif len(predictions) == 4:
            w1, w2, q1, q2 = predictions
        else:
            w1, w2, q1, q2 = [None, None, None, None]

        if not any(e is None for e in [w1, w2, q1, q2]):
            m1, m2, b1, b2 = self.deprocess(label=[w1, w2, q1, q2])
        else:
            m1, m2, b1, b2 = [w1, w2, q1, q2]

        return [m1, m2, b1, b2]

    def deprocess(self, label):
        if len(label) == 3:
            w1, q1, q2 = label
            w2 = w1
        elif len(label) == 4:
            w1, w2, q1, q2 = label

        w1 = (w1 * self.std[0]) + self.mean[0]
        w2 = (w2 * self.std[1]) + self.mean[1]
        q1 = (q1 * self.std[2]) + self.mean[2]
        q2 = (q2 * self.std[3]) + self.mean[3]

        m1 = 1 / w1
        m2 = 1 / w2
        b1 = -q1 / w1
        b2 = -q2 / w2

        return [m1, m2, b1, b2]

    def plot(self, response, raw_image):
        m1, m2, b1, b2 = response
        line_color = (0, 0, 255)
        line_thickness = 2

        try:
            x11 = 0
            y11 = int(m1 * x11 + b1)
            x12 = raw_image.shape[1]
            y12 = int(m1 * x12 + b1)

            x21 = 0
            y21 = int(m2 * x21 + b2)
            x22 = raw_image.shape[1]
            y22 = int(m2 * x22 + b2)
        except Exception as exc:
            raise RuntimeError(f'Invalid crop line prediction: {exc}') from exc

        cv2.line(raw_image, (x11, y11), (x12, y12), line_color, line_thickness)
        cv2.line(raw_image, (x21, y21), (x22, y22), line_color, line_thickness)

        return self.bridge.cv2_to_imgmsg(raw_image, encoding='passthrough')


def main(args=None):
    rclpy.init(args=args)
    node = RTInference()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
