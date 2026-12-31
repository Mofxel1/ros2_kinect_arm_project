#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import time

import rclpy
from rclpy.node import Node

from std_msgs.msg import Bool
from std_msgs.msg import String
from std_msgs.msg import Float32MultiArray


class GuiSystemBridge(Node):
    CLASS_ID_TO_WASTE = {
        0: "plastic",
        1: "metal",
        2: "clear_glass",
        3: "green_glass",
        4: "brown_glass",
    }

    def __init__(self):
        super().__init__("gui_system_bridge")

        self.latest_waste_name = "unknown"
        self.latest_object_signature = None

        self.object_active = False
        self.sorted_published_for_current_object = False

        self.success_motion_count = 0

        # Stop sonrası, home hareketi tamamlanana kadar arıza durumu korunur.
        self.stopped = False
        self.home_requested = False

        # Mevcut sistem akışı:
        # 1) object
        # 2) class_target
        # 3) home
        #
        # Bu üç hareket tamamlanınca bir atık ayrıştırılmış kabul edilir.
        self.required_success_count = 3

        self.last_detection_time = 0.0
        self.detection_cooldown_sec = 0.8

        self.create_subscription(
            Float32MultiArray,
            "/detected_objects",
            self.detected_objects_callback,
            10,
        )

        self.create_subscription(
            Bool,
            "/arm_motion_done",
            self.motion_done_callback,
            10,
        )

        self.create_subscription(
            String,
            "/robot_gui_command",
            self.gui_command_callback,
            10,
        )

        self.waste_sorted_pub = self.create_publisher(
            String,
            "/waste_sorted",
            10,
        )

        self.selected_waste_pub = self.create_publisher(
            String,
            "/selected_waste",
            10,
        )

        self.system_fault_pub = self.create_publisher(
            String,
            "/system_fault",
            10,
        )

        self.publish_fault("none")

        self.get_logger().info("✅ GUI System Bridge aktif.")

    def detected_objects_callback(self, msg: Float32MultiArray):
        if self.stopped:
            return

        data = list(msg.data)

        if len(data) < 5:
            return

        # Format tek obje:
        # [x, y, z, confidence, class_id]
        #
        # Birden fazla obje:
        # [x, y, z, conf, class, x, y, z, conf, class, ...]
        packets = []

        if len(data) % 5 == 0:
            for i in range(0, len(data), 5):
                packets.append(data[i:i + 5])
        else:
            packets.append(data[-5:])

        # Birden fazla obje varsa confidence en yüksek olanı seçiyoruz.
        selected = max(packets, key=lambda p: float(p[3]))

        x = round(float(selected[0]), 3)
        y = round(float(selected[1]), 3)
        z = round(float(selected[2]), 3)
        confidence = float(selected[3])
        class_id = int(round(float(selected[4])))

        waste_name = self.CLASS_ID_TO_WASTE.get(class_id, "unknown")
        signature = (x, y, z, class_id)

        now = time.time()

        # Aynı aktif obje tekrar tekrar algılanıyorsa yeni işlem başlatma.
        if self.object_active and signature == self.latest_object_signature:
            return

        # Çok hızlı ardışık tespitleri filtrele.
        if now - self.last_detection_time < self.detection_cooldown_sec:
            return

        self.last_detection_time = now

        self.latest_object_signature = signature
        self.latest_waste_name = waste_name

        self.object_active = True
        self.sorted_published_for_current_object = False
        self.success_motion_count = 0

        selected_msg = String()
        selected_msg.data = waste_name
        self.selected_waste_pub.publish(selected_msg)

        self.publish_fault("none")

        self.get_logger().info(
            f"🎯 Yeni obje seçildi: type={waste_name}, "
            f"x={x}, y={y}, z={z}, conf={confidence:.2f}, class_id={class_id}"
        )

    def motion_done_callback(self, msg: Bool):
        if self.stopped:
            if msg.data and self.home_requested:
                self.stopped = False
                self.home_requested = False
                self.publish_fault("none")
            return

        if not msg.data:
            self.get_logger().warn("⚠️ Hareket başarısız bildirildi.")
            self.publish_fault("robot_error")
            return

        # Ortada seçilmiş aktif obje yoksa arm_motion_done mesajlarını yok say.
        if not self.object_active:
            return

        # Aynı obje için sayaç zaten artırıldıysa tekrar artırma.
        if self.sorted_published_for_current_object:
            return

        if self.latest_waste_name == "unknown":
            self.get_logger().warn("⚠️ Atık sınıfı bilinmiyor. Sayaç artırılmadı.")
            return

        self.success_motion_count += 1

        self.get_logger().info(
            f"✅ Hareket tamamlandı. İşlem adımı: "
            f"{self.success_motion_count}/{self.required_success_count}"
        )

        if self.success_motion_count >= self.required_success_count:
            self.publish_waste_sorted(self.latest_waste_name)

            self.sorted_published_for_current_object = True
            self.object_active = False
            self.success_motion_count = 0

            self.publish_fault("none")

    def gui_command_callback(self, msg: String):
        command = msg.data.strip().lower()

        if command == "stop":
            self.get_logger().warn("🛑 GUI stop komutu alındı.")
            self.stopped = True
            self.home_requested = False
            self.reset_current_object()
            self.publish_fault("emergency_stop")

        elif command == "home":
            self.home_requested = self.stopped
            self.get_logger().info("🏠 GUI home komutu alındı.")

        elif command == "reset" and not self.stopped:
            self.reset_current_object()
            self.publish_fault("none")
            self.get_logger().info("🔄 Bridge durumu sıfırlandı.")

        else:
            self.get_logger().warn(f"⚠️ Bilinmeyen GUI komutu: {command}")

    def reset_current_object(self):
        self.latest_waste_name = "unknown"
        self.latest_object_signature = None
        self.object_active = False
        self.sorted_published_for_current_object = False
        self.success_motion_count = 0

    def publish_waste_sorted(self, waste_name: str):
        if waste_name == "unknown":
            return

        msg = String()
        msg.data = waste_name
        self.waste_sorted_pub.publish(msg)

        self.get_logger().info(f"📊 /waste_sorted yayınlandı: {waste_name}")

    def publish_fault(self, fault_code: str):
        msg = String()
        msg.data = fault_code
        self.system_fault_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)

    node = GuiSystemBridge()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()