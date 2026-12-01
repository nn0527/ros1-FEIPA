#!/usr/bin/env python3

import math
import re
import json
import time

import rospy
from sensor_msgs.msg import Range
from std_msgs.msg import String


class LidarInputError(ValueError):
    # 雷达报错信息：记下错误编号、类型和原因，方便查看日志。
    def __init__(self, code, description, kind="sensor"):
        self.code = code
        self.kind = kind
        super().__init__("{} error {} ({})".format("L1" if code > 0 else "lidar input", code, description))


class LidarDistanceNode:
    # 雷达设置：读取串口和测距范围，准备发送距离和报错信息。
    def __init__(self):
        self.serial_port = str(rospy.get_param("~serial_port", ""))
        self.baudrate = int(rospy.get_param("~baudrate", 38400))
        self.serial_timeout_s = float(rospy.get_param("~serial_timeout_s", 0.2))
        self.data_timeout_s = float(rospy.get_param("~data_timeout_s", 0.60))
        input_format = rospy.get_param("~input_format", "l1_ascii")
        if input_format != "l1_ascii":
            raise ValueError("unsupported input_format: {}".format(input_format))
        self.startup_command = str(rospy.get_param("~startup_command", "iACM"))
        self.halt_on_shutdown = bool(rospy.get_param("~halt_on_shutdown", False))
        self.input_scale_to_m = float(rospy.get_param("~input_scale_to_m", 1.0))
        self.min_range_m = float(rospy.get_param("~min_range_m", 0.03))
        self.max_range_m = float(rospy.get_param("~max_range_m", 40.0))
        self.field_of_view_rad = float(
            rospy.get_param("~field_of_view_rad", 0.035)
        )
        self.range_topic = rospy.get_param(
            "~range_topic",
            rospy.get_param("~ceiling_range_topic", "/sensor/ceiling/raw"),
        )
        self.frame_id = rospy.get_param(
            "~frame_id", rospy.get_param("~ceiling_frame_id", "ceiling_lidar_link")
        )
        self.range_publisher = rospy.Publisher(
            self.range_topic, Range, queue_size=10
        )
        diagnostic_topic = self.range_topic.rsplit("/", 1)[0] + "/diagnostic"
        self.diagnostic_publisher = rospy.Publisher(diagnostic_topic, String, queue_size=10, latch=True)

    # 雷达回传的一行文字：从 D=1.314m,520# 中读出 1.314 米，遇到 E= 开头的报错就取出错误编号。
    @staticmethod
    def decode_l1_ascii(raw_line):
        text = raw_line.decode("ascii", errors="strict").strip()
        error_match = re.fullmatch(r"E=(\d+)", text)
        if error_match:
            error_code = int(error_match.group(1))
            descriptions = {
                252: "temperature too high",
                253: "temperature too low",
                255: "weak reflection or calculation failure",
                256: "strong reflection",
                258: "outside configured range",
                285: "photosensor fault",
                286: "laser fault",
                290: "hardware fault",
            }
            description = descriptions.get(error_code, "unknown sensor error")
            raise LidarInputError(error_code, description)

        measurement = re.fullmatch(
            r"D=([+-]?(?:\d+(?:\.\d*)?|\.\d+))m(?:,\d+)?#?", text
        )
        if not measurement:
            raise ValueError("unrecognized L1 response: {!r}".format(text))
        distance_m = float(measurement.group(1))
        if not math.isfinite(distance_m):
            raise ValueError("L1 distance is not finite")
        return distance_m

    # 距离消息：把距离、时间、雷达坐标系和量程填进一条 ROS 消息。
    def _make_range(self, distance_m, frame_id, stamp):
        message = Range()
        message.header.stamp = stamp
        message.header.frame_id = frame_id
        message.radiation_type = Range.INFRARED
        message.field_of_view = self.field_of_view_rad
        message.min_range = self.min_range_m
        message.max_range = self.max_range_m
        message.range = distance_m
        return message

    # 距离检查：按设置的比例换算成米，读数有效且在量程内才发送。
    def _publish_single(self, distance_m):
        distance_m *= self.input_scale_to_m
        if not math.isfinite(distance_m):
            raise LidarInputError(-3, "distance is not finite", "nonfinite")
        if not self.min_range_m <= distance_m <= self.max_range_m:
            raise LidarInputError(-4, "distance {} m outside [{}, {}] m".format(distance_m, self.min_range_m, self.max_range_m), "out_of_range")
        self.range_publisher.publish(
            self._make_range(distance_m, self.frame_id, rospy.Time.now())
        )

    # 一行串口数据：先读出距离，再交给距离检查函数。
    def _handle_line(self, raw_line):
        self._publish_single(self.decode_l1_ascii(raw_line))

    # 雷达状态：报告这次读取是否成功，失败时同时发送 NaN，表示这次没有可用距离。
    def _report_diagnostic(self, valid, code=0, kind="", reason="", raw_line=b""):
        self.diagnostic_publisher.publish(String(data=json.dumps({
            "stamp": rospy.Time.now().to_sec(), "valid": valid,
            "error_code": code, "error_type": kind, "error": reason,
            "raw_frame": raw_line.decode("ascii", errors="replace").strip()[:200],
        })))
        if not valid:
            self.range_publisher.publish(self._make_range(
                math.nan, self.frame_id, rospy.Time.now()))

    # 串口读取循环：打开串口后逐行读数据，长时间收不到数据就报超时，串口断开后再尝试连接。
    def run(self):
        if not self.serial_port:
            self._report_diagnostic(False, -6, "configuration", "serial_port is empty")
            rospy.logwarn(
                "serial_port is empty; lidar UART adapter is in placeholder mode"
            )
            rospy.spin()
            return

        try:
            import serial
        except ImportError:
            self._report_diagnostic(False, -7, "driver", "python3-serial is missing")
            rospy.logerr("pyserial is missing; install the python3-serial package")
            rospy.spin()
            return

        while not rospy.is_shutdown():
            try:
                rospy.loginfo(
                    "opening lidar UART %s at %d", self.serial_port, self.baudrate
                )
                with serial.Serial(
                    self.serial_port,
                    self.baudrate,
                    bytesize=serial.EIGHTBITS,
                    parity=serial.PARITY_NONE,
                    stopbits=serial.STOPBITS_ONE,
                    timeout=self.serial_timeout_s,
                ) as device:
                    device.reset_input_buffer()
                    if self.startup_command:
                        device.write(self.startup_command.encode("ascii"))
                        device.flush()
                        rospy.loginfo("sent L1 startup command %s", self.startup_command)
                    try:
                        last_frame_at = time.monotonic()
                        while not rospy.is_shutdown():
                            raw_line = device.readline()
                            if not raw_line:
                                if time.monotonic() - last_frame_at > self.data_timeout_s:
                                    self._report_diagnostic(False, -1, "timeout", "no lidar frame for {:.2f} s".format(self.data_timeout_s))
                                continue
                            last_frame_at = time.monotonic()
                            try:
                                self._handle_line(raw_line)
                                self._report_diagnostic(True, raw_line=raw_line)
                            except (UnicodeError, ValueError) as exc:
                                self._report_diagnostic(False, getattr(exc, "code", -5),
                                    getattr(exc, "kind", "parse"),
                                    str(exc), raw_line)
                                rospy.logwarn_throttle(2.0, "invalid lidar frame: %s", exc)
                    finally:
                        if self.halt_on_shutdown:
                            device.write(b"iHALT")
                            device.flush()
            except (OSError, serial.SerialException) as exc:
                self._report_diagnostic(False, -8, "serial", str(exc))
                rospy.logerr_throttle(5.0, "lidar UART error: %s", exc)
                rospy.sleep(1.0)


if __name__ == "__main__":
    rospy.init_node("lidar_distance_node")
    LidarDistanceNode().run()
