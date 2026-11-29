#!/usr/bin/python3
"""Bench stand-in for the elec side (wheel MCUs + mobility_can), for testing domain:=real
without a rover:

  /drive_command (can_interfaces/DriveCommand, mobility_can's order FR, FL, BR, BL)
     -> 8 simulated motors (the mock domain's motor model)
     -> /encoder_data_{FL,..} (MobilityData{FL,..}) at publish_rate, like mobility_can's
        20 Hz publisher thread, with 8-bit magnetic counts, steering quadrature, an imu
        rate and a free-running signed 16-bit drive counter
     -> /sensor_check_{fl,..} [1, 1]

It deliberately models what the real chain hands us: quantised counts, no timestamps,
values re-sent at a fixed rate, and all-zero values for the first boot_delay seconds
(mobility_can publishes its zero-initialised arrays before any MCU frame arrives; this
exercises can_adapter's startup_guard). After that, the drive counter starts at
initial_drive_count (default 1000) so the first real frame is non-zero, as a real wheel's
absolute steering angle usually makes it; the motion itself is unchanged (speed is
differenced). initial_steer (rad, default 0) can offset the steering as well. Run it with
  ros2 launch mobility_bringup mobility.launch.py domain:=real fake_wheels:=true
"""
import math

from rclpy.node import Node
from std_msgs.msg import Int8MultiArray

from mobility_core import DEFAULT_GEOMETRY, JointPlant, PlantParams
from mobility_ros import common as C

from .sim_motor import DRIVE_DEFAULT, STEER_DEFAULT

ORDER = ("fr", "fl", "br", "bl")      # mobility_can: nodes [FR, FL, BR, BL][i]
WHEELS = ("fl", "fr", "bl", "br")


class FakeWheels(Node):
    def __init__(self):
        super().__init__("elec_fake_wheels")
        import can_interfaces.msg as cim
        p = lambda n, d: C.param(self, n, d)  # noqa: E731
        self.pwm_max = float(p("pwm_max", 127))
        self.mag_cpr = float(p("mag_counts_per_rev", 256.0))
        self.quad_cpr = float(p("quad_counts_per_rev", 256.0))
        self.imu_scale = float(p("imu_scale", 2.0 * math.pi / 256.0))
        self.ticks = float(p("ticks_per_rev", 1024.0))
        self.mag_off = {w: float(p(f"mag_offset_{w}", 0.0)) for w in WHEELS}
        lim = DEFAULT_GEOMETRY.steer_limit + 0.1
        self.steer = {w: JointPlant(STEER_DEFAULT, PlantParams(0.05, 2.0, 3.0, -lim, lim))
                      for w in WHEELS}
        self.drive = {w: JointPlant(DRIVE_DEFAULT, PlantParams(0.3, 0.5, 2.0)) for w in WHEELS}
        init = float(p("initial_steer", 0.0))         # rad, every wheel
        self.count0 = int(p("initial_drive_count", 1000))
        for w in WHEELS:
            self.steer[w].pos = init
        self.boot_delay = float(p("boot_delay", 1.0))  # s of all-zero messages first
        self.t_start = None
        self.u = {w: (0.0, 0.0) for w in WHEELS}     # (steer, drive)
        self.dt = 1.0 / float(p("sim_rate", 200.0))
        self.msgs = {w: getattr(cim, f"MobilityData{w.upper()}") for w in WHEELS}
        self.pubs = {w: self.create_publisher(self.msgs[w], f"/encoder_data_{w.upper()}", 10)
                     for w in WHEELS}
        self.sc = {w: self.create_publisher(Int8MultiArray, f"/sensor_check_{w}", 10)
                   for w in WHEELS}
        self.create_subscription(cim.DriveCommand, "/drive_command", self.on_cmd, 10)
        self.create_timer(self.dt, self.sim)
        self.create_timer(1.0 / float(p("publish_rate", 20.0)), self.publish)
        self.get_logger().info("fake elec wheels up: /drive_command -> /encoder_data_*")

    def on_cmd(self, m):
        def u(dirs, pwms, i):
            if i >= len(pwms) or i >= len(dirs):
                return 0.0
            return (1.0 if dirs[i] else -1.0) * min(1.0, abs(pwms[i]) / self.pwm_max)
        for i, w in enumerate(ORDER):
            self.u[w] = (u(m.explicit_direction, m.explicit_pwm, i),
                         u(m.drive_direction, m.drive_pwm, i))

    def sim(self):
        h = self.dt / 5
        for w in WHEELS:
            for _ in range(5):
                self.steer[w].step(self.u[w][0], h)
                self.drive[w].step(self.u[w][1], h)

    def publish(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.t_start is None:
            self.t_start = now
        booting = now - self.t_start < self.boot_delay
        for w in WHEELS:
            if booting:                      # like mobility_can before any MCU frame
                self.pubs[w].publish(self.msgs[w]())
                self.sc[w].publish(Int8MultiArray(data=[1, 1]))
                continue
            s, d = self.steer[w], self.drive[w]
            msg = self.msgs[w]()
            mag = int(round(s.pos * self.mag_cpr / (2 * math.pi) + self.mag_off[w])) % int(self.mag_cpr)
            quad = int(round(s.pos * self.quad_cpr / (2 * math.pi)))
            count = int(math.floor(d.pos * self.ticks / (2 * math.pi))) + self.count0
            count = (count + 32768) % 65536 - 32768          # mobility_can: signed int16
            setattr(msg, f"explicit_mag_{w}", mag)
            setattr(msg, f"explicit_quad_{w}", quad)
            setattr(msg, f"explicit_imu_{w}", int(round(s.vel / self.imu_scale)))
            setattr(msg, f"drive_quad_{w}", count)
            self.pubs[w].publish(msg)
            self.sc[w].publish(Int8MultiArray(data=[1, 1]))


def main():
    C.run(FakeWheels)


if __name__ == "__main__":
    main()
