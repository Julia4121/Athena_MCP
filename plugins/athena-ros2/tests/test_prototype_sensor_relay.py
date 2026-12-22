import struct
from pathlib import Path

import pytest
from sensor_msgs.msg import Image, Imu

from ros_packages.sim_bringup.sim_bringup.sensor_relay import (
    ImuTiming,
    temperature_image,
)
from ros_packages.sim_bringup.sim_bringup.startup import (
    _sensor_bridges,
    _sensor_relay_arguments,
)


def test_dev_ros_imu_uses_recorded_cadence_and_arming_gap() -> None:
    timing = ImuTiming()
    samples = []
    for elapsed_ms in range(0, 161, 4):
        if elapsed_ms in (36, 40):
            timing.set_armed(True)
        raw = Imu()
        raw.header.stamp.nanosec = elapsed_ms * 1_000_000
        raw.linear_acceleration.x = float(elapsed_ms)
        raw.orientation.w = 1.0
        samples.extend(timing.samples(raw))
        assert raw.header.stamp.nanosec == elapsed_ms * 1_000_000
    stamps = [sample.header.stamp.nanosec for sample in samples]
    assert stamps[:5] == [0, 9_000_000, 18_000_000, 30_000_000, 125_907_000]
    assert samples[4].linear_acceleration.x == pytest.approx(125.907)
    assert samples[4].orientation.w == 1.0


def test_thermal_bridge_preserves_raw_topic_and_opt_in_temperature(tmp_path: Path) -> None:
    model = tmp_path / "drone.sdf"
    model.write_text('''<sdf><model><link>
        <sensor name="imu_sensor" type="imu"><topic>/sim/imu</topic></sensor>
        <sensor name="thermal-camera_sensor" type="thermal_camera"><topic>/thermal_camera/image</topic>
          <camera><image><format>L16</format></image></camera></sensor>
        </link></model></sdf>''')
    assert "/thermal_camera/image@sensor_msgs/msg/Image[gz.msgs.Image" in _sensor_bridges(model)
    assert _sensor_relay_arguments(model, False) == ([], ["--thermal-input", "/thermal_camera/image"])
    assert _sensor_relay_arguments(model, True) == (
        ["-r", "/sim/imu:=/athena/sim/raw_imu"],
        ["--imu-input", "/athena/sim/raw_imu", "--imu-output", "/sim/imu", "--thermal-input", "/thermal_camera/image"],
    )


def test_lepton_ros_image_converts_padded_big_endian_rows() -> None:
    raw = Image(width=1, height=2, step=4, encoding="mono16", is_bigendian=1,
                data=struct.pack(">HHHH", 27315, 0, 29815, 0))
    raw.header.frame_id = "thermal"
    output = temperature_image(raw)
    assert output.encoding == "32FC1"
    assert (output.width, output.height, output.step, output.header.frame_id) == (1, 2, 4, "thermal")
    assert struct.unpack("=ff", bytes(output.data)) == pytest.approx((0.0, 25.0))
