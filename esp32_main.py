"""ESP32 program: read four ToF sensors through TCA9548A channels 4-7."""

from machine import I2C, Pin

from components.multiplexer import Multiplexer
from components.sensors import LaserDistanceSensor
from communication.spike_com_esp32 import add_channels, add_commands
from pupremote import PUPRemoteSensor
from components.leds import StatusLED


MUX_ADDRESS = 0x70
SENSOR_CHANNELS = (4, 5, 6, 7)

i2c = I2C(0, scl=Pin(4), sda=Pin(5))
multiplexer = Multiplexer(i2c, MUX_ADDRESS)

sensor_front = LaserDistanceSensor(
    i2c, multiplexer=multiplexer, channel=SENSOR_CHANNELS[0]
)
sensor_right = LaserDistanceSensor(
    i2c, multiplexer=multiplexer, channel=SENSOR_CHANNELS[1]
)
sensor_back = LaserDistanceSensor(
    i2c, multiplexer=multiplexer, channel=SENSOR_CHANNELS[2]
)
sensor_left = LaserDistanceSensor(
    i2c, multiplexer=multiplexer, channel=SENSOR_CHANNELS[3]
)

spike_esp32 = PUPRemoteSensor(power=True)
add_commands(spike_esp32)
add_channels(spike_esp32)

status_led = StatusLED()
status_led.set_warn()

try:
    while True:
        distance_front = sensor_front.get_distance()
        distance_right = sensor_right.get_distance()
        distance_back = sensor_back.get_distance()
        distance_left = sensor_left.get_distance()

        spike_esp32.update_channel(
            "chdst",
            distance_front,
            distance_right,
            distance_back,
            distance_left,
        )

        if spike_esp32.process():
            status_led.set_fine()
        else:
            status_led.set_warn()
finally:
    status_led.set_off()
