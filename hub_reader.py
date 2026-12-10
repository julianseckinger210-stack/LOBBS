from pybricks.parameters import Port
from pybricks.tools import wait

from position_math import calculate_position
from pupremote_hub import PUPRemoteHub


def connect_esp32():
    print("LOBBS_STATUS:Warte auf den ESP32 an Port F ...")
    for _ in range(20):
        try:
            return PUPRemoteHub(Port.F)
        except OSError as error:
            if not error.args or error.args[0] != 19:
                raise
            wait(500)

    raise RuntimeError(
        "Kein Gerät an Port F erkannt. ESP32 einschalten und PUPRemote-Programm starten."
    )


esp32 = connect_esp32()
esp32.add_channel("chdst", "HHHH")

while True:
    distance_front, distance_right, distance_back, distance_left = esp32.call(
        "chdst"
    )
    x, y = calculate_position(
        distance_front,
        distance_right,
        distance_back,
        distance_left,
    )

    print("LOBBS_POS:{},{}".format(x, y))
    wait(50)
