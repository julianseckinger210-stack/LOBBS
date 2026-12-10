import ustruct as struct

from pybricks.iodevices import PUPDevice


class PUPRemoteHub:
    def __init__(self, port):
        self.device = PUPDevice(port)
        self.channels = {}

    def add_channel(self, name, to_hub_fmt):
        mode_index = len(self.channels)
        modes = self.device.info()["modes"]
        if mode_index >= len(modes):
            raise RuntimeError("ESP32 meldet den PUPRemote-Kanal nicht.")

        remote_mode = modes[mode_index]
        if len(remote_mode) < 2:
            raise RuntimeError(
                "Ungültige PUPRemote-Modusbeschreibung: {!r}".format(remote_mode)
            )

        remote_name = remote_mode[0]
        remote_size = remote_mode[1]
        expected_size = struct.calcsize(to_hub_fmt)
        if remote_name.rstrip() != name or remote_size != expected_size:
            raise RuntimeError(
                "PUPRemote-Kanal passt nicht: erwartet {} mit {} Byte, "
                "ESP32 meldet {} mit {} Byte.".format(
                    name,
                    expected_size,
                    remote_name.rstrip(),
                    remote_size,
                )
            )

        self.channels[name] = (mode_index, to_hub_fmt)

    def call(self, name):
        mode_index, data_format = self.channels[name]
        data = self.device.read(mode_index)
        raw_data = struct.pack("{}b".format(len(data)), *data)
        data_size = struct.calcsize(data_format)
        return struct.unpack(data_format, raw_data[:data_size])
