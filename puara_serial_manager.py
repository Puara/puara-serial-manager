"""Puara Serial Manager.

Controls the Puara devices connected to this computer, with OSC messages over USB.

Usage:
  puara_serial_manager.py list [--wait=<seconds>]
  puara_serial_manager.py send <message> [--wait=<seconds>]
  puara_serial_manager.py configure <wifiSSID> <wifiPSK> [<ipAddress> [<port>]]
  puara_serial_manager.py -h | --help
  puara_serial_manager.py -v | --version

Commands:
  list       Show the name of each device.
  send       Send a message such as '/Puara_001/info' or '/*/ping', and show the replies.
  configure  Give a network, and optionally an OSC destination, to each device. The command
             keeps running, and also configures the devices connected later.

Options:
  --wait=<seconds>  How long to look for the devices [default: 6].
  -h --help         Show this screen.
  -v --version      Show version.
"""

# Standard libraries
from concurrent.futures import ThreadPoolExecutor
from fnmatch import fnmatchcase
import re
import sys
import threading
import time

# Third-party libraries
from docopt import docopt
from pythonosc.osc_message import OscMessage, ParseError
from pythonosc.osc_message_builder import OscMessageBuilder
import serial
from serial.tools import list_ports

BAUDRATE = 115200
PING_TIMEOUT_SECS = 2.0
# time for a device to connect to its network and start to answer
BOOT_TIMEOUT_SECS = 60.0
# a WiFi scan takes a few seconds
REPLY_TIMEOUT_SECS = 15.0

# SLIP framing (OSC 1.1), see https://puara.github.io/puara-module/usb_control.html
END, ESC = b"\xc0", b"\xdb"


class PuaraSerialException(Exception):
    pass


class Device:
    """A Puara device on an open serial port."""

    def __init__(self, port_name):
        self.name = None
        self.port = serial.Serial(port_name, BAUDRATE, timeout=PING_TIMEOUT_SECS, exclusive=True)

    def __str__(self):
        return f"{self.name} ({self.port.port})"

    def close(self):
        self.port.close()

    def send(self, address, *arguments):
        builder = OscMessageBuilder(address)
        for argument in arguments:
            builder.add_arg(argument)
        packet = builder.build().dgram
        packet = packet.replace(ESC, ESC + b"\xdd").replace(END, ESC + b"\xdc")
        self.port.write(END + packet + END)

    def receive(self, timeout):
        """Return the next message, or None when nothing arrives before the timeout."""
        self.port.timeout = timeout
        self.port.read_until(END)  # skips the debug output
        while True:
            packet = self.port.read_until(END)
            if not packet.endswith(END):
                return None
            packet = packet[:-1].replace(ESC + b"\xdc", END).replace(ESC + b"\xdd", ESC)
            try:
                return OscMessage(packet)
            except ParseError:
                pass  # noise, and its last byte starts the next frame

    def ping(self):
        """Ask for the name of the device. Return False when nothing answers."""
        self.send("/*/ping")
        reply = self.receive(PING_TIMEOUT_SECS)
        if reply is None or not reply.address.endswith("/ping"):
            return False
        self.name = reply.params[0]
        return True

    def request(self, command, *arguments):
        """Send a command and return its replies as {address after the name: value}."""
        prefix = f"/{self.name}/"
        self.send(prefix + command, *arguments)
        replies = {}
        while True:
            reply = self.receive(REPLY_TIMEOUT_SECS)
            if reply is None:
                raise PuaraSerialException(f"{self} does not answer to {command}")
            if reply.address == prefix + "error":
                raise PuaraSerialException(f"{self}: {reply.params[0]}: {reply.params[1]}")
            replies[reply.address[len(prefix):]] = reply.params[0] if reply.params else None
            if reply.address == prefix + command:
                return replies

    def send_text(self, message):
        """Send a message in text form, and yield the replies in the same form."""
        command = message_parts(message)[1]
        self.port.reset_input_buffer()
        self.port.write(message.encode("utf-8") + b"\n")
        self.port.timeout = REPLY_TIMEOUT_SECS
        while True:
            text = self.port.read_until(b">>>").decode("utf-8", "replace")
            if not text.endswith(">>>"):
                raise PuaraSerialException(f"{self} does not answer to {message}")
            reply = text[:-3].rpartition("<<<")[2]
            yield reply
            if message_parts(reply)[1] in (command, "error"):
                return


def message_parts(message):
    """Return the device name and the command of a message in text form."""
    match = re.match(r'\s*(?:"/([^"/]*)/([^"]*)"|/([^\s/]*)/(\S*))', message)
    if match is None:
        raise PuaraSerialException(f"expected a message such as '/*/ping', got '{message}'")
    return (match[1], match[2]) if match[1] is not None else (match[3], match[4])


def usb_ports():
    return [port for port in list_ports.comports() if port.vid is not None]


def find_devices(wait):
    """Open the USB serial ports, and return the devices that answer."""
    def find(port):
        try:
            device = Device(port.device)
        except serial.SerialException as e:
            print(f"Could not open {port.device}: {e}", file=sys.stderr)
            return None
        # a board that restarts when the port opens needs more than one attempt
        deadline = time.monotonic() + wait
        while time.monotonic() < deadline:
            if device.ping():
                return device
        device.close()
        return None

    ports = usb_ports()
    if not ports:
        return []
    with ThreadPoolExecutor(len(ports)) as pool:
        return [device for device in pool.map(find, ports) if device]


def configure(device, ssid, psk, ip_address=None, osc_port=None):
    """Send the values that differ, save them, and restart the device."""
    changes = {"config": {"wifiSSID": ssid, "wifiPSK": psk}, "settings": {}}
    if ip_address is not None:
        changes["settings"]["oscIP"] = ip_address
    if osc_port is not None:
        changes["settings"]["oscPORT"] = int(osc_port)

    changed = False
    for group, values in changes.items():
        current = device.request(group)
        different = []
        for key, value in values.items():
            if f"{group}/{key}" not in current:
                print(f"{device} has no setting {key}")
            elif current[f"{group}/{key}"] != value:
                device.request(f"{group}/{key}", value)
                different.append(key)
        if different:
            device.request(f"write{group}")
            print(f"{device}: saved {', '.join(different)}")
            changed = True
    if changed:
        device.request("reboot")
        print(f"{device} restarts with its new configuration")
    else:
        print(f"{device} is already configured")


def configure_all(*values):
    """Configure each device that is or gets connected, until the user stops the program."""
    def run(port):
        device = None
        try:
            device = Device(port.device)
            deadline = time.monotonic() + BOOT_TIMEOUT_SECS
            while not device.ping():
                if time.monotonic() > deadline:
                    raise PuaraSerialException("no answer from a device with puara-module 2.0.0 or later")
            configure(device, *values)
        except (serial.SerialException, PuaraSerialException) as e:
            print(f"Could not configure {port.device}: {e}", file=sys.stderr)
        finally:
            if device:
                device.close()

    print("Waiting for devices")
    known = set()
    while True:
        ports = {port.device: port for port in usb_ports()}
        for name in ports.keys() - known:
            threading.Thread(target=run, args=[ports[name]], daemon=True).start()
        # a disconnected port is forgotten, so the next device on it is configured too
        known = set(ports)
        time.sleep(1)


def main():
    args = docopt(__doc__, version="Puara Serial Manager 2.0")
    if args["configure"]:
        configure_all(args["<wifiSSID>"], args["<wifiPSK>"], args["<ipAddress>"], args["<port>"])
        return

    if args["send"]:
        name = message_parts(args["<message>"])[0]
    devices = find_devices(float(args["--wait"]))
    if not devices:
        raise PuaraSerialException("no device found")
    if args["list"]:
        for device in devices:
            print(f"{device.port.port}: {device.name}")
        return
    matches = [device for device in devices if fnmatchcase(device.name, name)]
    if not matches:
        found = ", ".join(device.name for device in devices)
        raise PuaraSerialException(f"no device named {name} (found {found})")
    for device in matches:
        for reply in device.send_text(args["<message>"]):
            print(reply)


if __name__ == "__main__":
    try:
        main()
    except PuaraSerialException as e:
        sys.exit(str(e))
    except KeyboardInterrupt:
        pass
