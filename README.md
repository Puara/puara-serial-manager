# Puara Serial Manager

Controls the [Puara](https://github.com/Puara/puara-module) devices connected to a computer, with OSC messages over USB. It works on Linux, macOS and Windows, and needs devices with puara-module 2.0.0 or later.

## Install

```
git clone https://github.com/Puara/puara-serial-manager.git
cd puara-serial-manager
python3 -m venv env
source env/bin/activate
python -m pip install -r requirements.txt
```

On Windows, use `py -m venv env` and `env\Scripts\activate` for the third and fourth lines.

## Use

Show the name of each device:

```
python puara_serial_manager.py list
```

Send a message. The device name accepts the wildcards `*` and `?`, so `/*/ping` reaches every device. The quotes keep the shell from replacing the `*`.

```
python puara_serial_manager.py send '/*/ping'
python puara_serial_manager.py send '/Puara_001/info'
python puara_serial_manager.py send '/Puara_001/settings/oscPORT 9000'
python puara_serial_manager.py send '/Puara_001/writesettings'
```

[Control over USB](https://puara.github.io/puara-module/usb_control.html) lists the messages.

Give a network to every device, and optionally the address and the port that receive its OSC messages (the settings `oscIP` and `oscPORT`). The command keeps running, and also configures the devices connected later.

```
python puara_serial_manager.py configure "network name" "network password" 192.168.5.1 8000
```

`install_service.sh` runs this command as a service on a Media Processing Unit (MPU). Change the network in `puara-serial-manager.service` first.

## Earlier Versions

[Release 0.1](https://github.com/Puara/puara-serial-manager/releases/tag/0.1) works with puara-module 0.3 and earlier, and has the `SerialManager` class for Python programs (for example the [T-Tree](https://github.com/IDMIL/T-Tree)).

The `wired` folder is a separate tool, which turns the serial data of wired T-Sticks into OSC messages (`python -m wired.tstick_serial --help`).
