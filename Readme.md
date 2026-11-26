# PI C863.12 Tango device server
This a Tango device server written in PyTango for a PI C-863.12 Mercury controller using the RS232 serial interface.

# Getting Started
This Tango device server is meant to run on, e.g., a Raspberry PI connected to the PI C-863.12 Mercury controller via a RS232 serial to USB converter.

# Installation
## USB Serial converter
Create a udev rule in order to mount the USB Serial converter always under the same link, e.g. ```/dev/ttyPIMercury```.

First check the VendorID, ProductID, and SerialNumber using ```dmesg```. Then add a new udev rule:
```
sudo nano /etc/udev/rules.d/55-usbcom.rules
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a72", ATTRS{idProduct}=="1007", ATTRS{serial}=="11KK5DG!", SYMLINK+="ttyPIMercury", MODE="0666"
```
Reload and apply the udev rule by
```
sudo udevadm control --reload
sudo udevadm trigger --action=add
```

## Tango Configuration
The ```PIC863Mercury``` Class requires to set the following properties:
- Port (e.g., ```/dev/ttyPIMercury```)
- Baudrate (e.g., ```115200```)
- CtrlID (e.g., ```1,2,3,...```)
- Axis (e.g., ```1,2,3,...```)
- NeedsServo (determines if the connected stage needs to enable SERVO mode in order to operate, ```True``` or ```False```)

## Serial communication
Responses are read through their terminating newline, including all lines of a
multi-line GCS response. Commands without a response are followed directly by
`ERR?`; queries are followed by `ERR?` after their response has been read.
An explicit `ERR?` is not repeated. Controller errors are reported as command
failures, except for the status-register query, which retains its existing
status reporting behavior.
An abort (`#24`) or `STP` normally sets error 10; this expected result is
cleared without reporting a failure.

The serial response timeout is one second per line (`TIMEOUT` in the device
class). A timeout, malformed error response, or serial failure leaves the
connection unsynchronized; subsequent commands fail rather than risk treating
a late response as the next command's reply. After resolving the cause and
allowing any late responses to arrive, close and reopen the connection to
discard buffered input. Verify the controller state before resuming motion:
a timed-out command may already have executed. While unsynchronized, this
server also rejects `StopMove` and `Abort`; use the installation's independent
emergency stop if motion must be stopped before communication is restored.

The C-863 manual documents [GCS response framing](https://www.manualslib.de/manual/817700/Physik-Instrumente-Mercury-C-863.html?page=165)
and [single-character commands](https://www.manualslib.de/manual/817700/Physik-Instrumente-Mercury-C-863.html?page=164).
`ERR?` reads and clears the error; checking it after commands preserves error
attribution, but these sources do not establish that it must be read before
every subsequent command.

## Authors
Martin Hennecke
