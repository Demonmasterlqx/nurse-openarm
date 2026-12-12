# openarm_face

The node exposes `/openarm/face/set_expression` using the typed
`openarm_control_msgs/srv/SetFaceExpression` service. The accepted expression
values are `eyes`, `serious`, `smile`, `wink` and `think`.

Launch a fake backend for acceptance checks:

```bash
ros2 launch openarm_face openarm_face.launch.py use_fake_hardware:=true
ros2 service call /openarm/face/set_expression openarm_control_msgs/srv/SetFaceExpression "{expression: smile}"
```

The default real port is `/dev/ttyOpnenArmFacePort`. The udev rule grants all
users read and write access to the FT232R adapter with serial `A5069RR4`.
Install it once on the robot after building the package:

```bash
sudo install -m 0644 "$(ros2 pkg prefix --share openarm_face)/udev/99-openarm-face.rules" /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger --action=change --settle --subsystem-match=tty --property-match=ID_SERIAL_SHORT=A5069RR4
stat -Lc '%n %a' /dev/ttyOpnenArmFacePort
ros2 launch openarm_face openarm_face.launch.py
```

Pass `serial_port:=...` to select a different port.

The real backend opens the port on the first valid request, waits for the Uno
USB reset window, and keeps the 9600 8N1 connection open. Each valid call writes
exactly one ASCII byte, including repeated expressions. `status: submitted` means
the local write completed. The firmware has no acknowledgement protocol, so a
write or service timeout reports `unconfirmed` and is never retried.

The fake backend accepts the same five values and reports `submitted` without
opening a serial port.
