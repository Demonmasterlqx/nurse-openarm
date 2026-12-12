# openarm_face

The node exposes `/openarm/face/set_expression` using the typed
`openarm_control_msgs/srv/SetFaceExpression` service. The accepted expression
values are `eyes`, `serious`, `smile`, `wink` and `think`.

Launch a fake backend for acceptance checks:

```bash
ros2 launch openarm_face openarm_face.launch.py use_fake_hardware:=true
ros2 service call /openarm/face/set_expression openarm_control_msgs/srv/SetFaceExpression "{expression: smile}"
```

Use a real Uno with its USB serial device:

```bash
ros2 launch openarm_face openarm_face.launch.py serial_port:=/dev/ttyACM0
```

The real backend opens the port on the first valid request, waits for the Uno
USB reset window, and keeps the 9600 8N1 connection open. Each valid call writes
exactly one ASCII byte, including repeated expressions. `status: submitted` means
the local write completed. The firmware has no acknowledgement protocol, so a
write or service timeout reports `unconfirmed` and is never retried.

The fake backend accepts the same five values and reports `submitted` without
opening a serial port.
