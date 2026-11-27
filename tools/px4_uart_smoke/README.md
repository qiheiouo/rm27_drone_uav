# PX4 UART smoke test

`px4_uart_smoke` is a Linux-only, hardware-boundary diagnostic. It opens one
explicit serial device with POSIX `termios`, parses MAVLink bytes, and reports
frame, heartbeat, error, rate, and message-ID statistics. Every valid frame is
also passed through the repository's `px4_mavlink_adapter`; the summary reports
whether the real stream produced fresh `FlightState` and IMU samples, plus PX4
link/armed/Offboard feedback. It does not run `NavRuntime` or `NavApp`.

The default is receive-only:

```bash
./build/px4/px4_uart_smoke \
  --device /dev/ttySx \
  --baud 115200 \
  --duration 10
```

Optional transmit flags are limited to companion-computer `HEARTBEAT` and
`PING`:

```bash
./build/px4/px4_uart_smoke \
  --device /dev/ttySx \
  --baud 115200 \
  --duration 10 \
  --send-heartbeat \
  --send-ping
```

The executable contains no arm/disarm, mode change, command-long, setpoint,
trajectory, actuator, or motor transmission path. Before opening a GPIO UART,
confirm its physical pins, device-tree mux, Linux device, ownership, baud rate,
PX4 MAVLink instance, shared ground, and propeller-free state. Do not use a UART
owned by a console, Bluetooth service, or another process.
