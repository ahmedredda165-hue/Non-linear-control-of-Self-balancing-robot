# Non-linear-control-of-Self-balancing-robot
Developing a non linear control of 2-wheeled self-balancing robot with sliding mode control and raspberry pi 4 and arduino Uno 
[README.md](https://github.com/user-attachments/files/36612192/README.md)
# Team 11 self-balancing robot: Raspberry Pi 4 program

The **Uno** reads the MPU6050 and drives the L298N every 5 ms. The **Pi** computes the balance
sliding mode controller for every sample and sends back the motor duty. There are no encoders:
the wheel speed is estimated from the motor model, and position is not controlled (the robot can
drift slowly).

```
every 5 ms   Uno: IMU -> safety -> apply duty(k-1) -> send STATE(k)
             Pi : STATE(k) -> wheel-speed estimate -> SMC -> torque to duty -> send CMD(k)
```

Sliding surface (MCTR903 procedure, sliding poles at -8):  s = 3.458 x_hat_dot + 5.4951 theta + theta_dot

## 1. One-time setup on the Pi

1. Raspberry Pi OS (64-bit), SSH and Wi-Fi enabled.
2. Copy this folder to the Pi, then from inside it:
   ```
   sh setup/setup_pi.sh          # tools, serial permissions, /dev/robot_uno, build
   ```
   Log out and back in.
3. `make test` must print `stable` for every counted case.
4. Check your settings in `config/robot.conf` (battery voltage, `theta_offset_deg`, gains).

## 2. Make it start by itself at power-on (run once)

```
sh setup/install_autostart.sh
```

From then on, every time the Pi powers on:

1. **Switch the motor battery on**, power the Pi (and so the Uno).
2. **Keep the robot still** (lying down or leaning on something) while the Pi boots and the Uno
   calibrates. The Uno LED blinks fast for about 2 s, then slowly: it is ready.
3. **Hold the robot upright** (within 5 degrees of its balance point) for 1 second.
   It arms by itself (LED solid) and starts balancing. Let go.
4. If it falls past 45 degrees, the motors switch off. Lift it upright again for 1 s and it
   re-arms by itself.

To stop: switch the motor battery off, or lay the robot down (it will not re-arm while lying).

Useful over SSH (optional):
```
journalctl -u robot -f             # live output
sudo systemctl stop robot          # stop it, e.g. to run ./robot_pi by hand
sudo systemctl start robot         # start it again
sudo systemctl disable --now robot # turn auto-start off
```
Run logs are saved to `logs/` when the service stops cleanly (`systemctl stop`), not when the
power is cut.

## 3. Running it by hand (tuning)

Stop the service first (`sudo systemctl stop robot`), then from this folder:

| Command | What it does |
|---|---|
| `./robot_pi -m` | Monitor mode: never balances. Link, IMU and sign checks; `spin 0.5` motor test |
| `./robot_pi` | Balance; type `a` + Enter to arm |
| `./robot_pi -a` | Auto-arm, as the service runs it |

Keyboard commands: `a` arm, `d` disarm, `spin <duty>` 1 s motor test (wheels in the air),
`set <name> <value>` live tuning (e.g. `set phi_b 1.5`), `show`, `q` quit and save the log.

Tuning: vibration -> raise `phi_b` (1.5, 2, 3); too soft -> lower `phi_b` or raise `K_b` a little
(no point above about 8, the TT motors' limit); rolls steadily one way -> adjust
`theta_offset_deg` by 0.5 (rolls toward the front -> lower it).

## Files

| Path | What it is |
|---|---|
| `src/main.c` | Start-up, event loop, one control step per packet (`on_state`), auto-arm, commands, logging |
| `src/smc.c` | SMC law (`smc_compute`), wheel-speed estimate, torque to duty (eq. 36) with the L298N loss |
| `src/params.c`, `config/robot.conf` | All settings; old encoder settings in an old robot.conf are ignored |
| `src/protocol.h` | Packet format (identical copy in the Uno sketch folder) |
| `src/serial_port.c`, `src/logger.c` | Serial link; run log written to CSV |
| `tests/sim_closed_loop.c` | Offline test of the same controller code on the nonlinear model |
| `setup/` | Pi setup, udev rule, auto-start installer |

## Safety built in

- Uno disarms on: tilt past 45 degrees, 3 missed replies from the Pi (15 ms), 3 failed IMU
  reads, stop button (D12). A 60 ms hardware watchdog switches the motors off if the Uno freezes.
- Arming only within `arm_window_deg` (5 degrees) of the balance point. Old faults are cleared
  automatically before arming.
- Duty is limited to 0.7 to protect the TT motors. Keep a hand near the battery switch.
