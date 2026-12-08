# Serial command protocol (draft)

Baud: 115200 · Line ending: `\n` · Units: degrees, mm

| Command | Meaning | Validation | Reply |
| --- | --- | --- | --- |
| `S <joint> <angle_deg>` | Set one joint | Known joint, numeric, within calibrated limits | `ACK` / `ERR <reason>`, then `DONE` |
| `XY <x_mm> <y_mm>` | Cartesian target | Numeric, reachable, joint + workspace limits, branch policy | Chosen branch + angles, or `ERR` |
| `SPEED <value>` | Set speed/profile | Bounded, explicit units | Active setting |
| `HOME` | Safe homing | Allowed only from defined states | Progress, `DONE` or `FAULT` |
| `STOP` | Stop/hold, clear queue | Always accepted, highest priority | Immediate `ACK` + state |
| `STATUS` | Report state | — | State, positions, speed, last error, link health |
| `RESET_FAULT` | Clear fault | Safe condition + operator action | New state; never replays the failed command |

TODO: error codes, sequence numbers / timestamps, watchdog timeout value.

## Firmware Implementation Details (P2)

Updated: 08/12/2026

The following describes the current AI-assisted Arduino firmware implementation. Compilation was successful on the Arduino Nano using Arduino IDE 2.3.6. Hardware functionality remains untested.

### Communication settings

- Baud rate: 115200
- Line ending: `\n`
- Joint angles: degrees
- Cartesian coordinates: millimetres
- Maximum command length: 95 characters
- Joint commands support both `S 2 90` and legacy GUI syntax `S2 90`.

### Joint limits

| Joint | Servo | Minimum | Maximum |
| --- | --- | --- | --- |
| 0 | Base | 0° | 180° |
| 1 | Swing | 10° | 170° |
| 2 | Arm One | 0° | 180° |
| 3 | Arm Two | 0° | 180° |
| 4 | Gripper | 30° | 150° |

These limits are provisional and require physical calibration.

### Additional commands

| Command | Meaning | Reply |
| --- | --- | --- |
| `PING` | Refresh communication watchdog | `ACK PING` |
| `ARM` | Request servo activation after commissioning | `ACK ARM` or `ERR ARM_LOCKED` |

### Speed and timeout

- Speed range: 5–30 degrees per second.
- Default speed: 10 degrees per second.
- Motion update interval: 20 ms.
- Communication watchdog timeout: 2000 ms during movement.
- The host should send `PING` or `STATUS` at least once per second during movement.
- Commands requesting movement while busy are rejected.

### Controller states

- `IDLE`: Waiting for commands.
- `MOVING`: Executing a movement.
- `STOPPED`: Movement stopped.
- `FAULT`: An error has occurred.

### Error responses

| Error | Meaning |
| --- | --- |
| `ERR JOINT_FORMAT` | Invalid joint command |
| `ERR JOINT_LIMIT` | Angle outside permitted limits |
| `ERR SPEED_RANGE` | Invalid speed setting |
| `ERR WORKSPACE` | Target outside provisional workspace |
| `ERR UNREACHABLE` | Target outside mathematical reach |
| `ERR NO_FEASIBLE_IK_PATH` | No feasible IK path found |
| `ERR TIMEOUT` | Communication timeout |
| `ERR COMMISSIONING_LOCK` | Movement blocked pending approval |
| `ERR ARM_LOCKED` | Servo activation not permitted |
| `ERR NOT_IDLE` | Controller is not idle |
| `ERR UNKNOWN_OR_MALFORMED_COMMAND` | Invalid or unsupported command |

This is a summary of the implemented error responses.

### Safety and outstanding work

- Firmware starts disarmed.
- Hardware and path approval locks remain disabled.
- STOP holds the last commanded PWM position and is not an emergency power disconnect.
- Reported servo positions are commanded estimates, not measured positions.
- Successful movement commands are designed to return ACK followed by DONE.
- Physical calibration, collision validation and safe HOME position verification remain outstanding.
- Preliminary inverse kinematics requires integration with the teammate's IK implementation.
- Sequence numbers and timestamp handling have not yet been implemented.
- Serial communication and physical movement have not yet been tested.

