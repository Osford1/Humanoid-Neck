# Humanoid neck: two-motor differential pitch and yaw

**Two Dynamixel servos drive one 2-DOF head: they spin the same way and the head yaws, they spin
opposite ways and it nods.** This is the bench code I wrote to drive that mechanism over a U2D2 from a
laptop, one command at a time from the terminal.

It is a lab script, not a library. There is no trajectory planner, no ROS node and no test suite; it is
the thing I used to prove the mechanism and the differential mapping worked before the neck went on the
robot.

![Neck mechanism moving](docs/images/neck-mechanism.gif)

## What it does

- Opens a U2D2 serial port and reads the operating mode of both servos.
- Asks for an operating mode for each servo, then sets profile acceleration and velocity.
- Captures both servos' present positions as the centre, so `0 0` means "hold the pose at launch".
- Takes `yaw pitch` in head degrees, turns them into two motor goals, and sends both in one
  `GroupSyncWrite` packet.

## Hardware

| Item | What I used |
| --- | --- |
| Servos | 2 × Dynamixel on Protocol 2.0 (the code uses the Protocol 2.0 control table: torque 64, goal 116, present position 132). The CAD models MX-28AT; which model was built is still marked CHECK in `cad/BOM.md` |
| IDs | `DXL_ID_1 = 1`, `DXL_ID_2 = 2` |
| Interface | U2D2, daisy-chained: motor 1 ↔ motor 2, motor 1 → U2D2 |
| Gears | 23-tooth pinion on each motor into a 40-tooth gear (ratio 1.739) |
| Baud | 57600 |
| Port | `COM4` on my machine; change `DEVICENAME` |

### Wiring

1. Mount both servos into the head mechanism.
2. Daisy-chain the two servos.
3. Connect servo 1 to the U2D2, U2D2 to the laptop.
4. Power the servos from their own supply, not from the U2D2's USB rail.

## Software requirements

- Python 3 (dry-run checked with 3.13)
- [`dynamixel-sdk`](https://pypi.org/project/dynamixel-sdk/) (checked with 4.1.0), listed in
  `requirements.txt`

## Installation

```bash
git clone https://github.com/Osford1/Humanoid-Neck.git
cd Humanoid-Neck
python -m venv .venv
# Windows: .venv\Scripts\activate    Linux/macOS: source .venv/bin/activate
pip install -r requirements.txt
```

Or build the SDK from source: `git clone https://github.com/ROBOTIS-GIT/DynamixelSDK.git`, then
`cd DynamixelSDK/python && pip install .`

## Usage

```bash
python basicNeck.py
```

The script then:

1. opens the port at 57600 and reports success or exits,
2. reads the operating mode of both servos,
3. **asks for the operating mode twice, once per servo**: enter `4` (Extended Position Control) both
   times. This is interactive because I wanted the other modes reachable without editing the file,
4. turns torque off, sets mode, profile acceleration and profile velocity, turns torque on,
5. reads both servos' present position and calls that the **centre**, so `0 0` means "stay where you
   are", not "go to a fixed home",
6. prompts `yaw pitch >` in degrees, and keeps prompting until you type `q`,
7. on exit, disables torque on both servos and closes the port.

```text
yaw pitch > 30 0      # yaw 30° left/right
yaw pitch > 0 -15     # nod 15° down
yaw pitch > 20 10     # both at once
yaw pitch > q
```

Torque stays **on** while the prompt is open, so the servos hold the last goal between commands. It is
turned off only when you quit, so support the head before typing `q` if it is not counterbalanced.

### Knobs

Everything worth changing is a module constant at the top of `basicNeck.py`:

| Constant | Default | What it does |
| --- | --- | --- |
| `DXL_ID_1`, `DXL_ID_2` | 1, 2 | servo IDs |
| `BAUDRATE` | 57600 | bus speed; must match both servos |
| `DEVICENAME` | `"COM4"` | serial port (`/dev/ttyUSB0` on Linux) |
| `TEETH_SMALL`, `TEETH_LARGE` | 23, 40 | gear teeth; sets `GEAR_RATIO` |
| `PROFILE_ACCELERATION` | 20 | ramp-up; higher accelerates harder |
| `PROFILE_VELOCITY` | 200 | cruise speed; higher is faster |
| `COUNTS_PER_TURN` | 4096.0 | encoder counts per motor revolution |

Degrees → motor counts is `angle × GEAR_RATIO × COUNTS_PER_DEGREE`; at the defaults one head degree is
about 19.8 counts, so the smallest command the mechanism can resolve is well under a tenth of a degree.

## Project structure

```text
basicNeck.py        main script: setup, centre capture, yaw/pitch prompt loop
initialize.py       helpers: torque, operating mode, profiles, gains, position read, sync write
requirements.txt    Python dependency
cad/
  neck-differential.step   full neck assembly, including the two servos for fit
  stl/                     printed parts; sizes in stl/parts.csv
  BOM.md                   draft bill of materials (items marked CHECK still to confirm)
docs/images/, docs/videos/ photos, renders and the bench clip
```

## How it works: the differential

Hold the head in your hands and look down the axis:

| Motor 1 | Motor 2 | Head does |
| --- | --- | --- |
| turns +θ | turns +θ | **yaws** by θ (spins left/right) |
| turns +θ | turns −θ | **pitch** by θ (nods up/down) |

So every command is decomposed into two motor goals:

```python
goal1 = center1 + yaw_ticks + pitch_ticks
goal2 = center2 + yaw_ticks - pitch_ticks
```

That is `yaw_pitch_control_and_send()` in `initialize.py`. The two motors are written in one
`GroupSyncWrite` packet so they start on the same bus frame; writing them one after the other makes the
head twitch between the two commands.

**Draw the sign convention on the bench before you command anything.** The mapping above is what the
mechanism does with the current gear train; if you flip a motor's direction, yaw and pitch swap.

## Known issues and limitations

- Worked on the bench with both servos and the head mechanism. Not tested on the assembled robot.
- No motion smoothing and no limits check: commanding a large yaw from an extreme pose will drive a
  servo into its mechanical stop. Add soft limits before this runs unattended.
- `read_current_position()` in `initialize.py` calls `packetHandler.getPacketError()`, which
  DynamixelSDK 4.1.0 does not have (it is `getRxPacketError()`). If a servo returns an error while the
  centre is captured, you get an `AttributeError` instead of the servo's error message.
- The PID gain helpers exist in `initialize.py` but `basicNeck.py` does not call them; the servos use
  whatever gains they already hold.

### Troubleshooting (errors I actually hit)

| Symptom | Cause | Fix |
| --- | --- | --- |
| `failed to open the port` | wrong `DEVICENAME`, or the U2D2 is not enumerated | check Device Manager for the COM number; on Linux `ls /dev/ttyUSB*` |
| `Failed to change the baudrate` | servo baud ≠ `BAUDRATE` | set both servos to 57600 in Dynamixel Wizard |
| `[TxRxResult] There is no status packet!` | daisy chain reversed, or only one servo powered | servo 1 → U2D2, servo 2 chained off servo 1 |
| head snaps to a random pose on start | you answered `0 0` expecting a home pose | `0 0` holds the pose at launch; a centre is captured, not commanded |
| head twitches between two poses | goals written separately | use the sync write; do not add a second `write4ByteTxRx` in the loop |
| servos go slack | torque is off on exit | expected: the script disables torque before closing the port |

## Pictures

![Neck differential, CAD](docs/images/neck-differential-cad.png)
*The differential in CAD.*

![Neck mechanism, assembled](docs/images/neck-mechanism-assembled.jpg)
*Built mechanism on the bench: red-printed head shell on the blue base, servos and wiring visible.*

![Neck mechanism, CAD](docs/images/neck-mechanism-cad.png)
*The mechanism as modelled: boxy base, top plate, two side gear housings and the motor at the bottom.*

![Neck mechanism, section](docs/images/neck-mechanism-section.png)
*Section through the same assembly: motors, gearing and the central housing.*

![Neck mechanism, top view](docs/images/neck-mechanism-top-view.png)
*Top view with the cover plate on.*

[Video: neck-mechanism.mp4](docs/videos/neck-mechanism.mp4) (the clip at the top of this page).

## CAD

Exported from Fusion; units are millimetres. The mechanism is the MSP team's design (see Credits).
`cad/BOM.md` is a draft; items marked CHECK still need confirming.

> An earlier README called the script `head_pitch_yaw_control.py`. The file in the repo is
> `basicNeck.py`.

## Credits

Built for the University of Melbourne MSP humanoid's neck mechanism: the mechanism and the gear train
are the team's, the control code here is mine. Servo API from
[ROBOTIS DynamixelSDK](https://github.com/ROBOTIS-GIT/DynamixelSDK) (Apache-2.0). The operating-mode
name table in `initialize.py` follows the Robotis control-table documentation.

MIT, see `LICENSE`.
