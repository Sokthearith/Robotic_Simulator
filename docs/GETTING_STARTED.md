# 🚀 Getting Started

New to robotics? Start here. You don't need any hardware.

> **What works today:** the app, and any robot you describe in a file
> (parts 1 and 2), and hardware mode with a simulated device, including
> moving it. A real board is 🟡: the firmware builds in CI and passes its
> tests on the PC; the bench tests on real boards are pending.

---

## Part 1: Run the app (5 minutes)

### 1. Get the code

```bash
git clone https://github.com/Sokthearith/Robotic_Simulator.git
```

```bash
cd Robotic_Simulator
```

### 2. Install it (once)

You need **Python 3.11 or newer** (check with `python3 --version`) and
**Node.js 20 or newer** (`node --version`). Node is only used once, to build
the user interface; after that the app runs offline with Python alone.

```bash
python3 -m venv .venv
```

```bash
source .venv/bin/activate
```

On Windows the second command is `.venv\Scripts\activate`.

```bash
pip install -e backend
```

```bash
npm --prefix frontend ci
```

```bash
npm --prefix frontend run build
```

### 3. Start it

```bash
robotic-simulator
```

Your browser opens **http://localhost:8000**. If it doesn't, open that address
yourself. (Next time, just activate the `.venv` and run `robotic-simulator`.)

### 4. Play

| Try this | What you're learning |
|---|---|
| Choose **6-DOF Articulated Arm** or **4-DOF SCARA Assembly Robot** in the **Robot** menu | Different robot *configurations* |
| Click **Move joints (FK)** and drag a joint slider | **Forward kinematics:** joint angles → where the hand ends up |
| Click **Move the tool (IK)** and move the X/Y/Z target sliders | **Inverse kinematics:** where you want the hand → joint angles |
| Under **Play a path**, pick **Circle**, **Pick and place** or **3D Lissajous** | Trajectories: IK solved many times per second |
| Push a joint to an extreme until parts turn **red** | Collision (interference) checking |
| Click **Light mode** to switch the theme | — |

Not sure what a word means? See the [glossary](GLOSSARY.md).

### 5. Stop it

Press `Ctrl+C` in the terminal.

> The original single-file prototype still runs too, if you're curious:
> `python3 legacy/v4/robot_visualizer_4.py` (it needs internet for its 3D library).

---

## Part 2: Going further

### Make your own robot

A robot is a small text file. This is a two-link arm you could write
yourself:

```yaml
schema: robot-description/0.1
name: my_first_arm
base_link: base

links:
  - name: base
    visuals: [{shape: cylinder, radius: 0.05, length: 0.10, origin: {xyz: [0, 0, 0.05]}}]
  - name: upper_arm
    visuals: [{shape: box, size: [0.30, 0.04, 0.04], origin: {xyz: [0.15, 0, 0]}}]
  - name: forearm
    visuals: [{shape: box, size: [0.25, 0.03, 0.03], origin: {xyz: [0.125, 0, 0]}}]

joints:
  - name: shoulder                   # rotates the upper arm…
    type: revolute
    parent: base
    child: upper_arm
    origin: {xyz: [0, 0, 0.10]}      # …10 cm above the floor…
    axis: [0, 0, 1]                  # …around the vertical axis
    limits: {lower: "-90deg", upper: "90deg"}
  - name: elbow
    type: revolute
    parent: upper_arm
    child: forearm
    origin: {xyz: [0.30, 0, 0]}      # at the end of the upper arm
    axis: [0, 0, 1]
    limits: {lower: "-135deg", upper: "135deg"}

end_effectors:
  - {name: hand, parent: forearm, origin: {xyz: [0.25, 0, 0]}}
```

Save it as `robots/my_first_arm.yaml`, reload the app, and pick it from the
robot menu. That's it: sliders, IK and paths work automatically.

> 💡 **If it doesn't show up:** a file with mistakes appears greyed out in
> the robot menu. To see why, open <http://localhost:8000/api/robots/my_first_arm>.
> You'll get a list of problems with line numbers and hints, like
> `robots/my_first_arm.yaml:24: joint 'elbow': child 'forarm' is not a link (did you mean 'forearm'?)`.
> The "Play a path" buttons appear once you add `display.paths` ([format](ROBOT_DESCRIPTION.md#8a-display-block)).
> To open the app on your robot directly, use `http://localhost:8000/?robot=my_first_arm`.

The full format is in [ROBOT_DESCRIPTION.md](ROBOT_DESCRIPTION.md).

### Try the hardware screens with a simulated device

No board needed:

1. Click **Hardware** at the top. The **Connect hardware** wizard opens.
2. Choose **Simulated device** and press **Connect**. You see its name,
   firmware and channels.
3. Press **Next: map joints**. Each joint gets a channel (a motor + its
   sensor); press **Save mapping**, then **Done**.
4. The app is now in **Hardware** mode (green). The status bar at the bottom
   shows the link, its delay in ms and the telemetry rate.
5. Press the red **STOP** button, or `Space`, at any time. It stops every motor
   at once, from any tab.
6. To disconnect, click the device's name at the top, then **Disconnect**.

If a device reports a problem (a *fault*), a red banner explains it in plain
words; **Clear fault** clears it once you've fixed the cause.

### Move the simulated robot in hardware mode

Still no board needed: the simulated device has motors you can drive.

1. Connect the **Simulated device** and map the joints, as above. You are in
   **Hardware** mode, with the motors **off**: the joint sliders are locked and
   the IK target only checks whether a point is reachable.
2. Press **Enable motors** (green, next to STOP). The status bar says
   *Motors on · speed 25 %*. First moves are slow (25 %) for safety; the
   **Speed limit** slider in the panel on the left raises or lowers it (5–100 %).
3. Move the **IK target** sliders, or switch to **Move joints (FK)** and drag
   a joint slider. Two robots appear: the **solid** one is where the motors
   really are (measured), the **see-through** one is where they are going
   (commanded). The solid one catches up.
4. Ask for something impossible, like a joint past its limit: the app says
   *Refused* in plain words and sends nothing to the robot.
5. Press **STOP** or `Space`. Everything stops, the see-through robot goes, and
   the motors are off again: press **Enable motors** to move once more. The
   same happens after a fault, a reconnect or leaving hardware mode, so the
   robot never starts moving on its own.

Demo paths (*Circle*, *Pick and place* …) stay off in hardware mode for now.

### Connect a board over Wi-Fi

A board with Wi-Fi firmware ([ADR-0010](adr/0010-tcp-transport.md)) can
connect without a cable:

1. Click **Hardware**, then open **Network (Wi-Fi)** in the wizard.
2. Type the board's address, like `robot.local` or `192.168.1.40`. The port is
   **5757** unless your board says otherwise. Press **Use this address**, then
   **Connect**.
3. The first time, the wizard warns that anyone on the network could connect
   to the board. Use it only on a network you trust, and keep the E-stop
   within reach. Press **I understand, connect**.
4. Next time, the address is under **Recent**.

A network board serves one computer at a time. If another computer is
connected, the wizard says so: disconnect it there, or restart the board.

To try it without a board, start a simulated one on the network and connect
to the address it prints:

```bash
.venv/bin/python -m robotic_simulator.hardware.devices.fake --tcp 0
```

### Tune a joint · ✅ with the simulated motor, 🟡 real boards pending

The **Tuning** panel helps you make a joint move well: not too slow, and not
shaking past its target. You can try it with a simulated motor.

> **Status.** ✅ The panel and the backend part that answers it (applying
> gains, the step test, recordings and the model fit) work with the simulated
> motor. 🟡 Tuning a real board waits for the hardware bench tests.

1. Start a simulated device whose motors have a real PID controller, on the
   network:

   ```bash
   .venv/bin/python -m robotic_simulator.hardware.devices.fake --tcp 0 --plant
   ```

   It prints an address like `127.0.0.1:41234`.
2. Press **Advanced** in the top bar (the chart icon), then open the **Lab** tab in the
   top bar: the **Tuning** panel is on the left. Press **Connect a device**. In the wizard open **Network
   (Wi-Fi)**, type the address and port it printed, connect and map the joints.
3. Click **Hardware**, then **Enable motors**.
4. **Set the starting gains.** The panel shows the gains your board lists
   (for the simulated motor: `kp`, `ki`, `kd` and `i_max`). The board can't
   tell the app its own values, so first type the defaults (for the simulated
   motor: `kp` 2.7, `ki` 2, `kd` 0.067, `i_max` 0.2) and press **Apply**. A
   gain the app never sent, or a big jump, asks you to check it first: the
   dialog shows the old and the new value. Press **Send anyway**.
5. **Change a gain.** Type a much bigger `ki` (the integral gain), like
   `20`, and `1` for `i_max`, then press **Apply**. *Last applied* shows what
   the board has now.
6. **Run a step test.** Type `5` for the step size (5° is the most) and press
   **Run step**. The chart shows what the joint was asked to do (dashed) and
   what it did (solid). Under it, in plain words: how far it went past the
   target (*overshoot*), how fast it got there and when it settled. With that
   `ki` the joint overshoots by more than 10 %: press **Restore previous
   gains** to put the defaults back in one click, and run another step (try
   `-5` to go back). It now stops within a few percent of the target.
7. **Record.** Type `2` in *Length* and press **Record**. When it stops,
   press **Download CSV** to open it in a spreadsheet.
8. **Fit a model.** Choose *Position model*, pick the step test's recording
   and press **Fit**. You get the motor's gain and time constant, and R²: how
   well the model matches what the joint did. A low R² comes with a warning.

The panel only offers what the board says it can do: on a board without PID
tuning, a sentence replaces the gains, and the step test and recordings still
work.

### Connect real hardware · 🟡 bench tests pending

You'll plug in an ESP32, choose **Hardware** mode, follow the 4-step connect
wizard, and watch the 3D robot follow the real motor. Read [SAFETY.md](SAFETY.md)
before connecting anything that moves.
