# 🚀 Getting Started

New to robotics? Start here. You don't need any hardware.

> **What works today:** the **v4 prototype** (part 1 below).
> **Coming in Phase 1.5:** the new app and making your own robot from a file
> (part 2 below, marked 📋).

---

## Part 1: Run the prototype (5 minutes)

### 1. Get the code

```bash
git clone https://github.com/Sokthearith/Robotic_Simulator.git
```

```bash
cd Robotic_Simulator
```

### 2. Start it

You need **Python 3.9 or newer** (check with `python3 --version`) and an
internet connection, because the prototype loads its 3D library online.

```bash
python3 legacy/v4/robot_visualizer_4.py
```

Your browser opens **http://localhost:8000**. If it doesn't, open that address
yourself.

### 3. Play

| Try this | What you're learning |
|---|---|
| Choose **6-DOF Articulated Arm** or **4-DOF SCARA** in the **Robot:** menu | Different robot *configurations* |
| Click **FK Mode** and drag a joint slider | **Forward kinematics:** joint angles → where the hand ends up |
| Click **IK Mode** and move the X/Y/Z target sliders | **Inverse kinematics:** where you want the hand → joint angles |
| Pick an auto path: **Orbital Circle**, **Pick & Place** or **3D Lissajous** | Trajectories: IK solved many times per second |
| Push a joint to an extreme until parts turn **red** | Collision (interference) checking |
| Click **Light Mode** to switch the theme | — |

Not sure what a word means? See the [glossary](GLOSSARY.md).

### 4. Stop it

Press `Ctrl+C` in the terminal.

---

## Part 2: The new app · 📋 Phase 1.5

These commands will work once Phase 1.5 Step 1 lands. They're shown so you
know what's coming.

```bash
pip install -e backend
```

```bash
robotic-simulator
```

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

The full format is in [ROBOT_DESCRIPTION.md](ROBOT_DESCRIPTION.md).

### Connect real hardware · 📋 Phase 3

You'll plug in an ESP32, choose **Hardware** mode, follow the 4-step connect
wizard, and watch the 3D robot follow the real motor. Read [SAFETY.md](SAFETY.md)
before connecting anything that moves.
