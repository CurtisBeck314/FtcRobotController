# How this code works

Start with `Settings.java`. It has every name, number and on/off switch, and most problems get fixed there.
This page is for when that isn't enough. You can hand it to an AI along with the file you're asking about.

## Get back to something that works

1. **Turn off one feature.** In "TeleOp" (INIT is fine), hold BACK on the gamepad. D-pad up and down picks a switch, and right flips it. "Auto" uses it too, but it doesn't have the menu. It lasts until the robot is turned off. To make it last, change `true` to `false` in `Settings.java`, under `Switches`.
2. **Run "Simple TeleOp" or "Simple Auto".** They're in `simple/`. They don't use any other file here, so nothing you change elsewhere can break them.
3. **Forget the measured numbers.** Run "9 Measured Numbers", press PLAY, and hold X and Y together for two seconds. The robot goes back to what `Settings.java` says. That also forgets that the position and the turret were checked, so they stay off until you run 5 Position Check and 7 Turret Check again.

## What's in each folder

| Folder | What it does |
|---|---|
| `opmodes/` | "TeleOp" and "Auto", the two programs for matches |
| `simple/` | The plain backup programs |
| `checks/` | Test programs 1 to 9. 1 tries out every motor, 2 to 8 measure numbers and save them, and 9 shows what's saved |
| `robot/` | One file for each part: `Drive`, `Position`, `Intake`, `Transfer`, `Shooter`, `Turret`, and the counters |
| `aim/` | The math for where to point and how fast to spin. `SMART_AIM` turns it off |
| `telemetry/` | Saves a log of every run, and shows live data in practice. `SAVE_LOG_FILES` and `LIVE_VIEW` turn it off |
| `shared/` | Small types everybody uses, like `Pose` (where the robot is) and `Snapshot` (everything we know right now) |

## One loop

`MainTeleOp.loop()` runs about 100 times a second. Every time, it does three things:

1. `robot.look()` reads every sensor once and puts it all in `robot.now`.
2. The tasks decide what to do: `modeTask`, `driveTask`, `intakeTask`, `shootTask`.
3. `robot.act()` sends power to the motors.

Nothing in a loop is allowed to wait. No `sleep`, no `while` that waits for something. If the loop stops, the driver loses the robot.

## TeleOp is a state machine

The robot is always in exactly one `Mode`. The buttons in the table change it in `modeTask()`. Two other things put it back to `DRIVE`: holding START, and telling it with the D-pad that the hive tipped.

| Mode | Button | What happens |
|---|---|---|
| `DRIVE` | (normal) | You drive. The turret keeps pointing at the hive and the wheel stays warm |
| `QUICK` | A | Drives to the closest good spot, shoots everything, gives control back |
| `MOVING` | B | You drive. It shoots whenever it's sure |
| `HOLD` | X | Holds still, even if bumped, and shoots from here |
| `BACKUP_SHOT` | Y, then A, B or X | Three set shots with fixed numbers from `Settings.Spots`. Doesn't use the position at all |
| `PARK` | click the left stick | Drives to our loading zone |

`Shooting` is a second, smaller state machine inside those modes: `GET_READY`, then `FEED`, then `DONE`.

Autonomous is a list of steps. `planSteps()` in `MainAuto.java` is the part to read and change.

## How it knows things without extra sensors

- **Shot count.** Each ball takes about the same bite of speed out of the shooter wheel (`RPM_PER_BALL`). `WheelSpeed` works out how fast the wheel should be going from the power we gave it, and adds up the speed that went missing. `ShotCounter` counts one ball for each bite.
- **Intake count.** The intake motor slows down when a ball goes through. `BallCounter` counts that. If the intake takes longer than usual to start up, a ball was already in it.
- **Balls on board.** Pickups minus shots. We trust the shot count more. If the robot feeds for `EMPTY_SECONDS` (twice that if it should have some and hasn't felt one go) and nothing comes out, it knows it's empty, and that fixes any mistake.
- **Which end of the hive is up.** `HiveTracker` starts with the end the game starts with, and drivers tell it when that changes. It can't see our partner's shots. A and X also work it out from which side of the hive the robot is on.
- **How fast the wheel can slow down.** At part power the motor can push the wheel, but it can't hold it back. So a wheel that's too fast has to roll down by itself. `COAST` is how fast it does that.
- **Where the robot is.** The Pinpoint adds up the two pods. `Position` watches for readings that can't be real. If the Pinpoint goes quiet for a moment, it guesses from the wheels. If that goes on too long, it says LOST, and nothing uses it until a driver backs into the corner by our garden and holds START for a second. `MatchMemory` carries it from autonomous into TeleOp.

## Numbers that get measured

The test programs save their answers on the robot in `/sdcard/FIRST/biobuzz/measured.txt`, so nobody has to type them after a battery swap. If you change the same number in `Settings.java`, yours wins. When you have a minute, type the good ones into `Settings.java`, so they're saved with the code.

Run them in this order: 1 Motor Check, 2 Shooter Tuner, 3 Count Shots, 4 Count Intake, 5 Position Check, 6 Drive Check, 7 Turret Check, 8 Shot Tuner. Two things stay off until they've been checked:

- **The position.** Until parts 1 and 2 of 5 Position Check both say GOOD, the robot doesn't know where it is. So A, X, B and Park don't work in TeleOp (Y does, and driving does), and Auto shoots its first four balls, drives off the wall and stops there. With a pod wired backward it would drive into a wall.
- **The turret.** It stays off until 7 Turret Check has been run, because with wrong numbers it could rip a wire. Until then the whole robot turns to aim.

**After every battery swap, turn the turret to the front by hand before you press INIT.** Its encoder forgets where it was, so the robot thinks that wherever it is now is the front. If it isn't, every shot misses, and it could turn too far.

If you change the direction of a pod or of the turret motor (a `REVERSED` line) in `Settings.java`, that one turns off again too, until you redo its test.

## Directions and units

- Inches, seconds and radians. `Settings.java` uses degrees where it says so. Shooter speed is the RPM of the wheel itself.
- Stand in the audience. The middle of the field is (0, 0). **+x is to your right, +y is away from you.** Heading 0 points along +x, and turning left is positive.
- On the robot, **+x is out the front (the intake), +y is out the left side.** Turret 0 is the front, and left is positive.
- Every spot is written for red. `pose.halfTurn()` turns it into blue's, because the field looks the same after half a turn.

## If you change the code

- Java 8 only. No `var`.
- A sensor that's missing should make a warning, not an error. An error stops the robot in the middle of a match.
- Only `robot/` talks to motors and sensors. Everything else reads `robot.now` and asks `robot` for what it wants.
- `INIT` never moves anything. That's a rule (G403), and it's how nobody gets hurt.
- Before an event, set `COMPETITION = true`. Live data is banned there (R704), even in the pits.
