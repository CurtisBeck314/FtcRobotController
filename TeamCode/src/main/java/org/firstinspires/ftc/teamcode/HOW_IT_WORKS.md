# How this code works

Start with `Settings.java`. It has every name, number and on/off switch, and most problems get fixed there.
This page is for when that isn't enough. You can hand it to an AI along with the file you're asking about.

Our controller has the PlayStation names on it: cross is A, circle is B, square is X, triangle is Y, OPTIONS is START and SHARE is BACK.

## Get back to something that works

1. **Turn off one feature.** In "TeleOp" (INIT is fine), hold BACK on the gamepad. D-pad up and down picks a switch, and right flips it. "Auto" uses it too, but it doesn't have the menu. It lasts until the robot is turned off. To make it last, change `true` to `false` in `Settings.java`, under `Switches`.
2. **Run "Simple TeleOp" or "Simple Auto".** They're in `simple/`. They don't use any other file here, so nothing you change elsewhere can break them.
3. **Forget the measured numbers.** Run "9 Measured Numbers", press PLAY, and hold X and Y together for two seconds. The robot goes back to what `Settings.java` says. That also forgets that the position was checked, so it stays off until you run 5 Position Check again. The turret goes back to standing still, until you run Turret Tune again.

## What's on the robot

These names have to match the configuration on the Driver Station. They're all in `Settings.Names`.

| Part | Name |
|---|---|
| Wheels | `lfm`, `lbm`, `rfm`, `rbm`. The two left ones are reversed |
| Intake and transfer motors | `Intake`, `Transfer` |
| Two motors that turn the same shooter wheel | `LeftShooter`, `RightShooter`. The code reads the encoder on `LeftShooter` |
| The gate between the transfer and the wheel | a servo called `Trigger`. 0.908 is closed, 0.558 is open. Trigger Setup measures them |
| The spinning servo that turns the turret | `Turret2`, with its position wire in ANALOG 0-1 on the Control Hub (channel 0). It stands still until Turret Tune has been done. `Turret1` is the spare. Its gear is off, and it never gets any power |
| Position sensor | `pinpoint` |

**How the turret aims.** One servo turns it, and its fourth wire says where it is. `TurretAngle` turns the volts into degrees, and `TurretPower` picks the power. (With `USE_SERVO_1` and `USE_SERVO_2` in `Settings.Turret` both on, two servos do it together.) The servo turns twice while the turret turns once, so the same volts fit two directions, half a turn apart. Between the front and the left only one of them is possible, because the cable can't reach the other one. Anywhere else the robot goes by where the turret was before, and after 12 seconds without a program somebody could have turned it by hand. Then the Driver Station asks WHERE DOES THE TURRET POINT? Turn it by hand to about 45 degrees left of the front, and the question goes away by itself. (Or point it at the front and hold A for a second during INIT. If the robot thought that it points at the back, it asks you to let go and hold A once more.) If nobody answers before PLAY, the turret stays off until the next INIT, and the whole robot aims by its best guess. The robot also asks after the turret got stuck or its wire was silent for a second, because then a hand was probably on it. If the wire is dead, the screen says NO SIGNAL FROM THE TURRET'S POSITION WIRE. Push the plug in. If that doesn't help, point the turret at the front and hold A for a second. Then it stays there, and the whole robot turns to aim.

**The turret stands still, and the whole robot turns to aim,** until Turret Tune has been done. The same happens when something breaks: the wire comes out or its volts jump, the turret gets stuck, or it turns the wrong way. The screen says why. To make it stand still yourself, turn `TURRET_AIM` off in the TeleOp menu, or set `SERVOS_CHECKED` to `false` in `Settings.Turret`. If it isn't set up, the code just believes that the turret faces the front, so turn it there by hand before every match. `HOLD_TURRET_STILL` makes the servo push back when something bumps it. A hub gives its servo sockets no power until one of them gets a signal, so the code always sends one, also when the turret stands still.

## What's in each folder

| Folder | What it does |
|---|---|
| `opmodes/` | "TeleOp" and "Auto", the two programs for matches |
| `simple/` | The plain backup programs |
| `checks/` | The test programs. 1 tries out every motor and servo, and its Y page shows every sensor. The others measure numbers and save them, and 9 shows what's saved |
| `robot/` | One file for each part: `Drive`, `Position`, `Intake`, `Transfer`, `Trigger`, `Shooter`, `Turret`, and the counters. `Sticks` says which stick drives |
| `aim/` | The math for where to point and how fast to spin. `SMART_AIM` turns it off |
| `telemetry/` | Saves a log of every run, and shows live data in practice. `SAVE_LOG_FILES` and `LIVE_VIEW` turn it off |
| `shared/` | Small types everybody uses, like `Pose` (where the robot is) and `Snapshot` (everything we know right now) |

## One loop

`MainTeleOp.loop()` runs about 50 times a second. Every time, it does three things:

1. `robot.look()` reads every sensor once and puts it all in `robot.now`.
2. The tasks decide what to do: `modeTask`, `driveTask`, `intakeTask`, `shootTask`.
3. `robot.act()` sends power to the motors.

Nothing in a loop is allowed to wait. No `sleep`, no `while` that waits for something. If the loop stops, the driver loses the robot.

## TeleOp is a state machine

The robot is always in exactly one `Mode`. The buttons in the table change it in `modeTask()`. Two other things put it back to `DRIVE`: holding START, and telling it with the D-pad that the hive tipped.

| Mode | Button | What happens |
|---|---|---|
| `DRIVE` | (normal) | You drive. The wheel stays warm. The turret keeps pointing at the hive, if it's set up |
| `QUICK` | A | Drives to the closest good spot, shoots everything, gives control back |
| `MOVING` | B | You drive, and the robot turns toward the hive by itself. It shoots whenever it's sure |
| `HOLD` | X | Holds still, even if bumped, and shoots from here |
| `BACKUP_SHOT` | Y, then A, B or X | Set shots with fixed numbers from `Settings.Spots`. They don't use the position at all. A is straight in front of the hive. B and X are both the corner: back in until BOTH back corners touch the walls (`CORNER_NO_TURRET`) |
| `PARK` | click the stick that drives (the right one) | Drives to our loading zone |

The right stick drives and the left stick turns. `RIGHT_STICK_DRIVES` in `Settings.Drive` swaps them, and then the park click moves to the left stick too.

`Shooting` is a second, smaller state machine inside those modes: `GET_READY`, then `FEED`, then `DONE`.

Autonomous is a list of steps. `planSteps()` in `MainAuto.java` is the part to read and change.

## The trigger

The trigger is a servo gate in front of the shooter wheel. No button moves it. `Robot.act()` does it by itself:

- **Picking up:** closed. The transfer runs until the first ball is up against it. Then the transfer turns off and brakes, and the intake pushes the other balls in behind it. (Left on, the stuck motor pulled 11 amps. At 0.3 power it made the Expansion Hub stop answering and the whole robot froze, so `HOLD_POWER` is only ever 0 or 1.)
- **Shooting:** it opens as soon as you ask to shoot, and stays open until the shooting stops. While the intake is pulling balls in, it waits until the shot is ready, because otherwise they'd run right into the wheel.
- **Feeding waits for it.** A servo can't say where it is, so the transfer waits `Settings.Trigger.SECONDS` after telling it to open. If balls bump into it, raise that number.
- **A ball that stays behind.** The rollers have gaps where nothing touches a ball, and the last balls have nothing behind them to push them across. So when nothing comes out for `Settings.Transfer.BACK_UP_AFTER` seconds, `BackUp` runs the transfer backward for a moment and then pushes again, at most `BACK_UP_TRIES` times. Set that to 0 to turn it off. On the real robot 0.1 seconds back was enough from standing still. A transfer that's running needs almost that long only to stop, so `BACK_UP_SECONDS` is 0.2.
- **All four in one push** (`FULL_PUSH`). The transfer sends the first ball alone. When the wheel feels it go, the intake pushes the others up right behind it, and the wheel gets a little extra push ahead of time (`BURST_VOLTS`), because it can't get its speed back in between. False goes back to waiting for the wheel after every ball.
- **If the robot can't find the servo,** there's a warning, and the transfer stays off while picking up. Everything else still works.

## How it knows things without extra sensors

- **Shot count.** Each ball takes about the same bite of speed out of the shooter wheel (`RPM_PER_BALL`). `WheelSpeed` works out how fast the wheel should be going from the power we gave it, and adds up the speed that went missing. `ShotCounter` counts one ball for each bite.
- **Intake count.** The motors feel the balls the whole time they sit in there. On the real robot (Dec 29) the intake pulled 1 amp with up to two balls, about 4 with three, and 6 with four, and the transfer only spun freely when there were none. `CountCheck` uses that, and hard driving can't fake it. The one thing it can't tell is one ball from two, so `BallCounter` counts the bump each ball makes on the way in. Anything over `AMPS_PER_BALL` is a ball. Speeding up takes amps too, so the encoder tells us how much of it was that, and `Intake` takes it off. `COUNT_CHECK` in `Settings.Switches` goes back to counting only bumps.
- **A stuck intake** (`JAM_AMPS` for a second) stops until you let go of the bumper, and the screen says INTAKE JAMMED. One stuck really hard pulls as much as four balls, so then it says FULL. Pushing out with the left bumper clears both.
- **Balls pushed back out.** The left bumper always empties the robot, so after `PUSH_OUT_SECONDS` the count goes to 0. A shorter tap doesn't change it.
- **When a hub doesn't answer,** it hands us zeros. A 0 would look like a stopped motor, so nothing counts until the real numbers are back.
- **The shooter's speed** comes from the encoder on `Names.SHOOTER`. If that one isn't counting, the code switches to the other shooter motor's by itself and says so on the screen.
- **Balls on board.** Pickups minus shots. We trust the shot count more. If the robot feeds for `EMPTY_SECONDS` (twice that if it should have some and hasn't felt one go) and nothing comes out, it knows it's empty, and that fixes any mistake.
- **Which end of the hive is up.** `HiveTracker` starts with the end the game starts with, and drivers tell it when that changes. It can't see our partner's shots. A and X also work it out from which side of the hive the robot is on.
- **How fast the wheel can slow down.** At part power the motor can push the wheel, but it can't hold it back. So a wheel that's too fast has to roll down by itself. `COAST` is how fast it does that.
- **Where the robot is.** The Pinpoint adds up the two pods. `Position` watches for readings that can't be real. If the Pinpoint goes quiet for a moment, it guesses from the wheels. If that goes on too long, it says LOST, and nothing uses it until a driver backs into the corner by our garden and holds START for a second. `MatchMemory` carries it from autonomous into TeleOp. If the robot isn't where the last program left it, or one of the programs in `AUTO` ran in between, TeleOp says NOT SET and asks you to check the color.

## Numbers that get measured

The test programs save their answers on the robot in `/sdcard/FIRST/biobuzz/measured.txt`, so nobody has to type them after a battery swap. If you change the same number in `Settings.java`, yours wins. When you have a minute, type the good ones into `Settings.java`, so they're saved with the code.

Run them in this order: 1 Motor Check, 2 Shooter Tuner, 4 Count Intake, 5 Position Check, 6 Drive Check, 8 Shot Tuner. 3 Count Shots can wait, and 7 Turret Check is only for a turret with a motor, which we don't have. 6 Drive Check also works before 5 Position Check.

When something went wrong, they say NOT GOOD or NOT SAVED and why, and the old number stays or that part stays off. For example, 5 Position Check notices when the robot was driven the wrong way, pushed by hand, or turned after you pressed A. 8 Shot Tuner notices when "long" and "short" got mixed up, or when every ball was called "in". Only one number wrong? Just do that test again.

These don't have a number:

| Program | What it's for |
|---|---|
| Trigger Setup | Moves the trigger with the D-pad and saves its two ends. No other motor turns |
| One Ball | One tap of cross (A) is exactly one ball. Triangle (Y) is all of them. One Ball Tuner does the same by itself, until it worked five rounds in a row. After STOP, triangle, two balls at once, or a start with fewer than four, it can't be sure how many are left, so it feels for one more before it says empty |
| Turret Tune | You move the turret by hand from end to end twice, and press cross (A) every time it's straight. After triangle (Y) it turns by itself, measures everything and saves it. Then TeleOp and Auto aim with the turret |
| Film Shots | Shoots for a phone video, by itself: four balls at 2000, 2250, 2500 and 2750 RPM one by one, then four at once at 3000 and 2500. It says the speed out loud and remembers the round |
| Feed Study, Burst Study | Older ones, to find out how to get all four balls out. Not needed any more |

The ones that shoot do it OVER THE INTAKE, after a spoken warning and three seconds. Circle (B) always stops everything, from both gamepads.

Some things stay off until they've been checked:

- **The position.** Until parts 1 and 2 of 5 Position Check both say GOOD, the robot doesn't know where it is. So A, X, B and Park don't work in TeleOp (Y does, and driving does), and Auto shoots its first four balls, drives off the wall and stops there. With a pod wired backward it would drive into a wall.
- **The turret.** It doesn't turn until Turret Tune says GOOD, because with wrong numbers it could rip its cable. (A turret with a motor would need 7 Turret Check. We don't have one, so skip that test.)

**Before every match, look at the turret.** During INIT the screen says where it thinks the turret points. If the turret isn't set up yet, turn it to the front by hand, or every shot misses. Once it's set up, turn it to about 45 degrees left before you switch the robot on. Then it always knows.

If you change the direction of a pod or of the turret's motor or servo (a `REVERSED` line) in `Settings.java`, that one turns off again too, until you redo its test.

## Directions and units

- Inches, seconds and radians. `Settings.java` uses degrees where it says so. Shooter speed is the RPM of the wheel itself.
- Stand in the audience. The middle of the field is (0, 0). **+x is to your right, +y is away from you.** Heading 0 points along +x, and turning left is positive.
- On the robot, **+x is out the front (the intake), +y is out the left side.** Turret 0 is the front, and left is positive.
- Every spot is written for red. `pose.halfTurn()` turns it into blue's, because the field looks the same after half a turn.

## If you change the code

- Java 8 only. No `var`.
- A sensor that's missing should make a warning, not an error. An error stops the robot in the middle of a match.
- Only `robot/` talks to motors and sensors. Everything else reads `robot.now` and asks `robot` for what it wants.
- `INIT` never moves anything, except that the trigger closes once when you press INIT, like in our other program. That's a rule (G403), and it's how nobody gets hurt.
- Before an event, set `COMPETITION = true`. Live data is banned there (R704), even in the pits.
