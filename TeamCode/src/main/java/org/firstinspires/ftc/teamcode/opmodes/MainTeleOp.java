package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Settings;
import org.firstinspires.ftc.teamcode.robot.Drive;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.MatchMemory;
import org.firstinspires.ftc.teamcode.robot.Measured;
import org.firstinspires.ftc.teamcode.robot.ParkPath;
import org.firstinspires.ftc.teamcode.robot.PathFollower;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.Shooting;
import org.firstinspires.ftc.teamcode.robot.SimpleAim;
import org.firstinspires.ftc.teamcode.robot.Sticks;
import org.firstinspires.ftc.teamcode.robot.SwitchMenu;
import org.firstinspires.ftc.teamcode.shared.Alliance;
import org.firstinspires.ftc.teamcode.shared.HiveSide;
import org.firstinspires.ftc.teamcode.shared.Motion;
import org.firstinspires.ftc.teamcode.shared.Pose;

/**
 * The main driving program.
 *
 * It's a state machine. The robot is always in exactly one Mode, and the buttons change the mode.
 *
 *   A (bottom)   QUICK    drive to the closest good spot, shoot everything fast, give control back
 *   B (right)    MOVING   you keep driving, it shoots whenever it's sure
 *   X (left)     HOLD     hold still, even if bumped, and shoot from here even if it isn't sure. (Not from a spot
 *                         where nothing can go in, like right up against the hive. Then the screen says why. With
 *                         SMART_AIM off it can't tell, so it shoots anyway.)
 *   Y (top)      turns the backup shots on or off. While they're on, A, X and B are three set shots
 *                that don't need the position at all. A is right in front of the hive, with the robot's back flat on the
 *                wall. B and X are both the corner: back in until BOTH back corners touch the walls, so the front points
 *                out at the hive. (With a turret motor, B and X are the corner with the back flat on the wall, and the
 *                hive on the robot's right or left.)
 *
 *   Press the same button again to stop. Pushing the sticks also takes control back.
 *
 *   Right stick      drive             Left stick      turn (left and right)
 *                    To swap the two sticks, set RIGHT_STICK_DRIVES in Settings to false.
 *   Left trigger     slow              Right trigger   feed, no matter what (waits up to a second for the wheel)
 *   Right bumper     intake on/off. When we count four it stops. Press it again and HOLD it to run the intake anyway.
 *   Left bumper      push balls out (hold). That empties the robot, so the count goes to 0.
 *   D-pad up/down    fix the ball count by one
 *   D-pad left/right which end of our hive is up, as you see it from your driver station. You only need
 *                    it for B. A and X figure it out from which side of the hive you're on.
 *   Right stick click park (press again to stop). It drives around the hive. (It's always the stick that drives, so if
 *                    you swap the sticks, click the left one.)
 *   START (hold 1 s) reset the position. Robot in the corner by our garden: back flat on the garden's wall, side
 *                    flat on our own wall, front toward the middle of the field.
 *   BACK (hold)      switch menu, with the D-pad
 *
 * There's a servo gate between the balls and the shooter wheel, called the trigger (not the ones on the gamepad). It
 * opens and closes by itself: open while we shoot, closed the rest of the time.
 *
 * During INIT nothing moves, except that the trigger closes:
 *   X blue alliance, B red alliance. Hold A for a second if the turret is facing the front and the screen
 *   says it isn't, or asks. (Only for a turret that turns.)
 *
 * Gamepad 2 can do the D-pad, the bumpers and the menu too, if there's a second driver. It can also
 * fix the aim if every shot misses the same way:
 *   Y (top) 1% harder,  A (bottom) 1% softer,  X (left) 1 degree left,  B (right) 1 degree right
 */
@TeleOp(name = "TeleOp", group = "0 Match")
public class MainTeleOp extends OpMode {
    enum Mode { DRIVE, QUICK, MOVING, HOLD, BACKUP_SHOT, PARK }

    private Robot robot;
    private SwitchMenu menu;
    private Mode mode = Mode.DRIVE;
    private final ElapsedTime inMode = new ElapsedTime();
    private final ElapsedTime match = new ElapsedTime();
    private final ElapsedTime sinceText = new ElapsedTime();
    private final ElapsedTime startHeld = new ElapsedTime();
    private final ElapsedTime bumperHeld = new ElapsedTime();
    private final ElapsedTime sincePushOut = new ElapsedTime();
    private boolean pushingOut;             // somebody tapped the left bumper
    private final ElapsedTime triggerHeld = new ElapsedTime();

    private boolean backupShotsOn;          // the Y switch
    private boolean intakeOn;
    private boolean runAnyway;              // the right bumper got pressed when we already had four, and it's still down
    private boolean sticksReleased;         // so the push that was already there doesn't cancel a mode
    private boolean wasFull;
    private boolean wasPoseGood = true;
    private boolean positionWasReset;
    private boolean carriedOver;
    private boolean driverStarted;          // somebody touched the gamepad since PLAY. The wheel never spins by itself before that
    private boolean colorChecked;           // autonomous told us the color, or somebody pressed X or B
    private Pose spot;                      // where QUICK and HOLD are trying to be
    private boolean spotIsOld;              // we moved since we picked it
    private PathFollower parkPath;
    private double[] backupShot = Settings.Spots.STRAIGHT;

    // ------------------------------------------------------------------ before the match

    @Override
    public void init() {
        robot = new Robot(hardwareMap, "TeleOp");
        menu = new SwitchMenu();
        carriedOver = robot.carryOn();
        colorChecked = carriedOver && MatchMemory.fromAuto;
        telemetry.setMsTransmissionInterval(100);
    }

    /**
     * Nothing here is allowed to move the robot. Rule G403: the robot has to sit still until TeleOp starts. The one thing that
     * can move is the trigger servo, and that's in init(), not here. It gets told to close, once. After autonomous it's
     * already closed, so then it doesn't move either.
     */
    @Override
    public void init_loop() {
        // START + A or B is how a gamepad gets connected, so those don't count.
        boolean x = gamepad1.xWasPressed() && !gamepad1.start;
        boolean b = gamepad1.bWasPressed() && !gamepad1.start;
        if (x) robot.setAlliance(Alliance.BLUE);
        if (b) robot.setAlliance(Alliance.RED);
        if (x || b) colorChecked = true;
        menuTask();

        telemetry.addData("Alliance", robot.now.alliance + (colorChecked ? "" : "   CHECK THIS") + "   (X = blue, B = red)");
        if (carriedOver) telemetry.addLine("Carried over from " + (MatchMemory.fromAuto ? "autonomous" : "the last TeleOp"));
        telemetry.addData("Balls", robot.balls.getOnBoard() + (robot.balls.getOnBoard() == 0 ? ""
                : " from before, so the shooter warms up once you drive. Took them out? D-pad down"));
        telemetry.addData("Position", robot.now.poseGood ? robot.now.pose + "  ready" : "NOT SET. " + howToSetPosition());
        robot.initTask(gamepad1, telemetry);
        showReminders();
        menu.show(telemetry);
    }

    @Override
    public void start() {
        Robot.forgetPresses(gamepad1);
        Robot.forgetPresses(gamepad2);
        match.reset();
        startHeld.reset();
    }

    // ------------------------------------------------------------------ the match

    @Override
    public void loop() {
        robot.look();
        // A stick that nobody touches can still read a tiny bit, so tiny pushes don't count.
        if (stickPush() > Settings.Drive.DEADZONE || gamepad1.right_trigger > 0.1 || gamepad1.right_bumper || mode != Mode.DRIVE) driverStarted = true;

        modeTask();
        helperButtonsTask();
        driveTask();
        intakeTask();
        shootTask();
        robot.now.note = robot.shooting.getNote();

        robot.act();
        robot.saveForNextProgram(false);
        rumbleTask();
        telemetryTask();
    }

    @Override
    public void stop() {
        if (robot != null) robot.stop();
    }

    /** Which mode are we in? The buttons change it here. */
    private void modeTask() {
        // START + A or B is how a gamepad gets connected in the middle of a match, so don't drive off because of it.
        boolean connecting = gamepad1.start;
        boolean a = gamepad1.aWasPressed() && !connecting;
        boolean b = gamepad1.bWasPressed() && !connecting;
        boolean x = gamepad1.xWasPressed() && !connecting;
        boolean y = gamepad1.yWasPressed() && !connecting;
        boolean park = Sticks.driveStickWasClicked(gamepad1);

        if (y) {
            backupShotsOn = !backupShotsOn;
            setMode(Mode.DRIVE);
            // A long shake means they're on, so nobody turns them on by accident and doesn't know.
            if (Settings.Switches.RUMBLE) gamepad1.rumble(backupShotsOn ? 800 : 200);
        }
        if (backupShotsOn) {
            if (a) pressBackupShot(Settings.Spots.STRAIGHT);
            if (b) pressBackupShot(isCornerDiagonal() ? Settings.Spots.CORNER_NO_TURRET : Settings.Spots.HIVE_ON_RIGHT);
            if (x) pressBackupShot(isCornerDiagonal() ? Settings.Spots.CORNER_NO_TURRET : Settings.Spots.HIVE_ON_LEFT);
        } else {
            if (a) pressMode(Mode.QUICK);
            if (b) pressMode(Mode.MOVING);
            if (x) pressMode(Mode.HOLD);
        }
        double push = stickPush();
        // A stick gets clicked by accident when you push it hard, so a click only counts when you aren't pushing.
        if (park && push < Settings.Drive.TAKE_BACK) pressMode(Mode.PARK);

        // The driver can always take over by pushing the sticks.
        if (push < 0.15) sticksReleased = true;
        boolean takeBack = push > Settings.Drive.TAKE_BACK && (sticksReleased || inMode.seconds() > 1.0);
        // Also when it can't drive because it doesn't know where it is. Or it would drive off by itself as soon as it knows again.
        boolean waiting = Settings.Switches.AUTO_DRIVE && !robot.now.poseGood && (mode == Mode.QUICK || mode == Mode.HOLD || mode == Mode.PARK);
        if ((isRobotDriving() || waiting) && takeBack) setMode(Mode.DRIVE);

        // Out of balls: give control back. MOVING stays on, because you're picking up more.
        if (robot.shooting.isDone() && mode != Mode.MOVING) setMode(Mode.DRIVE);
        robot.now.mode = mode.name();
    }

    /** How hard the driver is pushing, from 0 to 1. The stick that's pushed the most counts. */
    private double stickPush() {
        return Math.max(Math.hypot(Sticks.forward(gamepad1), Sticks.left(gamepad1)), Math.abs(Sticks.turn(gamepad1)));
    }

    private void pressMode(Mode pressed) {
        setMode(mode == pressed ? Mode.DRIVE : pressed);
    }

    private void pressBackupShot(double[] shot) {
        boolean sameOne = mode == Mode.BACKUP_SHOT && backupShot == shot;
        backupShot = shot;
        setMode(sameOne ? Mode.DRIVE : Mode.BACKUP_SHOT);
    }

    private void setMode(Mode next) {
        if (next == mode) return;
        mode = next;
        inMode.reset();
        sticksReleased = false;
        robot.stopShooting();

        // A and X mean "shoot from here", and the driver can see the hive. So if we thought this side was down, we
        // were wrong. That's why the D-pad is hardly ever needed after a tip.
        if ((mode == Mode.QUICK || mode == Mode.HOLD) && robot.now.poseGood && SimpleAim.isOnOtherSide(robot.now)) {
            robot.setHiveUp(robot.now.hiveUp.other());
        }

        pickSpot();
    }

    /** Pick where to go once, when the mode starts. Then it can't wander. */
    private void pickSpot() {
        spot = robot.now.pose;
        spotIsOld = false;
        if (mode == Mode.QUICK && canDriveItself() && SimpleAim.isOnGoodSide(robot.now)) spot = SimpleAim.closestGoodSpot(robot.now);
        if (mode == Mode.PARK) parkPath = ParkPath.from(robot.now.pose, robot.now.alliance);
    }

    private boolean canDriveItself() {
        return Settings.Switches.AUTO_DRIVE && robot.now.poseGood;
    }

    /** True while the robot is steering, not the driver. */
    private boolean isRobotDriving() {
        return canDriveItself() && (mode == Mode.QUICK || mode == Mode.HOLD || mode == Mode.PARK);
    }

    private void driveTask() {
        if (isRobotDriving()) {
            if (spotIsOld) pickSpot();
            if (mode == Mode.PARK) {
                robot.driveThrough(parkPath, Settings.Drive.AUTO_SPEED);
                return;
            }
            // If the turret can't reach the hive from here, turn the robot by just enough.
            double outOfReach = robot.turret.getOutOfReach();
            if (outOfReach != 0) spot = SimpleAim.roomToTurn(new Pose(spot.x, spot.y, robot.now.pose.heading + outOfReach));
            robot.driveTo(spot, Settings.Drive.AUTO_SPEED);
            return;
        }
        // If the position is out right now, you're driving. When it comes back, don't drive back to the old spot.
        spotIsOld = true;

        double forward = shape(Sticks.forward(gamepad1));
        double left = shape(Sticks.left(gamepad1));
        double turn = shape(Sticks.turn(gamepad1));
        double scale = 1 - gamepad1.left_trigger * (1 - Settings.Drive.SLOW);
        forward *= scale;
        left *= scale;
        turn *= scale;

        if (Settings.Switches.FIELD_STEERING && robot.now.poseGood) {
            // Red drivers look toward +x. Blue drivers look the other way.
            double facing = robot.now.alliance == Alliance.RED ? 0 : Math.PI;
            double angle = robot.now.pose.heading - facing;
            double newForward = forward * Math.cos(angle) + left * Math.sin(angle);
            left = -forward * Math.sin(angle) + left * Math.cos(angle);
            forward = newForward;
        }

        // While shooting on the move, turn the robot for the driver if the turret can't reach. Not when there's nothing
        // to shoot, because then you're turning toward more balls. The count can say 0 when somebody loaded it by hand,
        // so 0 only means empty if the intake is on, or if we just shot them all.
        double help = robot.getTurnToAim();
        boolean mightHaveBalls = robot.balls.getOnBoard() > 0 || (!intakeOn && !robot.shooting.isDone());
        boolean canShoot = mightHaveBalls && SimpleAim.isOnGoodSide(robot.now);
        if (mode == Mode.MOVING && canShoot && help != 0 && canDriveItself() && Math.abs(turn) < 0.1) {
            turn = help / Settings.Drive.TOP_SPEED_TURN * 12 / Math.max(9, robot.now.batteryVolts);
        }
        double boost = Drive.boost(forward, left, turn);
        robot.drivePowers(forward * boost, left * boost, turn * boost);
    }

    /** Ignores tiny pushes, and makes small pushes gentler so it's easier to line up. */
    private static double shape(double stick) {
        if (Math.abs(stick) < Settings.Drive.DEADZONE) return 0;
        return 0.6 * stick + 0.4 * stick * stick * stick;
    }

    private void intakeTask() {
        if (gamepad1.rightBumperWasPressed() | gamepad2.rightBumperWasPressed()) {
            intakeOn = !intakeOn;
            bumperHeld.reset();
            runAnyway = robot.balls.isFull();
        }
        // Only a press that starts after we count four means "run it anyway". Somebody who holds the bumper the whole time
        // they pick up balls would get a fifth one.
        if (!robot.balls.isFull()) runAnyway = false;
        boolean rightHeld = (gamepad1.right_bumper || gamepad2.right_bumper) && bumperHeld.seconds() > 0.3 && runAnyway;
        // Pushing out sets the count to zero. So even a short tap keeps pushing long enough that the balls are really out.
        if (gamepad1.leftBumperWasPressed() | gamepad2.leftBumperWasPressed()) {
            pushingOut = true;
            sincePushOut.reset();
        }
        if (sincePushOut.seconds() > Settings.Intake.PUSH_OUT_SECONDS + 0.1) pushingOut = false;
        boolean leftHeld = gamepad1.left_bumper || gamepad2.left_bumper || pushingOut;
        if (rightHeld) intakeOn = true;

        if (leftHeld) robot.askIntake(Intake.Ask.OUT);
        else if (rightHeld) robot.askIntake(Intake.Ask.PUSH);
        else if (intakeOn) robot.askIntake(Intake.Ask.IN);
        else robot.askIntake(Intake.Ask.OFF);
    }

    private void shootTask() {
        // Give the wheel a moment to spin up first, or the first balls dribble out. After a second, feed no matter what.
        boolean pressed = gamepad1.right_trigger > 0.5;
        if (!pressed) triggerHeld.reset();
        robot.setFeedSoon(pressed);
        // (In the first moment, "ready" is still about the slower speed we keep warm at. So don't look at it yet.)
        boolean wheelReady = robot.now.wheelReady && triggerHeld.seconds() > 0.1;
        robot.setFeedAnyway(pressed && (wheelReady || robot.wantsToFeed() || triggerHeld.seconds() > 1.0));

        switch (mode) {
            case QUICK:
                // One ball can go on the way, as soon as it's a good shot. More than one all leave in one push, and while the robot brakes
                // the last ones would miss. So those wait until we're there and almost stopped.
                boolean there = !canDriveItself()
                        || (spot.distanceTo(robot.now.pose) < 4 && robot.now.motion.speed() < 10);
                if (there) robot.shoot(Shooting.Style.FAST);
                else robot.shoot(Shooting.Style.SURE, robot.balls.getOnBoard() <= 1 || !Settings.Transfer.FULL_PUSH);
                break;
            case MOVING:
                robot.shoot(Shooting.Style.SURE);
                break;
            case HOLD:
                robot.shoot(Shooting.Style.ALWAYS);
                break;
            case BACKUP_SHOT:
                robot.shootFixed(backupShot);
                break;
            default:
                getReadyEarly();
        }
    }

    /** Not shooting yet, but point the turret and warm up the wheel so the next shot starts sooner. */
    private void getReadyEarly() {
        if (backupShotsOn) robot.aimFixed(backupShot);
        else if (robot.now.poseGood) robot.aim(robot.plan);
        double fullSpeed = backupShotsOn ? backupShot[0] * (1 + Settings.Shooter.SPEED_TRIM) : robot.plan.wheelRpm;
        double rpm = fullSpeed;
        int balls = robot.balls.getOnBoard();
        if (!Settings.Switches.KEEP_WARM || balls == 0 || !driverStarted) rpm = 0;
        else if (balls < Settings.Counting.FULL) rpm *= Settings.Shooter.WARM_FRACTION;
        if (gamepad1.right_trigger > 0.1) rpm = fullSpeed;      // the driver is about to feed by hand
        robot.spin(rpm);
    }

    private void helperButtonsTask() {
        menuTask();
        trimTask();

        if (gamepad1.start) {
            if (gamepad1.a || gamepad1.b || gamepad1.x || gamepad1.y) startHeld.reset();    // that's connecting a gamepad
            if (startHeld.seconds() > 1.0 && !positionWasReset && canSetPosition()) {
                positionWasReset = true;
                Pose corner = Pose.degrees(Settings.Position.RESET_X, Settings.Position.RESET_Y, Settings.Position.RESET_DEGREES);
                robot.position.moveTo(robot.now.alliance == Alliance.RED ? corner : corner.halfTurn());
                setMode(Mode.DRIVE);        // or it would drive to a spot it picked with the old position
                if (Settings.Switches.RUMBLE) gamepad1.rumbleBlips(2);
            }
        } else {
            startHeld.reset();
            positionWasReset = false;
        }
    }

    /** The second driver watches where the shots land and nudges the aim. It's kept until the robot is turned off. */
    private void trimTask() {
        boolean harder = gamepad2.yWasPressed();
        boolean softer = gamepad2.aWasPressed();
        boolean left = gamepad2.xWasPressed();
        boolean right = gamepad2.bWasPressed();
        if (gamepad2.start) return;         // START + B is how gamepad 2 gets connected
        if (harder) Settings.Shooter.SPEED_TRIM += 0.01;
        if (softer) Settings.Shooter.SPEED_TRIM -= 0.01;
        if (left) Settings.Turret.TRIM_DEGREES += 1;
        if (right) Settings.Turret.TRIM_DEGREES -= 1;
    }

    /** The D-pad does two jobs: the switch menu while BACK is held, and quick fixes the rest of the time. */
    private void menuTask() {
        dpadTask(gamepad1);
        dpadTask(gamepad2);
    }

    /** One gamepad's D-pad. BACK only changes what it does on that same gamepad. */
    private void dpadTask(Gamepad pad) {
        boolean up = pad.dpadUpWasPressed();
        boolean down = pad.dpadDownWasPressed();
        boolean left = pad.dpadLeftWasPressed();
        boolean right = pad.dpadRightWasPressed();
        if (pad.back) {
            menu.update(up, down, right);
            return;
        }
        if (up) {
            robot.balls.correct(+1);
            if (robot.shooting.isDone()) robot.stopShooting();      // it gave up because it thought it was empty. Try again.
        }
        if (down) robot.balls.correct(-1);
        // Red drivers stand on the audience's left, so the audience side is on their right. Blue is the opposite.
        boolean red = robot.now.alliance == Alliance.RED;
        if (left) hiveTipped(red ? HiveSide.REAR : HiveSide.AUDIENCE);
        if (right) hiveTipped(red ? HiveSide.AUDIENCE : HiveSide.REAR);
    }

    /** The driver saw which end is up. If we were shooting at the end that went down, stop wasting balls. */
    private void hiveTipped(HiveSide up) {
        boolean changed = up != robot.now.hiveUp;
        robot.setHiveUp(up);
        if (changed && (mode == Mode.QUICK || mode == Mode.HOLD)) setMode(Mode.DRIVE);
    }

    // ------------------------------------------------------------------ telling the driver

    private void rumbleTask() {
        boolean full = robot.balls.isFull();
        boolean poseGood = robot.now.poseGood;
        if (Settings.Switches.RUMBLE) {
            if (full && !wasFull) gamepad1.rumbleBlips(1);
            if (robot.didTip()) gamepad1.rumbleBlips(3);        // look up! If it tipped, press D-pad left or right
            if (!poseGood && wasPoseGood && !robot.position.isMissing()) gamepad1.rumble(1000);
        }
        wasFull = full;
        wasPoseGood = poseGood;
    }

    private void telemetryTask() {
        // Making text is slow, so only do it ten times a second.
        if (sinceText.seconds() < 0.1) return;
        sinceText.reset();

        if (gamepad1.back || gamepad2.back) {
            menu.show(telemetry);
            return;
        }
        telemetry.addData("Mode", mode + (backupShotsOn ? "   BACKUP SHOTS ON (Y)" : ""));
        if (backupShotsOn && robot.turret.isBroken()) {
            telemetry.addLine("THE TURRET QUIT. Turn the ROBOT until the turret itself points at the hive.");
        } else if (backupShotsOn && isCornerDiagonal()) {
            telemetry.addLine("CORNER (B or X): back in until BOTH back corners touch the walls.");
        } else if (backupShotsOn) {
            double left = robotHasToTurn(Settings.Spots.HIVE_ON_LEFT), right = robotHasToTurn(Settings.Spots.HIVE_ON_RIGHT);
            if (Math.abs(left) > 1 || Math.abs(right) > 1) {
                telemetry.addLine(String.format(java.util.Locale.US, "%s In the corner, turn the ROBOT first: %s for X, %s for B.",
                        robot.turret.canTurn() ? "THE TURRET CAN'T TURN THAT FAR." : "NO TURRET.", leftOrRight(left), leftOrRight(right)));
            }
        }
        if (mode == Mode.PARK && !canDriveItself()) telemetry.addLine("CAN'T PARK BY ITSELF. It needs the position and AUTO_DRIVE. You drive.");
        if (mode != Mode.DRIVE && mode != Mode.PARK) telemetry.addData("Shooting", robot.shooting.getNote());
        // Nothing can turn toward the hive by itself, so the driver has to do it.
        double turnNeeded = Math.toDegrees(robot.turret.getOutOfReach());
        boolean aiming = mode == Mode.QUICK || mode == Mode.MOVING || mode == Mode.HOLD;
        if (aiming && robot.now.poseGood && !canDriveItself() && Math.abs(turnNeeded) > Settings.Turret.READY_DEGREES) {
            telemetry.addLine(String.format(java.util.Locale.US, "TURN THE ROBOT %.0f degrees %s to aim.", Math.abs(turnNeeded), turnNeeded > 0 ? "LEFT" : "RIGHT"));
        }
        telemetry.addData("Balls", robot.balls.getOnBoard() + (robot.balls.isFull() ? "  FULL" : ""));
        telemetry.addData("Hive up", robot.now.hiveUp + (!robot.now.poseGood || SimpleAim.isOnGoodSide(robot.now) ? "" : "   (we're on the wrong side)"));
        if (robot.now.poseGood) telemetry.addData("Aim", "%s, %.0f in", robot.plan.reason, robot.plan.distance);
        else telemetry.addData("Aim", backupShotsOn ? "Backup shots: A, X or B" : "Can't aim without the position. Press Y for the backup shots.");
        telemetry.addData("Wheel", "%.0f of %.0f RPM%s", robot.now.wheelRpm, robot.now.wheelTargetRpm, robot.now.wheelReady ? "  ready" : "");
        if (!robot.turret.isMissing()) {
            telemetry.addData("Turret", "%.0f of %.0f deg%s", Math.toDegrees(robot.now.turretAngle),
                    Math.toDegrees(robot.now.turretTarget), robot.now.turretReady ? "  ready" : "");
        }
        if (Settings.Shooter.SPEED_TRIM != 0 || Settings.Turret.TRIM_DEGREES != 0) {
            telemetry.addData("Aim fix", "%+.0f%% speed, %+.0f degrees left", Settings.Shooter.SPEED_TRIM * 100, Settings.Turret.TRIM_DEGREES);
            if (backupShotsOn && isTurretFixed() && Settings.Turret.TRIM_DEGREES != 0) {
                telemetry.addLine("Left and right do nothing for the backup shots. Turn the turret a tiny bit by hand.");
            }
        }
        telemetry.addData("Position", robot.now.poseGood ? robot.now.pose.toString() : "LOST. " + howToSetPosition());
        telemetry.addData("Counters", "in %d, shot %d. %s", robot.balls.getTakenIn(), robot.balls.getShots(), robot.balls.compare());
        telemetry.addData("Time left", "%.0f     loop %.0f ms     battery %.1f V", 120 - match.seconds(), robot.now.loopMs, robot.now.batteryVolts);
        robot.showWarnings(telemetry);
        showReminders();
    }

    /** True when the turret always faces the front, because nothing turns it or it's switched off. */
    private boolean isTurretFixed() {
        return !robot.turret.canTurn() && !robot.turret.isBroken();
    }

    /** True when the corner shot is with both back corners on the walls. Our turret servo does it the same way, so drivers only learn one spot. */
    private boolean isCornerDiagonal() {
        return robot.turret.hasWires() || isTurretFixed();
    }

    /** How many degrees the robot has to turn by itself for this backup shot, because the turret can't turn that far. Left is positive. */
    private double robotHasToTurn(double[] shot) {
        double farthestRight = Math.toDegrees(robot.turret.getMin()), farthestLeft = Math.toDegrees(robot.turret.getMax());
        return shot[1] - Math.max(farthestRight, Math.min(farthestLeft, shot[1]));
    }

    private static String leftOrRight(double degrees) {
        return String.format(java.util.Locale.US, "%.0f degrees %s", Math.abs(degrees), degrees >= 0 ? "left" : "right");
    }

    private String howToSetPosition() {
        String status = robot.position.getStatus();
        return canSetPosition() ? status + "  Back into the corner by our garden and hold START (after PLAY)." : status;
    }

    /** START tells the Pinpoint where we are. That's no help if there's no Pinpoint, or if nobody has checked its numbers. */
    private boolean canSetPosition() {
        return Settings.Position.CHECKED && !robot.position.isMissing();
    }

    private void showReminders() {
        if (Measured.count() > 0) telemetry.addLine("Using " + Measured.count() + (Measured.count() == 1 ? " measured number" : " measured numbers") + " saved on the robot");
        if (!Settings.Switches.COMPETITION) telemetry.addLine("PRACTICE. Before an event, set COMPETITION = true in Settings.java and put the code on the robot.");
    }
}
