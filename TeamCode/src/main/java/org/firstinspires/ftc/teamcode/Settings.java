package org.firstinspires.ftc.teamcode;

/**
 * Every name, number and on/off switch for the robot is in this one file. (Except for Simple TeleOp and
 * Simple Auto. They don't use this file, so if you change a name or a REVERSED line here, change it at
 * the top of those two as well.)
 *
 * Start here when something is wrong:
 *   - A motor isn't found?            Names
 *   - A motor runs backwards?         Names, the REVERSED lines
 *   - A smart feature is acting up?   Switches, set it to false
 *   - Balls bump into the trigger?    Trigger, SECONDS
 *   - The sticks are the wrong way?   Drive, RIGHT_STICK_DRIVES
 *   - The shot is long or short?      Gamepad 2 Y or A for now, then run "8 Shot Tuner"
 *   - The shot goes left or right?    Gamepad 2 X or B for now, then Turret, TRIM_DEGREES
 *   - A backup shot is off?           Spots
 *
 * In practice you can change most of these live at http://192.168.43.1:8080/live/tune. The robot
 * forgets them when it's turned off, so type the good number in here too.
 *
 * Numbers marked GUESS have not been measured on this robot yet. If a test program measures one,
 * its name is next to it. Those programs also save their answers on the robot (see
 * Measured.java), but a number you change in this file always wins over a saved one. So the number you
 * see here might not be the one the robot is using. "9 Measured Numbers" shows the saved ones.
 */
public final class Settings {

    /** Smart features. Each one can be turned off here, or in TeleOp (hold BACK, use the D-pad). Auto uses these too. */
    public static class Switches {
        /**
         * TRUE THE WHOLE TIME WE'RE AT AN EVENT, even in the pits. Turns off all live data, because
         * rules R704 and E301 ban it there.
         */
        public static boolean COMPETITION = false;
        /** Hold the shooter at an exact speed. Off: plain power, like last season. */
        public static boolean SHOOTER_SPEED_CONTROL = true;
        /** Turn the turret toward the hive. Off: the turret stays facing the front, and the whole robot turns to aim. */
        public static boolean TURRET_AIM = true;
        /** Use the aiming math in the aim folder. Off: use the simple DISTANCE_TABLE below. */
        public static boolean SMART_AIM = true;
        /** Let the robot drive itself to a good spot (A), hold still when bumped (X), and park. Off: you always drive in TeleOp.
         * Autonomous still drives itself. If that's the trouble, pick its "Leave" plan or run Simple Auto. */
        public static boolean AUTO_DRIVE = true;
        /** Stop the intake when we have four balls. */
        public static boolean STOP_AT_FOUR = true;
        /** Run the intake backwards for a moment after the fourth ball, to push out a fifth. It's off because balls three and
         * four rub on the intake wheels, so it could push ball four out too. Try it with "4 Count Intake" first. */
        public static boolean SPIT_EXTRAS = false;
        /** Count by how hard the motors work, not only by bumps. See CountCheck.java. */
        public static boolean COUNT_CHECK = true;
        /** Keep the shooter spinning while we hold balls, so shots start sooner. Part speed with 1 to 3, full speed with 4. */
        public static boolean KEEP_WARM = true;
        /** Steer by the field instead of by the robot: pushing the stick away from you always drives away from you.
         * Only works while the robot knows its position. */
        public static boolean FIELD_STEERING = false;
        /** Send live data to the laptop. COMPETITION turns this off no matter what it says here. */
        public static boolean LIVE_VIEW = true;
        /** Save every loop to a file on the robot, to look at later. Allowed in matches. Changing it counts from the next INIT. */
        public static boolean SAVE_LOG_FILES = true;
        /** Shake the gamepad: 1 short when four balls are in, 3 short after the shot that should tip the hive, 2 short
         * when START sets the position, and 1 long when the position is lost or when Y turns the backup shots on. */
        public static boolean RUMBLE = true;
    }

    /**
     * What each thing is called in the Driver Station configuration. Leave a name blank ("") if the
     * robot doesn't have it. Run "1 Motor Check" to see every name the robot really has.
     */
    public static class Names {
        public static String LEFT_FRONT = "lfm";
        public static String LEFT_BACK = "lbm";
        public static String RIGHT_FRONT = "rfm";
        public static String RIGHT_BACK = "rbm";
        public static boolean LEFT_FRONT_REVERSED = true;
        public static boolean LEFT_BACK_REVERSED = true;
        public static boolean RIGHT_FRONT_REVERSED = false;
        public static boolean RIGHT_BACK_REVERSED = false;

        public static String INTAKE = "Intake";
        public static boolean INTAKE_REVERSED = false;
        public static String TRANSFER = "Transfer";
        public static boolean TRANSFER_REVERSED = false;
        /**
         * The motor whose encoder socket has the Transfer's encoder wire in it. That's the left front drive motor's socket (Control Hub,
         * encoder 0), because that motor doesn't use its own. Only "One Ball" uses this, and it also works without it. "" means none.
         */
        public static String TRANSFER_ENCODER = "lfm";
        /** The servo gate between the transfer and the shooter wheel. Blank if there isn't one. */
        public static String TRIGGER = "Trigger";

        /** The first shooter motor. We go by its encoder. If that one doesn't work, the code goes by the helper's by itself. */
        public static String SHOOTER = "LeftShooter";
        public static boolean SHOOTER_REVERSED = false;
        /** A second motor turning the SAME wheel. Blank if there isn't one. */
        public static String SHOOTER_HELPER = "RightShooter";
        public static boolean SHOOTER_HELPER_REVERSED = false;
        /** A motor turning a SEPARATE back roller, with its own encoder. Blank if there isn't one. */
        public static String BACK_ROLLER = "";
        public static boolean BACK_ROLLER_REVERSED = false;

        /**
         * For a turret that turns with a motor or with a normal servo. Ours has a spinning servo instead, so both are blank.
         */
        public static String TURRET_MOTOR = "";
        public static boolean TURRET_MOTOR_REVERSED = false;
        public static String TURRET_SERVO = "";
        /**
         * The spinning servos of our turret. Only one of them has a gear on (see USE_SERVO_1 under Turret). The programs only use it after
         * "Turret Tune" has set it up. That also finds out if it's REVERSED: more power has to turn the turret left.
         */
        public static String TURRET_SPIN_1 = "Turret1";
        public static boolean TURRET_SPIN_1_REVERSED = false;
        public static String TURRET_SPIN_2 = "Turret2";
        public static boolean TURRET_SPIN_2_REVERSED = false;
        /** A servo that changes the launch angle. Blank if there isn't one. */
        public static String HOOD_SERVO = "";

        public static String PINPOINT = "pinpoint";
    }

    /** The four mecanum wheels. */
    public static class Drive {
        /** Top speeds at full power on 12 volts. The first two are from our Pedro tuning. "6 Drive Check" measures all three again. */
        public static double TOP_SPEED_FORWARD = 65.5;  // inches per second
        public static double TOP_SPEED_SIDEWAYS = 46.1; // inches per second
        public static double TOP_SPEED_TURN = 5.0;      // radians per second. Worked out from the 65.5, not measured
        /** The power it takes to keep the robot moving very slowly. In 1 Motor Check (Dec 29) a motor needed 0.3 to get going and 0.2 to keep going. "6 Drive Check" measures it. */
        public static double START_POWER = 0.2;

        /** True: the right stick drives and the left stick turns. False: the left stick drives and the right stick turns. */
        public static boolean RIGHT_STICK_DRIVES = true;
        /** Stick pushes smaller than this are ignored. */
        public static double DEADZONE = 0.05;
        /** Speed with the left trigger held, 0 to 1. Lower is slower. */
        public static double SLOW = 0.35;
        /** Pushing a stick past this takes control back from the robot. */
        public static double TAKE_BACK = 0.35;

        // --- When the robot drives itself ---
        /**
         * Keep this under about 3/4 of TOP_SPEED_SIDEWAYS. At 35, going diagonally already takes almost all the power there
         * is. Any faster and there's nothing left to steer with.
         */
        public static double AUTO_SPEED = 35;           // inches per second
        public static double AUTO_TURN_SPEED = 4;       // radians per second
        /** How hard it slows down on arrival. Lower it if the robot slides past the spot. */
        public static double BRAKING = 60;              // inches per second, per second
        public static double TURN_BRAKING = 12;         // radians per second, per second
        /** How hard it corrects: each inch off adds this many inches per second. */
        public static double PULL = 5;
        public static double TURN_PULL = 6;
        /** Close enough to call it "there". */
        public static double THERE_INCHES = 1.5;
        public static double THERE_DEGREES = 3;
    }

    /** The goBILDA Pinpoint and its two pods, which work out where the robot is. */
    public static class Position {
        /**
         * False until somebody has done parts 1 and 2 of "5 Position Check". Until then the robot doesn't use the position,
         * because with a pod wired backward it would think it's going the wrong way and drive into a wall at full speed.
         */
        public static boolean CHECKED = false;
        /**
         * Where the pods sit, measured from the middle of the robot. These are from our Pedro tuning, and nobody has checked
         * them with this code yet. "5 Position Check" does that.
         */
        public static double FORWARD_POD_LEFT_MM = 6.2; // how far LEFT of the middle is the forward pod
        public static double SIDEWAYS_POD_FORWARD_MM = -32.9; // how far FORWARD of the middle is the sideways pod. Minus is toward the back
        /** Flip one if x or y goes down when it should go up. (Also from our Pedro tuning.) */
        public static boolean FORWARD_POD_REVERSED = false;
        public static boolean SIDEWAYS_POD_REVERSED = true;
        /** True for the 4-bar pods, false for the swingarm pods. */
        public static boolean FOUR_BAR_PODS = true;
        /** Fine tuning for turning. 10 real turns should read 3600 degrees. 0 keeps the factory number. */
        public static double YAW_SCALE = 0;
        /** Read the Pinpoint every other loop, which makes the loop about 3 ms faster. */
        public static boolean READ_EVERY_OTHER_LOOP = true;
        /**
         * Where the robot sits when a driver holds START to reset the position: in the corner by our garden, back
         * flat on the garden's wall. For red; blue is turned around.
         */
        public static double RESET_X = -61.5;
        public static double RESET_Y = -61.5;
        public static double RESET_DEGREES = 90;
    }

    /** The front intake. */
    public static class Intake {
        public static double IN_POWER = 0.85;
        public static double OUT_POWER = -1.0;
        /** Pushing out always empties the robot, so after this many seconds of it the count goes to 0. A short tap in TeleOp lasts this long too. */
        public static double PUSH_OUT_SECONDS = 0.5;
        /** If we only felt ball four's bump, keep pulling until it's past the intake wheels, but never longer than this. */
        public static double FINISH_SECONDS = 0.4;
        /** After that: how long and how hard to push extras back out. */
        public static double SPIT_SECONDS = 0.2;
        public static double SPIT_POWER = -1.0;
        /** Stuck: this many amps for this long. It pulls 1 with no ball, up to 4.8 with three, and 6 with four, but at four it stops first. */
        public static double JAM_AMPS = 6;
        public static double JAM_SECONDS = 1.0;
    }

    /** Moves balls from the intake up into the shooter. */
    public static class Transfer {
        /** Power while shooting. */
        public static double FEED_POWER = 1.0;
        /**
         * The rollers have gaps where nothing touches a ball, and the last balls can stop there. So if we should still have one and
         * nothing comes out for BACK_UP_AFTER seconds, the transfer runs backward for BACK_UP_SECONDS and then pushes again. At most
         * BACK_UP_TRIES times, and 0 turns it off. Every try backs up twice as long as the one before. On the real robot (Dec 29) 0.1
         * was enough for a motor that stood still. One that runs forward needs 0.09 only to stop, and then 0.15 did nothing and 0.3 worked.
         */
        public static double BACK_UP_AFTER = 0.35;
        public static double BACK_UP_SECONDS = 0.2;
        public static int BACK_UP_TRIES = 3;
        /** The intake runs backward too, but only this long, because it's much faster. If there's only one ball left, not the first
         * time. Longer than 0.2 and a ball can fall out the front. 0 is never. GUESS. */
        public static double BACK_UP_INTAKE_SECONDS = 0.2;
        /**
         * Makes the balls go into the wheel at the same speed on a full battery and a tired one. 0 turns it off, and then FEED_POWER
         * is used. For example 10.5: it gives the motor 10.5 volts, so 81% power at 13 volts and 91% at 11.5. It has to be less than
         * the battery ever drops to while shooting, or it can't make up for it.
         * It only works while shooting, with the trigger open. A motor that's stuck must never get part power (see HOLD_POWER).
         */
        public static double FEED_VOLTS = 0;
        /**
         * Power while picking up. It pushes the balls up against the closed trigger, and the trigger holds them. (With no trigger
         * nothing would hold them back from the wheel, so then the transfer stays off while picking up.)
         */
        public static double PICKUP_POWER = 1.0;
        /**
         * Power once the first ball is stuck at the closed trigger. Use only 0 (off, and the motor brakes) or 1 (keeps pushing,
         * and drains the battery). At 0.3, on Dec 29, the hub stopped answering for up to 1.2 seconds at a time.
         */
        public static double HOLD_POWER = 0;
        /** Stuck is more than this many amps. It pulls 2 when it's turning, and 11 when it's stuck. */
        public static double STUCK_AMPS = 6;
        /** Ball one gets from the intake up to the trigger in about 0.2 seconds. If the transfer still spins freely after this
         * long, there wasn't a ball. */
        public static double REACHES_TRIGGER_SECONDS = 0.7;
        public static double OUT_POWER = -1.0;
        /** How long to keep feeding with no shot noticed before we decide the robot is empty. It waits twice this long if we
         * should have some and haven't felt one go yet. */
        public static double EMPTY_SECONDS = 0.9;
        /** The same, when we felt every ball go that we had. */
        public static double EMPTY_SECONDS_SURE = 0.4;
        /** The same, when the shooter's encoder is dead and we can't notice shots at all. Long enough for four balls. */
        public static double EMPTY_SECONDS_BLIND = 2.5;
        /**
         * True: once it starts shooting, it doesn't stop until all of them are out. The transfer sends the first ball alone, and then
         * the intake pushes the others up behind it. On the real robot (Dec 29) four balls took about 0.4 seconds.
         * False: in some modes the transfer stops after every ball until the wheel is back at full speed, and it waits when the hive
         * tips. Balls can stay behind in the gaps between the rollers that way.
         */
        public static boolean FULL_PUSH = true;
        /** With four on board, the intake helps as soon as we feel the first ball go, so it can't pull in a fifth. If we don't feel it, it
         * waits this long. (On the real robot the first ball goes after 0.15 seconds.) */
        public static double INTAKE_WAIT_SECONDS = 0.6;
    }

    /** The servo gate between the transfer and the wheel. No ball gets to the wheel while it's closed. */
    public static class Trigger {
        /** Servo positions, 0 to 1. Set with "Trigger Setup" on Dec 29, because it got caught at the old ends (0.5 and 1.0). "Trigger
         * Setup" saves new ones on the robot. Numbers typed in here win over saved ones that are older. */
        public static double OPEN = 0.558;
        public static double CLOSED = 0.908;
        /** How long it takes to open or close. A servo can't tell us when it's there, so we wait this long. GUESS. Raise it if
         * balls bump into it, lower it to shoot sooner. */
        public static double SECONDS = 0.3;
    }

    /** The flywheel. */
    public static class Shooter {
        /** Encoder ticks for one turn of the WHEEL. 28 for a bare goBILDA motor turning the wheel 1 to 1. */
        public static double TICKS_PER_TURN = 28;
        /** Never ask for more than this. */
        public static double MAX_RPM = 5400;

        // --- "2 Shooter Tuner" finds these five. They're from the real robot, Dec 29. Run it again after any change to the shooter ---
        /** Volts just to beat friction. */
        public static double KS = 1.035;
        /** Volts for each RPM. */
        public static double KV = 0.002467;
        /** Volts to speed up by 1 RPM every second. Ours is small, because the wheel is light. */
        public static double KA = 0.000742;
        /** Extra volts for each RPM we are off. */
        public static double KP = 0.0124;
        /** How much speed the wheel loses by itself, in RPM per second. 0 means nobody measured it, so it uses KS / KA. */
        public static double COAST = 2261;
        /** About how long it takes to learn away a small steady error, in seconds. */
        public static double TRIM_SECONDS = 2.0;
        /** Smoothing of the speed reading, in seconds. */
        public static double SMOOTH = 0.030;

        /** Ready to shoot when the speed is this close to the target. */
        public static double READY_RPM = 60;
        /** Part speed used by KEEP_WARM. */
        public static double WARM_FRACTION = 0.7;
        /** Shoot this much harder (0.01 is 1% faster) when every shot is short. Gamepad 2: Y adds 1%, A takes 1% off. */
        public static double SPEED_TRIM = 0;
        /**
         * The intake pushes balls 2, 3 and 4 up right behind each other, and the wheel can't get all its speed back in between. We only
         * feel that when it's too late. So it gets this many volts extra ahead of time: from BURST_FROM seconds after the intake
         * starts to push, for BURST_FOR seconds. (With less than four, or when we didn't feel the first one, it starts with the next
         * one that we feel.) 0 turns it off, and more than 1.5 makes the wheel too fast when a ball is late.
         * GUESS. On the pretend robot 96 of 100 balls go in with it, and 86 without. Film real bursts to find out: how long after the
         * intake starts does ball 2 leave? BURST_FROM is that, minus 0.05. (While nobody knows, 1.25 and 0.15 are about as good.)
         */
        public static double BURST_VOLTS = 1.5;
        public static double BURST_FROM = 0.2;
        public static double BURST_FOR = 0.3;
        /** The back roller's speed compared with the main wheel. */
        public static double BACK_ROLLER_RATIO = 1.0;

        /**
         * How fast to spin at each distance, for the SIMPLE aim. The robot only uses this when SMART_AIM or
         * SHOOTER_SPEED_CONTROL is off, or when the shooter's encoder is dead.
         * Distance is from the turret to the middle of the hive opening, along the floor. GUESS, from the math in
         * the aim folder. "8 Shot Tuner" fills it in from real shots. Closer than about 44 inches it has to go faster again, to get up high enough.
         * Each line: {inches, wheel RPM, hood position 0 to 1}
         */
        public static double[][] DISTANCE_TABLE = {
                {38, 2690, 0.5},
                {44, 2550, 0.5},
                {50, 2525, 0.5},
                {56, 2550, 0.5},
                {62, 2600, 0.5},
                {68, 2655, 0.5},
                {74, 2720, 0.5},
                {80, 2790, 0.5},
                {92, 2940, 0.5},
        };
    }

    /**
     * Turns the shooter. 0 degrees is the robot's front, and left is positive.
     * The switch TURRET_AIM turns all of this off. Then the turret turns to the front and stays there, and the whole robot turns to aim.
     */
    public static class Turret {
        /**
         * False until "Turret Tune" has set up our spinning servo. Until then nothing turns them. Set it to false to
         * go back to a turret that never moves.
         */
        public static boolean SERVOS_CHECKED = false;
        /**
         * Which servo turns the turret. The one that's false never gets a signal. Since Dec 29 only Turret2 has a gear on. If that one
         * breaks, move the gear and the position wire to Turret1, make the first line true and the second one false, and run "Turret Tune".
         */
        public static boolean USE_SERVO_1 = false;
        public static boolean USE_SERVO_2 = true;
        /**
         * The ANALOG sockets where the servos' position wires are: 0 to 3 on the Control Hub, 4 to 7 for 0 to 3 on the Expansion Hub.
         * It uses both wires, and carries on with one if the other one comes loose. -1 if there's no backup wire, like with one servo.
         */
        public static double WIRE_SOCKET = 0;
        public static double BACKUP_SOCKET = -1;
        /** The volts of each wire when the turret faces the front, and the least and the most it ever says. */
        public static double WIRE_FRONT = 1.65;
        public static double WIRE_LOW = 0;
        public static double WIRE_HIGH = 3.3;
        public static double BACKUP_FRONT = 1.65;
        public static double BACKUP_LOW = 0;
        public static double BACKUP_HIGH = 3.3;
        /** True if the volts of that wire go up when the turret turns left. */
        public static boolean WIRE_CLIMBS_LEFT = false;
        public static boolean BACKUP_CLIMBS_LEFT = false;
        /** How far the servos may turn it. From the front, the cable reaches the chain after about 180 degrees to the left and 90 to the right. */
        public static double SERVO_RIGHT_END = -75;
        public static double SERVO_LEFT_END = 165;
        /** The least power that keeps it moving, and the power it takes to get it going. "Turret Tune" measures all of these. */
        public static double SERVO_LEAST_POWER = 0.05;
        public static double SERVO_START_POWER = 0.12;
        /**
         * Degrees per second for full power, if it kept getting faster the way it does at small powers. The real one doesn't: it was at
         * its fastest, 267, with half power. So this number is bigger than that.
         */
        public static double SERVO_TOP_SPEED = 560;
        /** How many seconds late the servos are. */
        public static double SERVO_LATE_SECONDS = 0.12;
        /** Each degree off adds this many degrees per second. Too high and it wiggles, too low and it's slow. */
        public static double SERVO_PULL = 12;
        /** How quickly it can stop, in degrees per second, every second. "Turret Tune" measures it. Too high and it swings past. */
        public static double SERVO_BRAKING = 2500;
        /** The most power we ever use. More doesn't make it faster. */
        public static double SERVO_MOST_POWER = 0.5;

        /**
         * Only for our spinning servo. False: it gets no signal, so you can push the turret around by hand. True: from PLAY on
         * it gets told to stand still, so it pushes back. If the turret creeps when this is true, turn it off again.
         */
        public static boolean HOLD_TURRET_STILL = false;
        /**
         * False until somebody has run "7 Turret Check". Until then the turret motor stays off, because
         * with wrong numbers it could turn too far and rip a wire. The whole robot turns to aim instead.
         */
        public static boolean CHECKED = false;
        /** Encoder ticks for one full turn of the TURRET (motor ticks times the gearing). GUESS. "7 Turret Check" measures
         * this, both limits, KP, KD, KV and KS. */
        public static double TICKS_PER_TURN = 2150;
        /** How far it can turn each way before something hits or a wire pulls. GUESS. Start small! */
        public static double MIN_DEGREES = -90;
        public static double MAX_DEGREES = 90;
        /** Power for each degree off, and power to calm it down when it's moving fast. */
        public static double KP = 0.03;
        public static double KD = 0.0012;
        /** Power for each degree per second of turning. Lets it stay on target while the robot turns. */
        public static double KV = 0.0028;
        /** The least power that moves it. */
        public static double KS = 0.05;
        public static double MAX_POWER = 0.8;
        /** Close enough to shoot. */
        public static double READY_DEGREES = 2.0;
        /** Aim this many degrees farther left when every shot goes right. Gamepad 2: X is left, B is right. */
        public static double TRIM_DEGREES = 0;
        /** Where the middle of the turret is on the robot, in inches from the middle of the robot. */
        public static double FORWARD_INCHES = 0;
        public static double LEFT_INCHES = 0;
        /** Only for a turret on a servo: the servo position at 0 degrees, and how much it changes in one degree. */
        public static double SERVO_MIDDLE = 0.5;
        public static double SERVO_PER_DEGREE = 1.0 / 270;
    }

    /** Counting balls by feeling the wheels slow down. "3 Count Shots" and "4 Count Intake" find these. */
    public static class Counting {
        public static int FULL = 4;
        /** The bite one ball takes out of the wheel's speed. A bit too low is fine, too high misses balls. From the real robot, Dec 29:
         * 137 to 230. "3 Count Shots" measures it. */
        public static double RPM_PER_BALL = 145;
        /** The wheel speed we measured that at. A ball takes a bigger bite out of a faster wheel, so at other speeds the robot
         * works it out from this. */
        public static double AT_RPM = 3000;
        /** Count a ball when this much of a bite is missing. Lower catches more, higher ignores more noise. */
        public static double BITE_TO_COUNT = 0.60;
        /** Less than this many RPM missing is never a ball. The real wheel wobbles by up to 76 with no ball near it (Dec 29). With a
         * lower number the robot counts balls that aren't there, and stops feeding before the first one is out. */
        public static double SMALLEST_DIP = 85;
        /** Forgives small leftover errors this slowly. See ShotCounter.java. */
        public static double FORGIVE_SECONDS = 0.30;

        /**
         * Every ball makes the intake motor push harder for a moment. A bump of more than this many amps is a ball. On the real
         * robot (Dec 29) nine balls made bumps of 0.45 and up, and 0.2 to 0.35 counted them all. "4 Count Intake" measures it.
         */
        public static double AMPS_PER_BALL = 0.30;
        /** The amps it takes to speed the intake up by 1000 ticks per second, every second. From the real robot,
         * Dec 29. See Intake.checkForBall(). */
        public static double AMPS_TO_SPEED_UP = 0.20;
        /** Ignore this long after the intake starts, while it speeds up. */
        public static double INTAKE_START_SECONDS = 0.40;
        /** A jump of this many volts means the wheels just started or stopped hard. Then a bump has to be twice as big for 0.3 seconds. */
        public static double BATTERY_JUMP = 0.5;

        /** For CountCheck. The intake pulls 1.0 to 1.6 amps with two balls, 2.9 to 4.8 with three, and 5.7 to 7.4 with four. */
        public static double RUBBING_AMPS = 2.2;
        public static double FULL_AMPS = 5.2;
        /** It has to stay that way this long. */
        public static double SURE_SECONDS = 0.2;
    }

    /** Facts about the BIOBUZZ field. For red. The code turns them around for blue. */
    public static class Field {
        /** The middle of our hive, and the middle of its raised opening. (The smart aim has its own copy, in aim/Hive.java.) */
        public static double HIVE_X = -12.75;
        public static double OPENING_Y = 16.5;
        /** How many yellow balls tip an empty cell, and how much a red or blue ball counts for. */
        public static double BALLS_TO_TIP = 8;
        public static double NECTAR_WORTH = 1.65;
        /** Stop feeding this long after the ball that should tip the hive. */
        public static double TIP_PAUSE_SECONDS = 1.0;

        /** The robot shoots best from this far back, straight out from the opening. GUESS. */
        public static double SHOOT_MIN_INCHES = 44;
        public static double SHOOT_MAX_INCHES = 75;
        /** And no more than this many degrees off to the side. */
        public static double SHOOT_MAX_SIDE_DEGREES = 35;
        /** Where we park: partly in our own loading zone, not touching the wall. */
        public static double PARK_X = -56;
        public static double PARK_Y = 35;
        public static double PARK_DEGREES = 90;
    }

    /** Autonomous. Every spot is written for red. The code turns them around for blue. */
    public static class Auto {
        /** Start spots. Touching the wall, with the front (the intake) facing the hive. {x, y, degrees} */
        public static double[] START_FIRST = {-13, -61.4, 90};      // straight out from the end that starts up
        public static double[] START_SECOND = {-10.5, 61.4, -90};   // the other side, for after the first tip
        /** When we shoot SECOND, wait this many seconds for our partner to tip the hive. Change it with the D-pad in INIT. */
        public static int WAIT_FOR_PARTNER = 8;
        /** Speed while picking up balls, in inches per second. */
        public static double PICKUP_SPEED = 12;
        /** The four balls in our garden are in a line along the wall. Drive from the first x to the second x. */
        public static double GARDEN_Y = -61.0;
        public static double GARDEN_FROM_X = -38;
        public static double GARDEN_TO_X = -59;
        /** Lane between the hive and our wall, to get from one side of the hive to the other. */
        public static double LANE_X = -47;
        /** Where to shoot the second load from, on the far side. */
        public static double[] SECOND_SHOT = {-36, 49, -90};
        /**
         * The longest plan goes back for the balls that fell out when the hive tipped. It drives through these spots with the
         * intake on, and stops as soon as it has four. Watch where they really land, then move these. {x, y, degrees}
         */
        public static double[][] SWEEP = {{-44, -56, 0}, {-17, -56, 0}, {-17, -41, 180}, {-42, -41, 180}};
        /** If we didn't feel all the balls go, keep feeding until this long after we started shooting. */
        public static double KEEP_SHOOTING_SECONDS = 4.5;
        /** With this many seconds gone, drop everything and go park. */
        public static double PARK_BY = 23.5;
        /** Everything stops here, a little before the real end at 30, so nothing is still moving. */
        public static double STOP_BY = 29.5;
        /** If the position fails, LEAVE is just driving forward this long at this power. */
        public static double BLIND_LEAVE_SECONDS = 0.7;
        public static double BLIND_LEAVE_POWER = 0.35;
    }

    /**
     * The three backup shots, for when the position fails. Press Y, then A, B or X.
     *
     * They're spots you can find by feel, because the robot is pushed against a wall. Back bumper
     * flat on the audience wall or the wall across from it, whichever one the raised opening faces,
     * and front pointing at the middle of the field.
     *
     * Our turret can't turn by itself, so B and X are the same shot: back into our corner until BOTH back corners
     * of the robot touch the walls. Then the front points out at the hive.
     *
     * Each line: {wheel RPM, turret degrees, hood position}. GUESS. "8 Shot Tuner" sets them from real shots.
     */
    public static class Spots {
        /** A (bottom button): right in front of our hive, looking straight at it. */
        public static double[] STRAIGHT = {2540, 0, 0.5};
        /** X (left button): pushed into the corner with the hive on the robot's LEFT. */
        public static double[] HIVE_ON_LEFT = {2640, 47, 0.5};
        /** B (right button): pushed into the corner with the hive on the robot's RIGHT. */
        public static double[] HIVE_ON_RIGHT = {2640, -47, 0.5};
        /** B or X when there's no turret: backed into the corner until both back corners touch the walls, so the robot points out at 45 degrees. */
        public static double[] CORNER_NO_TURRET = {2580, 0, 0.5};
    }

    /** Live data is only allowed when we're not at a match. */
    public static boolean isLiveViewAllowed() {
        return Switches.LIVE_VIEW && !Switches.COMPETITION;
    }

    private Settings() {
    }
}
