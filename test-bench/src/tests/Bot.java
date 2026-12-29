package tests;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import org.firstinspires.ftc.teamcode.robot.Robot;
import java.lang.reflect.Field;
/** Gets at private parts of a program, so a test can see what it's thinking. */
final class Bot {
    static Robot of(OpMode op) { return (Robot) get(op, "robot"); }
    static Object get(Object o, String name) { try { Field f = o.getClass().getDeclaredField(name); f.setAccessible(true); return f.get(o); } catch (Exception e) { throw new RuntimeException(e); } }
}
