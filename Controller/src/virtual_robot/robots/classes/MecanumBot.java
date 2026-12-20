package virtual_robot.robots.classes;

import com.qualcomm.hardware.bosch.BNO055IMUImpl;
import com.qualcomm.hardware.rev.RevBlinkinLedDriver;
import com.qualcomm.robotcore.hardware.*;
import com.qualcomm.robotcore.hardware.configuration.MotorType;
import com.qualcomm.robotcore.util.ElapsedTime;
import javafx.application.Platform;
import javafx.fxml.FXML;
import javafx.scene.Group;
import javafx.scene.paint.Color;
import javafx.scene.shape.Rectangle;
import javafx.scene.shape.Shape;
import javafx.scene.transform.Rotate;
import virtual_robot.config.Config;
import virtual_robot.controller.BotConfig;
import virtual_robot.controller.VirtualBot;
import virtual_robot.controller.VirtualRobotController;
import virtual_robot.util.AngleUtils;
import virtual_robot.util.BlinkinLook;

/**
 * For internal use only. Represents a robot with four mecanum wheels, color sensor, four distance sensors,
 * a BNO055IMU, a Servo-controlled arm on the back, and three dead-wheel encoder pods
 *
 * MecanumBot is the controller class for the "mecanum_bot.fxml" markup file.
 *
 */
@BotConfig(name = "Mecanum Bot", filename = "mecanum_bot")
public class MecanumBot extends MecanumPhysicsBase {

    private ServoImpl servo = null;

    private MotorType encoderMotorType;
    private DeadWheelEncoder rightEncoder = null;
    private DeadWheelEncoder leftEncoder = null;
    private DeadWheelEncoder xEncoder = null;

    // backServoArm is instantiated during loading via a fx:id property.
    @FXML Rectangle backServoArm;

    @FXML private Group blinkinGroup;
    private Shape[] leds = null;
    private Color[] blinkinColors = null;
    private ElapsedTime blinkinTimer = new ElapsedTime();

    //Dimensions in inches for encoder wheels.
    //Right and left encoder wheels are oriented parallel to robot-Y axis (i.e., fwd-reverse)
    //X Encoder wheel is oriented parallel to the robot-X axis (i.e., right-left axis)
    private final double ENCODER_WHEEL_DIAMETER = 2.0;
    //Distances of right and left encoder wheels from robot centerline (i.e., the robot-X coordinates of the wheels)
    private final double LEFT_ENCODER_X = -6.0;
    private final double RIGHT_ENCODER_X = 6.0;
    //Distance of X-Encoder wheel from robot-X axis (i.e., the robot-Y coordinate of the wheel)
    private final double X_ENCODER_Y = 0.0;

    //Dimensions in pixels -- to be determined in the constructor
    private double encoderWheelRadius;
    private double leftEncoderX;
    private double rightEncoderX;
    private double xEncoderY;

    public MecanumBot(){
        super();
    }

    public void initialize(){
        super.initialize();
        hardwareMap.setActive(true);
        servo = (ServoImpl)hardwareMap.servo.get("back_servo");
        leftEncoder = hardwareMap.get(DeadWheelEncoder.class, "enc_left");
        rightEncoder = hardwareMap.get(DeadWheelEncoder.class, "enc_right");
        xEncoder = hardwareMap.get(DeadWheelEncoder.class, "enc_x");

        octoQuad.setEncoder(4, leftEncoder);
        octoQuad.setEncoder(5, rightEncoder);
        octoQuad.setEncoder(6, xEncoder);

        //Dimensions in pixels
        encoderWheelRadius = 0.5 * ENCODER_WHEEL_DIAMETER * botWidth / 18.0;
        leftEncoderX = LEFT_ENCODER_X * botWidth / 18.0;
        rightEncoderX = RIGHT_ENCODER_X * botWidth / 18.0;
        xEncoderY = X_ENCODER_Y * botWidth / 18.0;

        hardwareMap.setActive(false);
        backServoArm.getTransforms().add(new Rotate(0, 37.5, 67.5));

        if (Config.SHOW_BLINKIN) {
            leds = blinkinGroup.getChildren()
                    .stream()
                    .filter(Shape.class::isInstance)
                    .map(Shape.class::cast)
                    .toList()
                    .toArray(Shape[]::new);
        } else {
            blinkinGroup.setVisible(false);
        }
    }

    protected void createHardwareMap(){
        super.createHardwareMap();
        encoderMotorType = MotorType.Neverest40;
        hardwareMap.put("back_servo", new ServoImpl());
        String[] encoderNames = new String[] {"enc_right", "enc_left", "enc_x"};
        for (int i=0; i<3; i++){
            hardwareMap.put(encoderNames[i], new DeadWheelEncoder(MOTOR_TYPE, motorController1, i));
        }
    }

    public synchronized void updateStateAndSensors(double millis){

        //Save old x, y, and headingRadians values for updating free wheel encoders later
        double xOld = x;
        double yOld = y;
        double headingOld = headingRadians;

        //Compute new pose and update various sensors
        super.updateStateAndSensors(millis);

        //For the deadwheel encoders, recalculate dXR and dYR to take into account the fact that the robot
        //may have run into the wall.
        double deltaX = x - xOld;
        double deltaY = y - yOld;
        double headingChange = AngleUtils.normalizeRadians(headingRadians - headingOld);
        double avgHeading = AngleUtils.normalizeRadians(headingOld + 0.5 * headingChange);
        double sin = Math.sin(avgHeading);
        double cos = Math.cos(avgHeading);

        double dxR = deltaX * cos + deltaY * sin;
        double dyR = -deltaX * sin + deltaY * cos;

        //Compute radians of rotation of each dead wheel encoder
        double rightEncoderRadians = (dyR + rightEncoderX * headingChange) / encoderWheelRadius;
        double leftEncoderRadians = -(dyR + leftEncoderX * headingChange) / encoderWheelRadius;
        double xEncoderRadians = -(dxR - xEncoderY * headingChange) / encoderWheelRadius;

        //Update positions of the dead wheel encoders
        rightEncoder.update(rightEncoderRadians, millis);
        leftEncoder.update(leftEncoderRadians, millis);
        xEncoder.update(xEncoderRadians, millis);


        /*
         * Update the blinkin colors array. These will be applied to the UI in the updateDisplay
         * method, since it is only called on the UI thread.
         */
        if (Config.SHOW_BLINKIN) {
            RevBlinkinLedDriver.BlinkinPattern pattern = blinkin.getPattern();
            blinkinColors = BlinkinLook.frame(pattern == null? RevBlinkinLedDriver.BlinkinPattern.BLACK : pattern,
                    Config.BLINKIN_COLOR_1, Config.BLINKIN_COLOR_2, blinkinTimer.seconds(), leds.length);
        }

    }

    public synchronized void updateDisplay(){
        super.updateDisplay();
        ((Rotate)backServoArm.getTransforms().get(0)).setAngle(-180.0 * servo.getInternalPosition());

        // Set the colors on the blinkin
        if (Config.SHOW_BLINKIN && blinkinColors != null && blinkinColors.length == leds.length){
            for (int i=0; i<leds.length; i++){
                leds[i].setFill(blinkinColors[i]);
            }
        }
    }

    public void powerDownAndReset(){
        super.powerDownAndReset();
        rightEncoder.stopAndReset();
        leftEncoder.stopAndReset();
        xEncoder.stopAndReset();
        blinkinColors = null;

        if (Config.SHOW_BLINKIN){
            Platform.runLater(()->{
                for (int i=0; i<leds.length; i++){
                    leds[i].setFill(Color.BLACK);
                }
            });
        }

    }


}
