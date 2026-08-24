package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;



/*
 * This file contains an example of a Linear "OpMode".
 * An OpMode is a 'program' that runs in either the autonomous or the teleop period of an FTC match.
 * The names of OpModes appear on the menu of the FTC Driver Station.
 * When a selection is made from the menu, the corresponding OpMode is executed.
 *
 * This particular OpMode illustrates driving a 4-motor Omni-Directional (or Holonomic) robot.
 * This code will work with either a Mecanum-Drive or an X-Drive train.
 * Both of these drives are illustrated at https://gm0.org/en/latest/docs/robot-design/drivetrains/holonomic.html
 * Note that a Mecanum drive must display an X roller-pattern when viewed from above.
 *
 * Also note that it is critical to set the correct rotation direction for each motor. See details below.
 *
 * Holonomic drives provide the ability for the robot to move in three axes (directions) simultaneously.
 * Each motion axis is controlled by one Joystick axis.
 *
 * 1) Axial: Driving forward and backward Left-joystick Forward/Backward
 * 2) Lateral: Strafing right and left Left-joystick Right and Left
 * 3) Yaw: Rotating Clockwise and counter clockwise Right-joystick Right and Left
 *
 * This code is written assuming that the right-side motors need to be reversed for the robot to drive forward.
 * When you first test your robot, if it moves backward when you push the left stick forward, then you must flip
 * the direction of all 4 motors (see code below).
 *
 * Use Android Studio to Copy this Class, and Paste it into your team's code folder with a new name.
 * Remove or comment out the @Disabled line to add this OpMode to the Driver Station OpMode list
 */

@TeleOp(name="Basic: Omni Linear OpMode Nkosi", group="Linear OpMode")
public class BasicOmniOpMode_LinearModified extends LinearOpMode {

    // Declare OpMode members for each of the 4 motors.
    private double targetVelocity = 1700.0;
    private boolean isPushing = false;
    private ElapsedTime runtime = new ElapsedTime();
    private ElapsedTime shooterTimer = new ElapsedTime();
    private DcMotor frontLeftDrive = null;
    private DcMotor backLeftDrive = null;
    private DcMotor frontRightDrive = null;
    private DcMotor backRightDrive = null;
    private DistanceSensor leftDistanceSensor = null;
    private DistanceSensor rightDistanceSensor = null;

    private boolean ballDetected = false;
    private boolean waitingForBall = false;
    private DcMotorEx shooterLeft = null;
    private DcMotorEx shooterRight = null;
    private Servo leftSpindexer = null;
    private Servo rightSpindexer = null;
    private Servo transfer = null;

    private DcMotor intake = null;
    double position=0;

    @Override
    public void runOpMode() {

// Initialize the hardware variables. Note that the strings used here must correspond
// to the names assigned during the robot configuration step on the DS or RC devices.
        int pos=0;
        double[] intakePositions = {0.045, 0.28, 0.535};
        double[] shootingPositions = {0.18, 0.42, 0.67};
        double homePosition = 0.365;
        double transferPosition = 0.46;
        double shootVoltage=0;

        frontLeftDrive = hardwareMap.get(DcMotor.class, "FL");
        backLeftDrive = hardwareMap.get(DcMotor.class, "BL");
        frontRightDrive = hardwareMap.get(DcMotor.class, "FR");
        backRightDrive = hardwareMap.get(DcMotor.class, "BR");
        leftDistanceSensor = hardwareMap.get(DistanceSensor.class, "distanceSensor");
        rightDistanceSensor = hardwareMap.get(DistanceSensor.class, "distanceSensor");

        intake = hardwareMap.get(DcMotor.class, "intakeMotor");

        leftSpindexer = hardwareMap.get(Servo.class, "leftSpindexerServo");
        rightSpindexer = hardwareMap.get(Servo.class, "rightSpindexerServo");

        transfer = hardwareMap.get(Servo.class, "leftTransferServo");

        shooterLeft=hardwareMap.get(DcMotorEx.class,"leftFlyWheelMotor");
        shooterRight=hardwareMap.get(DcMotorEx.class,"rightFlyWheelMotor");


// ########################################################################################
// !!! IMPORTANT Drive Information. Test your motor directions. !!!!!
// ########################################################################################
// Most robots need the motors on one side to be reversed to drive forward.
// The motor reversals shown here are for a "direct drive" robot (the wheels turn the same direction as the motor shaft)
// If your robot has additional gear reductions or uses a right-angled drive, it's important to ensure
// that your motors are turning in the correct direction. So, start out with the reversals here, BUT
// when you first test your robot, push the left joystick forward and observe the direction the wheels turn.
// Reverse the direction (flip FORWARD <-> REVERSE ) of any wheel that runs backward
// Keep testing until ALL the wheels move the robot forward when you push the left joystick forward.
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);

        frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
// Wait for the game to start (driver presses START)
        telemetry.addData("Status", "Initialized");
        telemetry.update();
        leftDistanceSensor = hardwareMap.get(DistanceSensor.class, "leftDistance");
        rightDistanceSensor = hardwareMap.get(DistanceSensor.class, "rightDistance");

        leftSpindexer.setPosition(intakePositions[0]);
        rightSpindexer.setPosition(intakePositions[0]);

        transfer.setPosition(homePosition);

        shooterLeft.setDirection(DcMotorEx.Direction.REVERSE);
        shooterLeft.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);

        shooterRight.setDirection(DcMotorEx.Direction.FORWARD);
        shooterRight.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);

        shooterLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooterLeft.setVelocityPIDFCoefficients(2.0, 0, 0, 11.7);
        shooterRight.setVelocityPIDFCoefficients(2.0, 0, 0, 11.7);
        waitForStart();
        runtime.reset();

// run until the end of the match (driver presses STOP)
        while (opModeIsActive()) {

            double distance = leftDistanceSensor.getDistance(DistanceUnit.CM);


            telemetry.addData("Distance", "%.1f cm", distance);

            double max;

// POV Mode uses left joystick to go forward & strafe, and right joystick to rotate.
            double axial = -gamepad1.left_stick_y; // Note: pushing stick forward gives negative value
            double lateral = gamepad1.left_stick_x;
            double yaw = gamepad1.right_stick_x;

// Combine the joystick requests for each axis-motion to determine each wheel's power.
// Set up a variable for each drive wheel to save the power level for telemetry.
            double frontLeftPower = axial + lateral + yaw;
            double frontRightPower = axial - lateral - yaw;
            double backLeftPower = axial - lateral + yaw;
            double backRightPower = axial + lateral - yaw;

// Normalize the values so no wheel power exceeds 100%
// This ensures that the robot maintains the desired motion.
            max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
            max = Math.max(max, Math.abs(backLeftPower));
            max = Math.max(max, Math.abs(backRightPower));

            if (max > 1.0) {
                frontLeftPower /= max;
                frontRightPower /= max;
                backLeftPower /= max;
                backRightPower /= max;
            }

// This is test code:
//
// Uncomment the following code to test your motor directions.
// Each button should make the corresponding motor run FORWARD.
// 1) First get all the motors to take to correct positions on the robot
// by adjusting your Robot Configuration if necessary.
// 2) Then make sure they run in the correct direction by modifying the
// the setDirection() calls above.
// Once the correct motors move in the correct direction re-comment this code.

/*
frontLeftPower = gamepad1.x ? 1.0 : 0.0; // X gamepad
backLeftPower = gamepad1.a ? 1.0 : 0.0; // A gamepad
frontRightPower = gamepad1.y ? 1.0 : 0.0; // Y gamepad
backRightPower = gamepad1.b ? 1.0 : 0.0; // B gamepad
*/

// Send calculated power to wheels
            frontLeftDrive.setPower(frontLeftPower);
            frontRightDrive.setPower(frontRightPower);
            backLeftDrive.setPower(backLeftPower);
            backRightDrive.setPower(backRightPower);

            // Automatic ball detection
            double leftDist = leftDistanceSensor.getDistance(DistanceUnit.CM);
            double rightDist = rightDistanceSensor.getDistance(DistanceUnit.CM);

// Change this value depending on how close the ball is to the sensors
            double detectionDistance = 5.0;

            boolean ballSeen =
                    leftDist < detectionDistance ||
                            rightDist < detectionDistance;

// Ball has entered the sensor area
            if (ballSeen && !waitingForBall) {

                waitingForBall = true;

                // Move to the next spindexer slot
                pos++;

                if (pos >= 3) {
                    pos = 0;
                }

                leftSpindexer.setPosition(intakePositions[pos]);
                rightSpindexer.setPosition(intakePositions[pos]);
            }

// Don't detect the same ball repeatedly
            if (!ballSeen) {
                waitingForBall = false;


//Intake code
            if (gamepad1.rightTriggerWasPressed()){
                intake.setPower(0.8);
            }
            if (gamepad1.rightTriggerWasReleased()){
                intake.setPower(0);
            }

//Outtake code
            if (gamepad1.leftTriggerWasPressed()){
                intake.setPower(-0.8);
            }
            if (gamepad1.leftTriggerWasReleased()){
                intake.setPower(0);
            }


//Spindexer Intake
// if (gamepad1.leftBumperWasPressed()){
// pos++;
// leftSpindexer.setPosition(positions[pos%3]);
// rightSpindexer.setPosition(positions[pos%3]);
// }
            if (gamepad1.ballDetected()){
                pos=pos+1;
                if(pos>=3){
                    pos=0;
                }
                leftSpindexer.setPosition(intakePositions[pos]);
                rightSpindexer.setPosition(intakePositions[pos]);
//add wait so that people don't keep pressing while it's swapping
//upgrade to include external encoder.
//could add opposite direction
            }

            if (gamepad1.rightBumperWasPressed()){
                pos=pos+1;
                if(pos>=3){
                    pos=0;
                }
                leftSpindexer.setPosition(shootingPositions[pos]);
                rightSpindexer.setPosition(shootingPositions[pos]);
            }

// Speed Adjustment Logic (A increases, B decreases)
            if (gamepad1.aWasPressed()) {
                targetVelocity += 100;
            }
            if (gamepad1.bWasPressed()) {
                targetVelocity -= 100;
            }

// Constantly apply the target velocity to the motors by default
            shooterLeft.setVelocity(targetVelocity);
            shooterRight.setVelocity(targetVelocity);

            double distance = rightDistanceSensor.getDistance(DistanceUnit.CM);
            double distance = leftDistanceSensor.getDistance(DistanceUnit.CM);


            if (distance < 10) {
                intake.setPower(0);
            } else {
                intake.setPower(0.8);
            }

// X Button Non-Blocking Push Request
            if (gamepad1.xWasPressed() && !isPushing) {
                transfer.setPosition(transferPosition);
                shooterTimer.reset();
                isPushing = true;
            }

// Automatic retract once 0.5 seconds passes
            if (isPushing && shooterTimer.seconds() >= 0.5) {
                transfer.setPosition(homePosition);
                isPushing = false;
            }

// Telemetry
            telemetry.addData("Status", "Run Time: " + runtime.toString());
            telemetry.addData("Target Velocity", targetVelocity);
            telemetry.addData("Left Actual Vel", shooterLeft.getVelocity());
            telemetry.addData("Right Actual Vel", shooterRight.getVelocity());
            telemetry.update();
            telemetry.addData("Left Distance", "%.1f cm", leftDistanceSensor);
            telemetry.addData("Right Distance", "%.1f cm", rightDistanceSensor);
                telemetry.addData("Left Sensor", "%.1f cm", leftDist);
                telemetry.addData("Right Sensor", "%.1f cm", rightDist);
                telemetry.addData("Spindexer Slot", pos);
                telemetry.addData("Ball Detected", ballSeen);
        }
    }}}
