package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.teamcode.hardware.EncoderBasedCurrentLimitingMotor;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;


public class IntakeTransfer {
    private static final double BLOCKER_CLOSED_POSITION = 0.37;
    private static final double BLOCKER_OPEN_POSITION = 0.6;

    private static final double FLOWER_RAMP_DOWN_LEFT = 0.975;
    private static final double FLOWER_RAMP_DOWN_RIGHT = 0;
    private static final double FLOWER_RAMP_UP_LEFT = 0;
    private static final double FLOWER_RAMP_UP_RIGHT = 0.925;
    private static final double FLOWER_RAMP_SLIGHTLY_UP_LEFT = 0.875;
    private static final double FLOWER_RAMP_SLIGHTLY_UP_RIGHT = 0.1;
    private static final double AUTO_SHOT_LENGTH = 3; // Seconds
    private static final double AUTO_BALL_WAIT_TIMEOUT = 2; // Seconds

    private static final double DIGITAL_THRESHOLD = 40; // CM-ish
    private static final double MAX_CURRENT = 7.5;
    private static final double MAX_CURRENT_SHOOTING = 10;

    private DcMotorEx intakeMotor;
    private DcMotorEx transferMotor1;
    private DcMotorEx transferMotor2;
    private Servo blockerServo;
    private Servo flowerServoLeft;
    private Servo flowerServoRight;
    private AnalogInput distanceSensor;

    private EncoderBasedCurrentLimitingMotor intakeCurrentLimiter;
    private EncoderBasedCurrentLimitingMotor transferCurrentLimiter1;
    private EncoderBasedCurrentLimitingMotor transferCurrentLimiter2;

    private int ballCount = 0;
    private boolean isObjectPresent = false;
    private boolean shooting = false;
    private boolean on = false;
    private boolean reversed = false;

    long blockStartTime = 0;
    boolean wasBlocked = false;
    long fullTimeThresholdMs = 500;//TODO


    /**
     * Initialize hardware for intake/transfer.
     *
     * @param hardwareMap hardware map from opmode
     */
    public IntakeTransfer(HardwareMap hardwareMap) {
        distanceSensor = hardwareMap.get(AnalogInput.class, "breakbeam");

        intakeMotor = hardwareMap.get(DcMotorEx.class, "intake");
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);

        transferMotor1 = hardwareMap.get(DcMotorEx.class, "transfer");
        transferMotor1.setDirection(DcMotorSimple.Direction.REVERSE);

        transferMotor2 = hardwareMap.get(DcMotorEx.class, "");//TODO
        transferMotor2.setDirection(DcMotorSimple.Direction.FORWARD);//TODO

        blockerServo = hardwareMap.get(Servo.class, "blocker");

        flowerServoLeft = hardwareMap.get(Servo.class, "leftRamp");
        flowerServoRight = hardwareMap.get(Servo.class, "rightRamp");


        // Initializing hardware from hardware map

        VoltageSensor voltageSensor = hardwareMap.get(VoltageSensor.class, "Control Hub");
        intakeCurrentLimiter = new EncoderBasedCurrentLimitingMotor(intakeMotor, voltageSensor);
        transferCurrentLimiter1 = new EncoderBasedCurrentLimitingMotor(transferMotor1, voltageSensor);
        transferCurrentLimiter2 = new EncoderBasedCurrentLimitingMotor(transferMotor2, voltageSensor);
    }

    /**
     * Spins motors forward on intake and transfer
     */
    public void activateIntake() {
        on = true;
        reversed = false;
    }

    /**
     * Spins motors reverse on intake and transfer
     */
    public void reverseIntake() {
        on = true;
        reversed = true;
    }

    /**
     * Stops the intake motor from spinning
     */
    public void disableintake() {
        on = false;
    }

    /**
     * Updates the motor to achieve target current.
     */
    public void updateCurrentLimiting() {
        double intakeTargetCurrent = 0;
        double transfer1TargetCurrent = 0;
        double transfer2TargetCurrent = 0;
        if (on) {
            double direction = reversed ? -1.0 : 1.0;
            if (shooting) {
                intakeTargetCurrent = direction * MAX_CURRENT_SHOOTING;
                transfer1TargetCurrent = direction * MAX_CURRENT_SHOOTING;
                transfer2TargetCurrent = direction * MAX_CURRENT_SHOOTING;
            } else {
                intakeTargetCurrent = direction * MAX_CURRENT;
                transfer1TargetCurrent = direction * MAX_CURRENT;
            }
            if (getBallDetection()) {
                intakeTargetCurrent =  -MAX_CURRENT;
            }
        }
        intakeCurrentLimiter.controlCurrent(intakeTargetCurrent); // TODO change when good robot
        transferCurrentLimiter1.controlCurrent(transfer1TargetCurrent);
        transferCurrentLimiter2.controlCurrent(transfer2TargetCurrent);
    }

    public boolean isBeamBroken() {
        return getCurrentDistance() > DIGITAL_THRESHOLD;
    }

    /**
     * When the reverse intake is running, stops taking distance data.
     * Prevents counting 50 objects in one second for just one ball by;
     * 1)Checks if previous distance is larger than/equal to the distance with no balls(If it was smaller, that means there's a ball passing in multiple loops, and it will double count)
     * 2)Checks if current distance is smaller than the empty distance(If it was greater, that means there is no ball passing, therefore would not count)
     * 3)Check for above statments to be true and then makes sure ball detection does not exceed 4 balls.
     * 4)Then adds +1 object.
     */
    public void updateBallCount() {
        boolean beamBroken = isBeamBroken();
        if (!isObjectPresent && beamBroken) {
            if (!reversed) {
                if (ballCount < 4) {
                    ballCount++;
                }
            } else if (reversed) {
                if (ballCount > 0) {
                    ballCount--;
                }
            }
            isObjectPresent = true;
        }
        if (isObjectPresent && !beamBroken) {
            isObjectPresent = false;
        }
    }

    /**
     * Returns current ball count from inside of robot
     *
     * @return ball count
     */
    public int getBallCount() {
        return ballCount;
    }

    public void updateBallDetection() {
        boolean beamBroken = isBeamBroken();
        if (beamBroken) {
            if (!wasBlocked) {
                blockStartTime = System.currentTimeMillis();
                wasBlocked = true;
            }

        } else {
            wasBlocked = false;
        }

    }

    public boolean getBallDetection() {
        boolean beamBroken = isBeamBroken();
        return beamBroken && ((System.currentTimeMillis() - blockStartTime) >= fullTimeThresholdMs);
    }


    /**
     * Sets blocker servo to open and lets balls out
     * Clears ball count
     */
    public void startBallRelease() {
        blockerServo.setPosition(BLOCKER_OPEN_POSITION);
        ballCount = 0;
        shooting = true;
    }

    /**
     * Sets blocker servo to close and stops letting balls out
     */
    public void stopBallRelease() {
        blockerServo.setPosition(BLOCKER_CLOSED_POSITION);
        shooting = false;
    }

    /**
     * Sets arm servos to up
     */
    public void flowerIntakeArmUp() {
//        flowerServoLeft.setPosition(FLOWER_RAMP_UP_LEFT);
        flowerServoRight.setPosition(FLOWER_RAMP_UP_RIGHT);
    }

    /**
     * Sets arm servos slightly up to not hit on flower
     */
    public void flowerIntakeArmSlightlyUp() {
//        flowerServoLeft.setPosition(FLOWER_RAMP_SLIGHTLY_UP_LEFT);
        flowerServoRight.setPosition(FLOWER_RAMP_SLIGHTLY_UP_RIGHT);
    }

    /**
     * Sets arm servos down
     */
    public void flowerIntakeArmDown() {
//      flowerServoLeft.setPosition(FLOWER_RAMP_DOWN_LEFT);
        flowerServoRight.setPosition(FLOWER_RAMP_DOWN_RIGHT);
    }

    /**
     * Gets the current distance detected by the distance sensor
     *
     * @return distance (CM)
     */
    public double getCurrentDistance() {
        return (distanceSensor.getVoltage() / 3.3) * 100;
    }

    public Command intakeActivateCommand = instant(this::activateIntake);

    public Command intakeOffCommand = instant(this::disableintake);

    public Command intakeArmDownCommand = instant(this::flowerIntakeArmDown);

    public Command intakeArmUpCommand = instant(this::flowerIntakeArmUp);

    public Command intakeArmSlightlyUpCommand = instant(this::flowerIntakeArmSlightlyUp);

    public Command shootCommand = sequential(
            instant(this::startBallRelease),
            waitMs(AUTO_SHOT_LENGTH * 1000),
            instant(this::stopBallRelease)
    );

    public Command waitUntilFullCommand = deadline(
            waitMs(AUTO_BALL_WAIT_TIMEOUT * 1000),
            waitUntil(() -> getBallCount() >= 4)
    );
}