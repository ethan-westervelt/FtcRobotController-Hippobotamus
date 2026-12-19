package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Turret Shooter Test", group = "Test")
public class biobuzzTurret extends LinearOpMode {

    // Hardware devices
    private DcMotorEx shooter;
    private ServoImplEx turret;

    // --- SHOOTER CONSTANTS ---
    private static final double TICKS_PER_REV = 28.0; // REV HD Hex (41-1291) bare motor
    private double targetRPM = 3500.0;

    // Starting PI + Feedforward gains (non-final so they can be tuned live)
    private double kP = 10.0;
    private double kI = 0.5;
    private double kD = 0.0;
    private double kF = 32767.0 / 2800.0;

    // --- TURRET CONSTANTS (Default 360-deg Servo Mode) ---
    private static final double SERVO_MAX_DEGREES = 360.0;
    private static final double TURRET_GEAR_RATIO = 1.5;   // 1.5 servo rotations = 1 turret rotation
    private static final double TURRET_MAX_SWEEP = SERVO_MAX_DEGREES / TURRET_GEAR_RATIO; // 240 deg (-120 to +120)
    private static final double MAX_TURRET_SPEED_DEG_PER_SEC = 300.0;

    private double targetServoPos = 0.5; // 0.5 = 0 degrees (center)
    private ElapsedTime loopTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        // 1. Initialize Shooter Motor (Configured as "shooter")
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        PIDFCoefficients pidf = new PIDFCoefficients(kP, kI, kD, kF);
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);

        // 2. Initialize Axon MK2 in Standard Servo Mode (Configured as "turret")
        turret = hardwareMap.get(ServoImplEx.class, "turret");
        turret.setDirection(Servo.Direction.FORWARD);
        turret.setPwmRange(new PwmControl.PwmRange(500, 2500));

        // Center turret on Init
        turret.setPosition(targetServoPos);

        telemetry.addLine("Ready! Hold A for shooter. X/Y: RPM. D-Pad Up/Down: kP. Triggers: Turret.");
        telemetry.update();

        waitForStart();
        loopTimer.reset();

        while (opModeIsActive()) {
            double dt = loopTimer.seconds();
            loopTimer.reset();

            // Adjust target RPM with X (+10) and Y (-10)
            if (gamepad1.xWasReleased()) {
                targetRPM += 10.0;
            } else if (gamepad1.yWasReleased()) {
                targetRPM -= 10.0;
            }
            targetRPM = Range.clip(targetRPM, 0.0, 6000.0);

            // Adjust kP live with D-Pad Up (+0.5) and D-Pad Down (-0.5)
            boolean pidChanged = false;
            if (gamepad1.dpadUpWasReleased()) {
                kP += 0.1;
                pidChanged = true;
            } else if (gamepad1.dpadDownWasReleased()) {
                kP = Math.max(0.0, kP - 0.1);
                pidChanged = true;
            }

            // Only push updated PIDF coefficients to the motor hub when a value changes
            if (pidChanged) {
                shooter.setPIDFCoefficients(
                        DcMotor.RunMode.RUN_USING_ENCODER,
                        new PIDFCoefficients(kP, kI, kD, kF)
                );
            }

            // Recalculate target ticks per second every loop so RPM changes take effect
            double targetTicksPerSec = (targetRPM / 60.0) * TICKS_PER_REV;

            // 1. SHOOTER CONTROL (Hold 'A' / 'Cross')
            if (gamepad1.a) {
                shooter.setVelocity(targetTicksPerSec);
            } else {
                shooter.setVelocity(0.0);
            }

            double currentMotorRPM = (shooter.getVelocity() / TICKS_PER_REV) * 60.0;

            // 2. TURRET CONTROL (Proportional Triggers)
            double triggerInput = gamepad1.right_trigger - gamepad1.left_trigger;
            if (Math.abs(triggerInput) < 0.05) {
                triggerInput = 0.0;
            }

            double servoDegPerSec = (triggerInput * MAX_TURRET_SPEED_DEG_PER_SEC) * TURRET_GEAR_RATIO;
            double posDelta = (servoDegPerSec / SERVO_MAX_DEGREES) * dt;

            targetServoPos = Range.clip(targetServoPos + posDelta, 0.0, 1.0);
            turret.setPosition(targetServoPos);

            // Press 'B' / 'Circle' to re-center turret to 0 degrees
            if (gamepad1.b) {
                targetServoPos = 0.5;
            }

            // 3. TURRET HEADING (-120 deg to +120 deg)
            double turretHeading = (targetServoPos - 0.5) * TURRET_MAX_SWEEP;

            // 4. TELEMETRY
            telemetry.addData("Shooter Active", gamepad1.a ? "YES" : "NO");
            telemetry.addData("Target Motor RPM", "%.0f RPM", targetRPM);
            telemetry.addData("Actual Motor RPM", "%.1f RPM", currentMotorRPM);
            telemetry.addData("Shooter kP", "%.2f", kP);
            telemetry.addLine("-------------------------");
            telemetry.addData("Turret Heading", "%.1f deg", turretHeading);
            telemetry.addData("Servo Position (0-1)", "%.3f", targetServoPos);
            telemetry.update();
        }
    }
}
