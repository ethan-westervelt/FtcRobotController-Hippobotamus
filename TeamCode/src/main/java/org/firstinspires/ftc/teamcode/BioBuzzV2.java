package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

@TeleOp(name="BIOBUZZ TeleOp V2", group="Competition")
public class BioBuzzV2 extends LinearOpMode {
    // Field: center origin, +X toward blue, +Y away from audience.
    // Heading 0 points +Y; positive heading is counterclockwise.
    static final double START_X=-36, START_Y=-58, START_HEADING_DEG=0;
    public static final class PoseHandoff {
        private static boolean valid;
        private static double x,y,h;
        private PoseHandoff() {}
        public static synchronized void save(double xIn,double yIn,double headingRadians) {
            if(!Double.isFinite(xIn)||!Double.isFinite(yIn)||!Double.isFinite(headingRadians))return;
            x=xIn;y=yIn;h=headingRadians;valid=true;
        }
        public static synchronized void clear(){valid=false;}
        public static synchronized double[] consume(){
            if(!valid)return null;
            valid=false;return new double[]{x,y,h};
        }
    }
    // Nominal HIVE aiming locations: schematic, calibrate on field.
    static final double RED_X=-12.75, BLUE_X=12.75;
    static final double AUDIENCE_Y=-17.5, FAR_Y=17.5;
    static final double SIDE_HYSTERESIS_IN=6;
    // Measured pod hardware. Signs and side pod offset require calibration.
    static final double ODO_DIAMETER_IN=32.0/25.4;
    static final double ODO_TICKS_PER_REV=2000.0;
    static final double IN_PER_TICK=Math.PI*ODO_DIAMETER_IN/ODO_TICKS_PER_REV;
    static final double POD_SEPARATION_IN=350.0/25.4;
    static final int ODO_L_SIGN=1,ODO_R_SIGN=1,ODO_S_SIGN=1;
    static final double SIDE_POD_FORWARD_OFFSET_IN=0;
    // Complementary heading: pod prediction + IMU innovation. Tune on robot.
    static final double HEADING_IMU_GAIN=0.05;
    static final double MAX_POD_IMU_DIFFERENCE_RAD=Math.toRadians(5);
    // Raised-cell-only vision. Remains disabled until map and tag orientation
    // are calibrated: matching a tag ID does NOT prove the cell is raised.
    static final boolean ENABLE_RAISED_HIVE_VISION=false;
    static final int LIMELIGHT_PIPELINE=0;
    static final double VISION_ALPHA=0.15,VISION_MAX_RESIDUAL_IN=12;
    static final long MAX_VISION_AGE_MS=150;
    // Calibrate Limelight botpose meters -> controller field inches.
    static final double LL_XX=1,LL_XY=0,LL_YX=0,LL_YY=1;
    static final double LL_ORIGIN_X_IN=0,LL_ORIGIN_Y_IN=0;
    // 1.5 servo degrees / turret degree, smaller driving gear.
    static final double SERVO_DEG_PER_TURRET_DEG=1.5;
    static final double SERVO_RANGE_DEG=360,SERVO_CENTER=0.5;
    static final int SERVO_SIGN=1;
    static final double TURRET_MIN=-120,TURRET_MAX=120,TURRET_RATE=60;
    static final double TURRET_RIGHT_OFFSET=0,TURRET_FORWARD_OFFSET=0;
    static final double TRIGGER_REST=0.20,TRIGGER_FIRE=0.65;
    static final double TRIGGER_PULSE_SEC=0.20,CONFIRM_WINDOW_SEC=3;
    static final double SHOT_ALPHA=0.25,MAX_SHOT_BIAS=15,MAX_SHOT_ERROR=20;
    static final double[] DISTANCE_EDGES={40,60,80};

    DcMotorEx fl,fr,bl,br,intakeL,intakeR,shooter,odoL,odoR,odoS;
    Servo trigger,turret;
    IMU imu; Limelight3A limelight;
    double rawX=START_X,rawY=START_Y,heading=Math.toRadians(START_HEADING_DEG);
    double correctionX,correctionY,prevImuYaw,imuFieldHeading;
    int prevL,prevR,prevS;
    long lastVisionTimestamp=Long.MIN_VALUE;
    int acceptedVision,rejectedVision;
    boolean redAlliance=true,audienceSide=true,shooterOn,firing;
    boolean prevA,prevUp,prevDown,prevY,prevFire,prevGood,prevReset;
    double shooterPower=0.8,turretAngle;
    final double[] shotBias=new double[4];
    final int[] shotCount=new int[4];
    boolean pendingShot;
    double shotGeometric,shotTurret,shotDistance;
    int shotBin;
    String poseSource="Fallback",shotStatus="None",visionStatus="Disabled",aimStatus="Manual";
    double lastHeadingDisagreementDeg;
    final ElapsedTime loopTimer=new ElapsedTime();
    final ElapsedTime fireTimer=new ElapsedTime();
    final ElapsedTime shotTimer=new ElapsedTime();

    @Override public void runOpMode(){
        initialize();
        telemetry.addLine("Calibrate pod signs, IMU orientation, turret travel and HIVE coordinates.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) {
            limelight.stop();
            return;
        }
        double[] autoPose=PoseHandoff.consume();
        if (autoPose!=null) {
            rawX=autoPose[0];
            rawY=autoPose[1];
            heading=autoPose[2];
            poseSource="AUTO handoff";
        } else {
            rawX=START_X;
            rawY=START_Y;
            heading=Math.toRadians(START_HEADING_DEG);
            poseSource="Fallback";
        }
        // Do not reset IMU yaw at TeleOp start; anchor its reading to handoff heading.
        prevImuYaw=imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        imuFieldHeading=heading;
        prevL=odoL.getCurrentPosition();
        prevR=odoR.getCurrentPosition();
        prevS=odoS.getCurrentPosition();
        updateHiveSide();
        loopTimer.reset();
        try{
            while (opModeIsActive()) {
                double dt=Math.min(0.1,Math.max(0,loopTimer.seconds()));loopTimer.reset();
                updateOdometryArc();updateHiveSide();updateVision();updateHiveSide();
                updateAlliance();updateDrive();updateIntake();updateShooter();
                updateTurret(dt);updateTrigger();updateLearning();showTelemetry();idle();
            }
        } finally {
            fl.setPower(0);fr.setPower(0);bl.setPower(0);br.setPower(0);
            intakeL.setPower(0);intakeR.setPower(0);shooter.setPower(0);
            trigger.setPosition(TRIGGER_REST);limelight.stop();
        }
    }
    void initialize() {
        fl=hardwareMap.get(DcMotorEx.class,"frontLeft")
        ;fr=hardwareMap.get(DcMotorEx.class,"frontRight");
        bl=hardwareMap.get(DcMotorEx.class,"backLeft");
        br=hardwareMap.get(DcMotorEx.class,"backRight");
        intakeL=hardwareMap.get(DcMotorEx.class,"intakeLeft");
        intakeR=hardwareMap.get(DcMotorEx.class,"intakeRight");
        shooter=hardwareMap.get(DcMotorEx.class,"shooter");
        odoL=hardwareMap.get(DcMotorEx.class,"odoLeft");
        odoR=hardwareMap.get(DcMotorEx.class,"odoRight");
        odoS=hardwareMap.get(DcMotorEx.class,"odoSide");
        trigger=hardwareMap.get(Servo.class,"trigger");
        turret=hardwareMap.get(Servo.class,"turret");
        imu=hardwareMap.get(IMU.class,"imu");
        limelight=hardwareMap.get(Limelight3A.class,"limelight");
        fl.setDirection(DcMotor.Direction.REVERSE);
        bl.setDirection(DcMotor.Direction.REVERSE);
        fr.setDirection(DcMotor.Direction.FORWARD);
        br.setDirection(DcMotor.Direction.FORWARD);
        intakeL.setDirection(DcMotor.Direction.FORWARD);
        intakeR.setDirection(DcMotor.Direction.REVERSE);
        shooter.setDirection(DcMotor.Direction.FORWARD);
        for (DcMotorEx m:new DcMotorEx[]{fl,fr,bl,br}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        intakeL.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeR.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // Do not reset encoders: odometry may share ports with other devices.
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
        trigger.setPosition(TRIGGER_REST);commandTurret(0);
        limelight.setPollRateHz(50);limelight.pipelineSwitch(LIMELIGHT_PIPELINE);limelight.start();
    }
    // Exact constant-twist SE(2) arc integration, with fused heading.
    void updateOdometryArc(){
        int l=odoL.getCurrentPosition(),r=odoR.getCurrentPosition(),s=odoS.getCurrentPosition();
        double dl=(l-prevL)*IN_PER_TICK*ODO_L_SIGN;
        double dr=(r-prevR)*IN_PER_TICK*ODO_R_SIGN;
        double ds=(s-prevS)*IN_PER_TICK*ODO_S_SIGN;
        prevL=l;prevR=r;prevS=s;
        double yaw=imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        double dImu=wrapRad(yaw-prevImuYaw);prevImuYaw=yaw;
        imuFieldHeading+=dImu;
        // For CCW-positive heading, the RIGHT pod moves farther than LEFT.
        double dPod=(dr-dl)/POD_SEPARATION_IN;
        lastHeadingDisagreementDeg=Math.toDegrees(wrapRad(dPod-dImu));
        double startHeading=heading;
        double predicted=heading+dPod;
        // If pod and IMU increments disagree sharply, trust IMU this update.
        if(Math.abs(wrapRad(dPod-dImu))>MAX_POD_IMU_DIFFERENCE_RAD){
            heading+=dImu;
        }else{
            heading=predicted+HEADING_IMU_GAIN*wrapRad(imuFieldHeading-predicted);
        }
        double dh=heading-startHeading;
        // Pod displacements are measured along body axes over the interval.
        // Correct the sideways pod's rotation-induced travel.
        double forward=(dl+dr)/2.0;
        double right=ds-SIDE_POD_FORWARD_OFFSET_IN*dh;
        double a,b;
        if(Math.abs(dh)<1e-4){
            double h2=dh*dh;
            a=1-h2/6+h2*h2/120;
            b=dh/2-dh*h2/24+dh*h2*h2/720;
        }else{
            a=Math.sin(dh)/dh;
            b=(1-Math.cos(dh))/dh;
        }
        double arcRight=a*right-b*forward;
        double arcForward=b*right+a*forward;
        rawX+=arcRight*Math.cos(startHeading)-arcForward*Math.sin(startHeading);
        rawY+=arcRight*Math.sin(startHeading)+arcForward*Math.cos(startHeading);
    }
    double robotX(){return rawX+correctionX;}
    double robotY(){return rawY+correctionY;}
    void updateHiveSide(){
        if(robotY()>SIDE_HYSTERESIS_IN)audienceSide=false;
        else if(robotY()<-SIDE_HYSTERESIS_IN)audienceSide=true;
    }
    void updateAlliance() {
        if (gamepad2.y&&!prevY) {
            redAlliance=!redAlliance;
            pendingShot=false;
        }
        prevY=gamepad2.y;
    }
    boolean expectedCellTag(int id){
        if(redAlliance)return audienceSide?(id>=34&&id<=37):(id>=30&&id<=33);
        return audienceSide?(id>=38&&id<=41):(id>=42&&id<=45);
    }
    void updateVision(){
        if(!ENABLE_RAISED_HIVE_VISION){visionStatus="Disabled: raised-cell map unverified";return;}
        LLResult result=limelight.getLatestResult();
        if(result==null||!result.isValid()||result.getStaleness()>MAX_VISION_AGE_MS){
            visionStatus="No fresh valid frame";return;
        }
        long ts=result.getControlHubTimeStampNanos();
        if(ts<=lastVisionTimestamp)return;
        lastVisionTimestamp=ts;
        boolean expected=false,other=false;
        for(LLResultTypes.FiducialResult tag:result.getFiducialResults()){
            if(expectedCellTag(tag.getFiducialId()))expected=true;else other=true;
        }
        // Gate by expected cell ID, but only valid after raised-state pose
        // has been independently calibrated/validated for that cluster.
        if(!expected||other){visionStatus="Rejected: wrong/mixed cluster";return;}
        if(result.getBotposeTagCount()<1){visionStatus="No pose tags";return;}
        Pose3D pose=result.getBotpose();if(pose==null)return;
        double xm=pose.getPosition().x,ym=pose.getPosition().y;
        double vx=39.37007874*(LL_XX*xm+LL_XY*ym)+LL_ORIGIN_X_IN;
        double vy=39.37007874*(LL_YX*xm+LL_YY*ym)+LL_ORIGIN_Y_IN;
        if(!Double.isFinite(vx)||!Double.isFinite(vy))return;
        double ex=vx-robotX(),ey=vy-robotY();
        if(Math.hypot(ex,ey)>VISION_MAX_RESIDUAL_IN){
            rejectedVision++;visionStatus="Rejected: pose jump";return;
        }
        correctionX+=VISION_ALPHA*ex;correctionY+=VISION_ALPHA*ey;
        acceptedVision++;visionStatus="Accepted";
    }
    void updateDrive(){
        double f=-gamepad1.left_stick_y,x=gamepad1.left_stick_x,t=gamepad1.right_stick_x;
        double right=x*Math.cos(heading)+f*Math.sin(heading);
        double forward=-x*Math.sin(heading)+f*Math.cos(heading);
        double a=forward+right+t,b=forward-right-t,c=forward-right+t,d=forward+right-t;
        double denom=Math.max(1,Math.max(Math.max(Math.abs(a),Math.abs(b)),Math.max(Math.abs(c),Math.abs(d))));
        double speed=gamepad1.left_bumper?0.35:1;
        fl.setPower(speed*a/denom);fr.setPower(speed*b/denom);
        bl.setPower(speed*c/denom);br.setPower(speed*d/denom);
    }
    void updateIntake(){double p=gamepad2.right_trigger-gamepad2.left_trigger;
        intakeL.setPower(p);intakeR.setPower(p);}
    void updateShooter(){
        if(gamepad2.a&&!prevA)shooterOn=!shooterOn;prevA=gamepad2.a;
        if(gamepad2.dpad_up&&!prevUp)shooterPower=clamp(shooterPower+0.05,0,1);
        if(gamepad2.dpad_down&&!prevDown)shooterPower=clamp(shooterPower-0.05,0,1);
        prevUp=gamepad2.dpad_up;prevDown=gamepad2.dpad_down;
        shooter.setPower(shooterOn?shooterPower:0);
    }
    double targetX(){return redAlliance?RED_X:BLUE_X;}
    double targetY(){return audienceSide?AUDIENCE_Y:FAR_Y;}
    double turretX(){return robotX()+TURRET_RIGHT_OFFSET*Math.cos(heading)-TURRET_FORWARD_OFFSET*Math.sin(heading);}
    double turretY(){return robotY()+TURRET_RIGHT_OFFSET*Math.sin(heading)+TURRET_FORWARD_OFFSET*Math.cos(heading);}
    double distance(){return Math.hypot(targetX()-turretX(),targetY()-turretY());}
    int bin(double d){for(int i=0;i<DISTANCE_EDGES.length;i++)if(d<DISTANCE_EDGES[i])return i;
        return DISTANCE_EDGES.length;}
    double geometricAim(){return wrapDeg(Math.toDegrees(
            Math.atan2(targetX()-turretX(),targetY()-turretY())+heading));}
    void updateTurret(double dt){
        if(gamepad2.x){
            double requested=geometricAim()+shotBias[bin(distance())];
            double limited=clamp(requested,TURRET_MIN,TURRET_MAX);
            commandTurret(limited);
            aimStatus=Math.abs(requested-limited)>0.1?"LIMITED":"Auto";
        }else if(gamepad2.b){commandTurret(0);aimStatus="Centered";}
        else{
            if(Math.abs(gamepad2.right_stick_x)>0.08)
                commandTurret(turretAngle+gamepad2.right_stick_x*TURRET_RATE*dt);
            aimStatus="Manual";
        }
    }
    void commandTurret(double angle){
        turretAngle=clamp(angle,TURRET_MIN,TURRET_MAX);
        double p=SERVO_CENTER+SERVO_SIGN*turretAngle*SERVO_DEG_PER_TURRET_DEG/SERVO_RANGE_DEG;
        turret.setPosition(clamp(p,0,1));
    }
    void updateTrigger(){
        boolean button=gamepad2.right_bumper;
        if(button&&!prevFire&&!firing&&shooterOn){
            firing=true;
            fireTimer.reset();
            trigger.setPosition(TRIGGER_FIRE);
            shotGeometric=geometricAim();
            shotTurret=turretAngle;
            shotDistance=distance();
            shotBin=bin(shotDistance);
            shotTimer.reset();
            pendingShot=true;
            shotStatus="Awaiting good-shot confirmation";
        }
        prevFire=button;
        if(firing&&fireTimer.seconds()>=TRIGGER_PULSE_SEC){trigger.setPosition(TRIGGER_REST);firing=false;}
        if(pendingShot&&shotTimer.seconds()>CONFIRM_WINDOW_SEC){pendingShot=false;shotStatus="Shot expired";}
    }
    void updateLearning(){
        if(gamepad2.back&&!prevReset){
            for(int i=0;i<4;i++){shotBias[i]=0;shotCount[i]=0;}
            pendingShot=false;shotStatus="Biases reset";
        }
        prevReset=gamepad2.back;
        if(gamepad2.left_bumper&&!prevGood){
            if(pendingShot){
                double error=wrapDeg(shotTurret-shotGeometric);
                if(Math.abs(error)<=MAX_SHOT_ERROR){
                    shotBias[shotBin]=clamp((1-SHOT_ALPHA)*shotBias[shotBin]+SHOT_ALPHA*error,
                            -MAX_SHOT_BIAS,MAX_SHOT_BIAS);
                    shotCount[shotBin]++;shotStatus="Learned bin "+shotBin;
                }else shotStatus="Rejected shot angle";
                pendingShot=false;
            }else shotStatus="No recent shot";
        }
        prevGood=gamepad2.left_bumper;
    }
    void showTelemetry(){
        int b=bin(distance());
        telemetry.addData("Pose source",poseSource);
        telemetry.addData("Alliance / HIVE side","%s / %s",redAlliance?"RED":"BLUE",audienceSide?"AUDIENCE":"FAR");
        telemetry.addData("Pose","X %.1f Y %.1f H %.1f",robotX(),robotY(),Math.toDegrees(heading));
        telemetry.addData("IMU/pod disagreement","%.2f deg/update",lastHeadingDisagreementDeg);
        telemetry.addData("Vision","%s accepted=%d rejected=%d",visionStatus,acceptedVision,rejectedVision);
        telemetry.addData("Distance/bin","%.1f in / %d",distance(),b);
        telemetry.addData("Aim","geometric %.1f bias %.2f turret %.1f",geometricAim(),shotBias[b],turretAngle);
        telemetry.addData("Turret",aimStatus);
        telemetry.addData("Shooter","%s %.2f",shooterOn?"ON":"OFF",shooterPower);
        telemetry.addData("Shot",shotStatus);
        for(int i=0;i<4;i++)telemetry.addData("Bias "+i,"%.2f deg (%d shots)",shotBias[i],shotCount[i]);
        telemetry.update();
    }
    static double clamp(double x,double lo,double hi){return Math.max(lo,Math.min(hi,x));}
    static double wrapRad(double a){return Math.atan2(Math.sin(a),Math.cos(a));}
    static double wrapDeg(double a){return Math.toDegrees(wrapRad(Math.toRadians(a)));}
}
