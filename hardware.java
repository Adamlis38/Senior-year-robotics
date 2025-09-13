package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.openftc.easyopencv.OpenCvCamera;
import org.openftc.easyopencv.OpenCvCameraFactory;



public class HardwarePandara {

    public DcMotor rightFront;
    public DcMotor rightBack;
    public DcMotor leftFront;
    public DcMotor leftBack;

    public DcMotor lift;
    public Servo claw;
    public Servo clawArm;
    public Servo stabilizer;

    public DcMotor encoderWheel;


    public WebcamName webcam;
    public OpenCvCamera camera;

    public HardwarePandara(){

    }


    public void init(HardwareMap hardwareMap){

        rightFront = hardwareMap.dcMotor.get("rightFront");
        leftFront = hardwareMap.dcMotor.get("leftFront");
        rightBack = hardwareMap.dcMotor.get("rightBack");
        leftBack = hardwareMap.dcMotor.get("leftBack");






        rightFront.setPower(0);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftFront.setPower(0);
        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setPower(0);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setPower(0);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);


        encoderWheel = hardwareMap.dcMotor.get("encoder");

        lift = hardwareMap.dcMotor.get("lift");

        lift.setPower(0);
        lift.setDirection(DcMotor.Direction.REVERSE);
        lift.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);


        claw = hardwareMap.servo.get("claw");
        clawArm = hardwareMap.servo.get("clawArm");
        stabilizer = hardwareMap.servo.get("stabilizer");

    }
