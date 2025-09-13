package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.bosch.BNO055IMU;
import com.qualcomm.hardware.bosch.JustLoggingAccelerationIntegrator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Func;
import org.firstinspires.ftc.robotcore.external.Telemetry;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamSource;
import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.Point;
import org.opencv.core.Rect;
import org.opencv.core.Scalar;
import org.opencv.imgproc.Imgproc;
import org.openftc.easyopencv.OpenCvCamera;
import org.openftc.easyopencv.OpenCvCameraFactory;
import org.openftc.easyopencv.OpenCvCameraRotation;
import org.openftc.easyopencv.OpenCvPipeline;




@Autonomous
public class AutoPandara extends LinearOpMode {

    OpenCvCamera webcam;
    FtcDashboard dashboard = FtcDashboard.getInstance();

    HardwarePandara robot = new HardwarePandara();
    SamplePipeline pipeline = new SamplePipeline();

    int parkingPos;

    @Override
    public void runOpMode() {

        robot.init(hardwareMap);
        VisionInit();

        robot.rightBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        robot.rightFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        robot.leftBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        robot.leftFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        robot.lift.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        robot.stabilizer.setPosition(0.777);
        robot.clawArm.setPosition(0.049);
        robot.claw.setPosition(0.300);
        robot.lift.setPower(0.3);
        robot.lift.setTargetPosition(200);
        robot.lift.setMode(DcMotor.RunMode.RUN_TO_POSITION);




        waitForStart();
        while (opModeIsActive()) {


            //Basic Parking - Goes Forward One Tile
            /*robot.rightBack.setPower(0.4);
            robot.rightFront.setPower(0.4);
            robot.leftBack.setPower(0.4);
            robot.leftFront.setPower(0.4);
            /*robot.rightBack.setTargetPosition(6000);
            robot.rightFront.setTargetPosition(6000);
            robot.leftBack.setTargetPosition(6000);
            robot.leftFront.setTargetPosition(6000);*/
            sleep(1300);


            //

            robot.rightBack.setPower(0);
            robot.rightFront.setPower(0);
            robot.leftBack.setPower(0);
            robot.leftFront.setPower(0);


            parkingPos = pipeline.parkingPos;
            if(parkingPos == 1 || parkingPos == 2 || parkingPos == 3){
                webcam.closeCameraDevice();
            }
            telemetry.addData("parking Position", pipeline.parkingPos);
            telemetry.addData("yellow values", pipeline.yellowVal);
            telemetry.addData("blue values", pipeline.blueVal);
            telemetry.addData("red values", pipeline.redVal);
            telemetry.update();



            while(parkingPos == 1 || parkingPos == 2 || parkingPos == 3){


                if(parkingPos == 1){

                    DriveStraight(16, 1, 0.6);
                    ArmLift(2635, 0.7);
                    turnRobot(113, 1, 0.4);
                    DriveStraight(2.35, 1, 0.1);
                    robot.claw.setPosition(0.870);
                    DriveStraight(3.2,-1,0.23);
                    ArmLift(300,0.5);
                    turnRobot(66,1,0.4);
                    DriveStraight(6.5,1,0.5);

                    robot.leftFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    robot.leftBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    robot.rightFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    robot.rightBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

                    //Strafe Left to Position 1
                    setWheelPower(0.5,-0.5,-0.5,0.5);
                    sleep(1300);
                    setWheelPower(0,0,0,0);

                    robot.leftFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                    robot.leftBack.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                    robot.rightFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                    robot.rightBack.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

                    DriveStraight(2, -1, 0.3);




                }
                else if(parkingPos == 2){

                    //Place Cone and Go to Position 2
                    DriveStraight(16, 1, 0.6);
                    ArmLift(2635, 0.7);
                    turnRobot(113, 1, 0.4);
                    DriveStraight(2.35, 1, 0.1);
                    robot.claw.setPosition(0.870);
                    DriveStraight(3.2,-1,0.23);
                    ArmLift(300,0.5);
                    turnRobot(66,1,0.4);
                    DriveStraight(6,1,0.5);





                } else if(parkingPos == 3){
                    DriveStraight(16, 1, 0.6);
                    ArmLift(2635, 0.7);
                    turnRobot(113, 1, 0.4);
                    DriveStraight(2.35, 1, 0.1);
                    robot.claw.setPosition(0.870);
                    DriveStraight(3.2,-1,0.23);
                    ArmLift(300,0.5);
                    turnRobot(60,1,0.4);
                    DriveStraight(6.5,1,0.5);
                    robot.claw.setPosition(0.300);


                    robot.leftFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    robot.leftBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    robot.rightFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    robot.rightBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

                    //Strafe Right to Position 3
                    setWheelPower(-0.5,0.5,0.5,-0.5);
                    sleep(1300);
                    setWheelPower(0,0,0,0);


                    robot.leftFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                    robot.leftBack.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                    robot.rightFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                    robot.rightBack.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

                    DriveStraight(2, -1, 0.3);





                } else{

                    break;
                }


                ArmLift(0,0.5);
                break;


            }



            setWheelPower(0,0,0,0);
            telemetry.addData("out of loop", parkingPos);
            telemetry.update();



            break;
        }
    }




    public void VisionInit() {

        webcam = OpenCvCameraFactory.getInstance().createWebcam(hardwareMap.get(WebcamName.class, "Webcam"));
        pipeline = new SamplePipeline();
        webcam.setPipeline(pipeline);
        webcam.openCameraDevice();
        webcam.openCameraDeviceAsync(new OpenCvCamera.AsyncCameraOpenListener() {
            @Override
            public void onOpened() {
                webcam.startStreaming(1280, 720, OpenCvCameraRotation.UPRIGHT);
                CameraStreamSource cameraStreamSource = webcam;
                webcam.openCameraDevice();
                FtcDashboard.getInstance().startCameraStream(cameraStreamSource, 60);
            }

            @Override
            public void onError(int errorCode) {
                telemetry.addData("Camera Broken", "");
            }
        });


    }






    public void ArmLift(int encoderPos, double liftPower){
        int currentPos = robot.lift.getCurrentPosition();
        while(!(robot.lift.getCurrentPosition() == encoderPos) ) {
            robot.lift.setPower(liftPower);
            robot.lift.setTargetPosition(encoderPos);
            robot.lift.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        }



    }






    public void DriveStraight(double distanceInches, int direction, double wheelPower){
        //This is a method that drives the robot forward x amount of inches
        //The direction value must either be 1 for forward or -1 for backward
        //Wheel Power must be given for how fast the robot must go
        //500/9 represents the number of ticks for one full motor turn and the circumference of the mechanum wheel

        robot.leftFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        robot.leftBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        robot.rightFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        robot.rightBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);



        int encoderPos = ((int) (distanceInches * (1000/9)));
        int encoderTargetPos = 0;

        if(direction == 1){
            encoderTargetPos = robot.leftFront.getCurrentPosition() + encoderPos;
        }else{
            encoderTargetPos = robot.leftFront.getCurrentPosition() - encoderPos;

        }
        setWheelPower(wheelPower,wheelPower,wheelPower,wheelPower);

        while(!(robot.leftFront.getCurrentPosition() == encoderTargetPos)) {
            robot.leftFront.setTargetPosition(encoderTargetPos);
            robot.leftBack.setTargetPosition(encoderTargetPos);
            robot.rightFront.setTargetPosition(encoderTargetPos);
            robot.rightBack.setTargetPosition(encoderTargetPos);
            robot.leftFront.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            robot.leftBack.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            robot.rightFront.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            robot.rightBack.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        }





    }



    public void turnRobot(int degrees, int direction, double wheelPower){
        //takes in degrees and direction, 1 for right turn and -1 for left turn
        int encoderPos = degrees * (600/90); // Amount representing how much motors need to turn
        int encoderCurrentPos = robot.leftFront.getCurrentPosition();


        if(direction == 1){
            while(!(robot.leftFront.getCurrentPosition() >= (encoderCurrentPos + encoderPos))){

                //robot turns right
                setWheelPower(wheelPower, wheelPower, -wheelPower, -wheelPower);
                robot.leftFront.setTargetPosition(robot.leftFront.getCurrentPosition() + encoderPos);
                robot.leftBack.setTargetPosition(robot.leftBack.getCurrentPosition() + encoderPos);
                robot.rightFront.setTargetPosition(robot.rightFront.getCurrentPosition() - encoderPos);
                robot.rightBack.setTargetPosition(robot.rightBack.getCurrentPosition() - encoderPos);
                robot.leftFront.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                robot.leftBack.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                robot.rightFront.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                robot.rightBack.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            }

        }else{ // robot turns left
            while(!(robot.leftFront.getCurrentPosition() == (robot.leftFront.getCurrentPosition() - encoderPos))){
                setWheelPower(-wheelPower, -wheelPower, wheelPower, wheelPower);
                robot.leftFront.setTargetPosition(robot.leftFront.getCurrentPosition() - encoderPos);
                robot.leftBack.setTargetPosition(robot.leftBack.getCurrentPosition() - encoderPos);
                robot.rightFront.setTargetPosition(robot.rightFront.getCurrentPosition() + encoderPos);
                robot.rightBack.setTargetPosition(robot.rightBack.getCurrentPosition() + encoderPos);
                robot.leftFront.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                robot.leftBack.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                robot.rightFront.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                robot.rightBack.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            }


        }

    }



    public void setWheelPower(double leftFrontPower, double leftBackPower, double rightFrontPower, double rightBackPower){
        //This method inputs numbers from -1 - 1 for motor power for drivetrain wheels

        robot.leftFront.setPower(leftFrontPower);
        robot.leftBack.setPower(leftBackPower);
        robot.rightFront.setPower(rightFrontPower);
        robot.rightBack.setPower(rightBackPower);



    }


}
