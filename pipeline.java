package org.firstinspires.ftc.teamcode;

import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.Point;
import org.opencv.core.Rect;
import org.opencv.core.Scalar;
import org.opencv.imgproc.Imgproc;
import org.openftc.easyopencv.OpenCvPipeline;

public class SamplePipeline extends OpenCvPipeline {

    int parkingPos = 0;
    double blueVal;
    double yellowVal;
    double redVal;

    public SamplePipeline(){     //Constructor

    }



    @Override
    public Mat processFrame(Mat input) {

        Mat mat = new Mat();
        Mat redmat = new Mat();
        Mat bluemat = new Mat();
        Mat yellowmat = new Mat();


        Rect oneRect = new Rect(
                new Point(850,430),
                new Point(1210,680)
        );




        Imgproc.cvtColor(input, mat, Imgproc.COLOR_RGB2HSV);




        Scalar lowBlueHSV = new Scalar(112,100,100); // May need to do range between 205 and 225
        Scalar highBlueHSV = new Scalar(125,255,255);
//        Scalar lowRedHSV = new Scalar(40,123.16,118.24);
//        Scalar highRedHSV = new Scalar(10,255,255);
        Scalar lowRedHSV = new Scalar(1,100,100);
        Scalar highRedHSV = new Scalar(14,255,255);
        Scalar lowYellowHSV = new Scalar(24, 100, 100);
        Scalar highYellowHSV = new Scalar(37, 255, 255);

        Core.inRange(mat, lowBlueHSV, highBlueHSV, bluemat);

        Core.inRange(mat, lowRedHSV, highRedHSV, redmat);

        Core.inRange(mat, lowYellowHSV, highYellowHSV, yellowmat);


        bluemat = bluemat.submat(oneRect);
        redmat = redmat.submat(oneRect);
        yellowmat = yellowmat.submat(oneRect);




        blueVal = Core.sumElems(bluemat).val[0];
        redVal = Core.sumElems(redmat).val[0] ;
        yellowVal = Core.sumElems(yellowmat).val[0] ;


        if(blueVal > redVal && blueVal > yellowVal){
            parkingPos = 1;
        }
        else if(redVal > blueVal && redVal > yellowVal){
            parkingPos = 2;
        }
        else if(yellowVal > blueVal && yellowVal > redVal){
            parkingPos = 3;

        }else{
            parkingPos = 66; //Error 66, no Parking found

        }
        mat.release();
        return input;
    }




}