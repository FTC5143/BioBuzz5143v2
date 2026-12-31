package org.firstinspires.ftc.teamcode.xcentrics.components.live;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.xcentrics.components.Component;
import org.firstinspires.ftc.teamcode.xcentrics.robots.LiveRobot;
import org.firstinspires.ftc.teamcode.xcentrics.util.qus.DcMotorQUS;

public class Intake extends Component {
    private DcMotorQUS inF, inB;
    public static double FRONT_POWER = 0, BACK_POWER = 0;


    public Intake(LiveRobot robot) {
        super(robot);
    }

    public static double getFrontPower() {
        return FRONT_POWER;
    }

    public static void setFrontPower(double frontPower) {
        FRONT_POWER = frontPower;
    }

    public static double getBackPower() {
        return BACK_POWER;
    }
    public static void setBackPower(double backPower) {
        BACK_POWER = backPower;
    }

    @Override
    public void registerHardware(HardwareMap hwmap) {
        inF = new DcMotorQUS(hwmap.get(DcMotorEx.class,"inF"));
        inB = new DcMotorQUS(hwmap.get(DcMotorEx.class,"inB"));
        super.registerHardware(hwmap);
    }

    @Override
    public void update(LinearOpMode opmode) {
        inF.queue_power(FRONT_POWER);
        inB.queue_power(BACK_POWER);
        update();
        super.update(opmode);
    }

    @Override
    public void shutdown() {
        inF.queue_power(0);
        inB.queue_power(0);
        update();
        super.shutdown();
    }
    private void update(){
        inF.update();
        inB.update();
    }
}

