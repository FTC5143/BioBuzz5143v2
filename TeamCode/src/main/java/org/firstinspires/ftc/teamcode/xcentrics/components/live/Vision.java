package org.firstinspires.ftc.teamcode.xcentrics.components.live;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.xcentrics.components.Component;
import org.firstinspires.ftc.teamcode.xcentrics.robots.LiveRobot;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayDeque;
import java.util.List;

/** HIVE tip state from AprilTag clusters (SDK 12+), using one webcam. */
public class Vision extends Component {

    // ================= TODO: CAMERA =================
    public static String HIVE_CAMERA = "webcam";
    public static int WIDTH = 640, HEIGHT = 480;

    // ================= HIVE =================
    public static int VOTE_WINDOW = 10;
    public static int VOTES_REQUIRED = 7;
    public static long HIVE_STALE_MS = 750;

    public enum HiveTipState { UNKNOWN, AUDIENCE_UP, SCORING_UP }

    // No initializers on anything registerHardware assigns.
    private VisionPortal portal;
    private AprilTagProcessor tags;

    private final ArrayDeque<HiveTipState> votes = new ArrayDeque<>();
    private HiveTipState hiveState = HiveTipState.UNKNOWN;
    private long lastHiveSeenMs;

    public Vision(LiveRobot robot) {
        super(robot);
        name = "Vision";
    }

    // ---------- lifecycle ----------
    @Override
    public void registerHardware(HardwareMap hwmap) {
        tags = new AprilTagProcessor.Builder().build(); // current-season library
        WebcamName webcam = hwmap.tryGet(WebcamName.class, HIVE_CAMERA);
        if (webcam == null) {
            robot.addWarning("Vision: missing webcam " + HIVE_CAMERA);
            return;
        }
        portal = new VisionPortal.Builder()
                .setCamera(webcam)
                .setCameraResolution(new Size(WIDTH, HEIGHT))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .enableLiveView(false)
                .addProcessor(tags)
                .build();
    }

    @Override
    public void startup() {
        super.startup();
        votes.clear();
        hiveState = HiveTipState.UNKNOWN;
    }

    @Override
    public void shutdown() {
        super.shutdown();
        if (portal != null) portal.close();
        portal = null;
    }

    @Override
    public void update(LinearOpMode opmode) {
        super.update(opmode);
        if (status != STATUS_ONLINE || portal == null) return;
        updateHive(System.currentTimeMillis());
    }

    // ---------- hive ----------
    private void updateHive(long now) {
        List<AprilTagDetection> detections = tags.getFreshDetections(); // null = no new frame
        if (detections != null) {
            HiveTipState seen = classifyHive(detections);
            if (seen != HiveTipState.UNKNOWN) lastHiveSeenMs = now;
            votes.addLast(seen);
            while (votes.size() > VOTE_WINDOW) votes.removeFirst();

            for (HiveTipState candidate : new HiveTipState[]{
                    HiveTipState.AUDIENCE_UP, HiveTipState.SCORING_UP}) {
                int n = 0;
                for (HiveTipState v : votes) if (v == candidate) n++;
                if (n >= VOTES_REQUIRED) hiveState = candidate;
            }
        }
        if (now - lastHiveSeenMs > HIVE_STALE_MS) {
            votes.clear();
            hiveState = HiveTipState.UNKNOWN;
        }
    }

    /**
     * THE HEURISTIC. A cell that can be scored in shows its cluster roughly right side up
     * (|roll| < 90) to a camera facing the launch direction. Only our alliance counts.
     */
    private HiveTipState classifyHive(List<AprilTagDetection> detections) {
        String alliance = robot.isRed() ? "R" : "B";
        boolean audience = false, scoring = false;
        for (AprilTagDetection d : detections) {
            if (!(d instanceof AprilTagClusterDetection) || d.ftcPose == null) continue;
            String n = ((AprilTagClusterDetection) d).metadata.name.toUpperCase();
            if (!n.startsWith(alliance) || Math.abs(d.ftcPose.roll) >= 90) continue;
            if (n.contains("AUDIENCE")) audience = true;
            if (n.contains("SCORING")) scoring = true;
        }
        if (audience == scoring) return HiveTipState.UNKNOWN; // neither, or ambiguous
        return audience ? HiveTipState.AUDIENCE_UP : HiveTipState.SCORING_UP;
    }

    // ---------- public API ----------
    public HiveTipState getHiveTipState() { return hiveState; }

    @Override
    public void updateTelemetry(Telemetry telemetry) {
        super.updateTelemetry(telemetry);
        addData("Camera", portal == null ? "none" : portal.getCameraState());
        addData("Hive", hiveState);
    }
}