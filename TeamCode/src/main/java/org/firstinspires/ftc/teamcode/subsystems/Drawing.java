package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.bylazar.field.Style;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.Path;

public class Drawing {
    public static final double ROBOT_RADIUS = 9; // woah
    private static final FieldManager panelsField = PanelsField.INSTANCE.getField();

    private static final Style robotLook = new Style(
            "", "#3F51B5", 0.75
    );
    private static final Style historyLook = new Style(
            "", "#4CAF50", 0.75
    );

    /**
     * This prepares Panels Field for using Pedro Offsets
     */
    public static void init() {
        panelsField.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());
    }

    /**
     * This draws everything that will be used in the Follower's telemetryDebug() method. This takes
     * a Follower as an input, so an instance of the DashbaordDrawingHandler class is not needed.
     *
     * @param follower Pedro Follower instance.
     */
    public static void drawDebug(Follower follower) {
        if (follower.currentPath() != null) {
            drawPath(follower.currentPath(), robotLook);
            Pose closestPoint = follower.closestPose();
            drawRobot(new Pose(closestPoint.x(), closestPoint.x(), follower.currentPath().heading(follower.closestT())), robotLook);
        }
        //drawPoseHistory(follower.(), historyLook);
        drawRobot(follower.pose(), historyLook);

        sendPacket();
    }
    public static double[][] getPanelsDrawingPoints(Path path) {
        double[][] panelsDrawingPoints = new double[2][101];
        for (int i = 0; i <= 100; i++) {
            Pose currentPoint = path.get(i/(double) (100));
            panelsDrawingPoints[0][i] = currentPoint.x();
            panelsDrawingPoints[1][i] = currentPoint.x();
        }

        return panelsDrawingPoints;
    }

    /**
     * This draws a robot at a specified Pose with a specified
     * look. The heading is represented as a line.
     *
     * @param pose  the Pose to draw the robot at
     * @param style the parameters used to draw the robot with
     */
    public static void drawRobot(Pose pose, Style style) {
        if (pose == null || Double.isNaN(pose.x()) || Double.isNaN(pose.y()) || Double.isNaN(pose.heading())) {
            return;
        }

        panelsField.setStyle(style);
        panelsField.moveCursor(pose.x(), pose.y());
        panelsField.circle(ROBOT_RADIUS);

        Vector2D v = pose.toVector2D().times(ROBOT_RADIUS);
        double x1 = pose.x() + v.x() / 2, y1 = pose.y() + v.y() / 2;
        double x2 = pose.x() + v.x(), y2 = pose.y() + v.y();


        panelsField.setStyle(style);
        panelsField.moveCursor(x1, y1);
        panelsField.line(x2, y2);
    }

    /**
     * This draws a robot at a specified Pose. The heading is represented as a line.
     *
     * @param pose the Pose to draw the robot at
     */
    public static void drawRobot(Pose pose) {
        drawRobot(pose, robotLook);
    }

    /**
     * This draws a Path with a specified look.
     *
     * @param path  the Path to draw
     * @param style the parameters used to draw the Path with
     */
    public static void drawPath(Path path, Style style) {
        double[][] points = getPanelsDrawingPoints(path);

        for (int i = 0; i < points[0].length; i++) {
            for (int j = 0; j < points.length; j++) {
                if (Double.isNaN(points[j][i])) {
                    points[j][i] = 0;
                }
            }
        }

        panelsField.setStyle(style);
        panelsField.moveCursor(points[0][0], points[0][1]);
        panelsField.line(points[1][0], points[1][1]);
    }

    /**
     * This draws all the Paths in a PathChain with a
     * specified look.
     *
     * @param path the PathChain to draw
     * @param style     the parameters used to draw the PathChain with
     */
//    public static void drawPath(Path path, Style style) {
//        for (int i = 0; i < path.size(); i++) {
//            drawPath(path.getPath(i), style);
//        }
//    }

    /**
     * This draws the pose history of the robot.
     *
     * @param poseTracker the PoseHistory to get the pose history from
     * @param style       the parameters used to draw the pose history with
     */
//    public static void drawPoseHistory(PoseHistory poseTracker, Style style) {
//        panelsField.setStyle(style);
//
//        int size = poseTracker.getXPositionsArray().length;
//        for (int i = 0; i < size - 1; i++) {
//
//            panelsField.moveCursor(poseTracker.getXPositionsArray()[i], poseTracker.getYPositionsArray()[i]);
//            panelsField.line(poseTracker.getXPositionsArray()[i + 1], poseTracker.getYPositionsArray()[i + 1]);
//        }
//    }

    /**
     * This draws the pose history of the robot.
     *
     * @param poseTracker the PoseHistory to get the pose history from
     */
//    public static void drawPoseHistory(PoseHistory poseTracker) {
//        drawPoseHistory(poseTracker, historyLook);
//    }

    /**
     * This tries to send the current packet to FTControl Panels.
     */
    public static void sendPacket() {
        panelsField.update();
    }
}
