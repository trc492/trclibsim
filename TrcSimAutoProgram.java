/*
 * Copyright (c) 2026 Titan Robotics Club (http://www.titanrobotics.com)
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

package trclibsim;

import org.wpilib.driverstation.Alliance;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.simulation.SimulatorJNI;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.RobotController;

import java.io.OutputStream;
import java.io.PrintStream;
import java.util.function.Function;
import java.util.function.Supplier;

import trclib.drivebase.TrcDriveBase;
import trclib.pathdrive.TrcPurePursuitDrive;
import trclib.robotcore.TrcRobot;
import trclib.simulation.TrcSimulator;

/**
 * This class runs the autonomous of the simulated robot faster than real time, without the simulator window. The main
 * program of the season's code calls start. System properties select what it does. "gradlew run" sets them from the
 * options with the same names (see build.gradle):
 * - -PsimAuto=fast: runs it once and prints where the robot was.
 * - -PsimAuto=search: runs it with different timings, to find out if it depends on perfect timing.
 * - -PsimAuto=tune: tunes the pure pursuit drive (see TrcSimAutoTuner).
 * - -PsimRuns=number: the number of runs of search and tune.
 * - -PsimAlliance=Red or Blue: the alliance, instead of the one of the dashboard.
 */
public final class TrcSimAutoProgram
{
    private static final long NANOS_PER_SECOND = 1_000_000_000L;
    private static final double MAX_FIRST_CHANGE = 3.0;             // in inches

    /**
     * This class contains what the program has to know about the robot.
     */
    public static class Params
    {
        private static final double DEF_AUTO_TIME = 20.0;           // in seconds

        TrcDriveBase driveBase = null;
        TrcPurePursuitDrive purePursuitDrive = null;
        TrcDriveBase.BaseParams baseParams = null;
        double followingDistance = 0.0;
        Alliance alliance = null;
        double autoTime = DEF_AUTO_TIME;

        /**
         * This method sets the drive base.
         *
         * @param driveBase specifies the drive base.
         * @return this object for chaining.
         */
        public Params setDriveBase(TrcDriveBase driveBase)
        {
            this.driveBase = driveBase;
            return this;
        }   //setDriveBase

        /**
         * This method sets the pure pursuit drive with its present settings. Without it, the results have nothing
         * about paths, and tune doesn't work.
         *
         * @param purePursuitDrive specifies the pure pursuit drive, null if the robot has none.
         * @param baseParams specifies the drive base parameters, which contain its PID coefficients.
         * @param followingDistance specifies its following distance in inches.
         * @return this object for chaining.
         */
        public Params setPurePursuitDrive(
            TrcPurePursuitDrive purePursuitDrive, TrcDriveBase.BaseParams baseParams, double followingDistance)
        {
            this.purePursuitDrive = purePursuitDrive;
            this.baseParams = baseParams;
            this.followingDistance = followingDistance;
            return this;
        }   //setPurePursuitDrive

        /**
         * This method sets the alliance that the autonomous choices have.
         *
         * @param alliance specifies the alliance.
         * @return this object for chaining.
         */
        public Params setAlliance(Alliance alliance)
        {
            this.alliance = alliance;
            return this;
        }   //setAlliance

        /**
         * This method sets how long the autonomous is.
         *
         * @param autoTime specifies the time in seconds, 20 by default.
         * @return this object for chaining.
         */
        public Params setAutoTime(double autoTime)
        {
            this.autoTime = autoTime;
            return this;
        }   //setAutoTime
    }   //class Params

    // The robot code prints too much for many runs, so they print here and the robot code doesn't.
    static final PrintStream out = System.out;

    /**
     * Constructor: Creates an instance of the object. It is private because this class only has static methods.
     */
    private TrcSimAutoProgram()
    {
    }   //TrcSimAutoProgram

    /**
     * This method runs the program. It doesn't return: the program ends when all runs are done.
     *
     * @param createRobot specifies the method that creates the robot. The clock is stopped before it is called, so
     *        code that depends on the time belongs there and not before the call to start.
     * @param fetchParams specifies the method that is called once when the robot is complete. It reads the autonomous
     *        choices, changes their alliance to the given one if that is not null, and returns what the program has to
     *        know about the robot.
     */
    public static void start(Supplier<? extends TrcRobot> createRobot, Function<Alliance, Params> fetchParams)
    {
        if (!"fast".equals(System.getProperty("simAuto")))
        {
            // Many runs: the robot code prints and logs nothing.
            System.setOut(new PrintStream(OutputStream.nullOutputStream()));
            TrcSimulator.setLogsEnabled(false);
        }
        // Every run is the same only if nothing runs before the clock stops, and if the clock starts at a whole second.
        // It starts at how long the computer is on, and the rounding of the fraction can change when a loop sees that a
        // waypoint is reached.
        HAL.initialize();
        SimHooks.pauseTiming();
        SimulatorJNI.stepTiming(NANOS_PER_SECOND - RobotController.getMonotonicTime()%NANOS_PER_SECOND);
        // WPILib exits with 0 if the robot code crashes. runAutos ends the program without running this.
        Runtime.getRuntime().addShutdownHook(new Thread(() -> Runtime.getRuntime().halt(1)));
        Thread thread = new Thread(() -> runAutos(fetchParams), "SimAutos");
        thread.setDaemon(true);
        thread.start();
        RobotBase.startRobot(createRobot::get);
    }   //start

    /**
     * This method runs the autonomous as the options say, then ends the program.
     *
     * @param fetchParams specifies the method that returns what the program has to know about the robot.
     */
    private static void runAutos(Function<Alliance, Params> fetchParams)
    {
        int exitCode = 1;
        try
        {
            // The robot is complete when WPILib starts its loop.
            SimHooks.waitForProgramStart();
            String mode = System.getProperty("simAuto", "");
            String alliance = System.getProperty("simAlliance");
            int numRuns = Integer.getInteger("simRuns", mode.equals("tune")? 160: 10);
            Params params = fetchParams.apply(alliance != null? Alliance.valueOf(alliance.toUpperCase()): null);
            TrcSimAutoRunner runner = new TrcSimAutoRunner(params);
            long startTime = System.nanoTime();

            switch (mode)
            {
                case "fast" -> out.println("SimAuto: " + runner.run(null, true));
                case "search" -> search(runner, numRuns);
                case "tune" ->
                {
                    TrcSimAutoTuner tuner = new TrcSimAutoTuner(params, runner);
                    // The first autonomous after a restart goes slightly differently, so it doesn't count.
                    runner.run(null, false);
                    tuner.tune(numRuns);
                }
                default -> throw new IllegalArgumentException("simAuto must be fast, search or tune: " + mode);
            }
            out.printf("Sim took %.1f s.%n", (System.nanoTime() - startTime)/1e9);
            exitCode = 0;
        }
        catch (Throwable e)
        {
            e.printStackTrace();
        }
        out.flush();
        // The threads of the robot code wait in simulated time, which has stopped, so a normal exit would wait forever.
        Runtime.getRuntime().halt(exitCode);
    }   //runAutos

    /**
     * This method compares runs that have different timings with a run that has perfect timing.
     *
     * @param runner specifies the object that runs the autonomous.
     * @param numRuns specifies the number of runs.
     */
    private static void search(TrcSimAutoRunner runner, int numRuns)
    {
        // The first autonomous after a restart goes slightly differently from all others, so it doesn't count. If it
        // goes very differently, the autonomous changed a setting of the robot code that nothing changes back.
        TrcSimAutoRunner.Result first = runner.run(null, false), perfect = runner.run(null, true);
        double change = perfect.getMaxDistance(first), maxOff = 0.0, maxEnd = 0.0;

        out.println("SimSearch run 1: " + perfect);
        if (change > MAX_FIRST_CHANGE)
        {
            out.printf(
                "SimSearch WARNING: the first autonomous after a restart goes %.1f in off this path. The autonomous " +
                "leaves a setting changed.%n", change);
        }

        for (int run = 2; run <= numRuns; run++)
        {
            TrcSimAutoRunner.Result result = runner.run((long) run, false);
            double off = perfect.getMaxDistance(result), end = perfect.getEndDistance(result);
            maxOff = Math.max(maxOff, off);
            maxEnd = Math.max(maxEnd, end);
            out.printf(
                "SimSearch run %d: up to %.1f in off the path of run 1, ends %.1f in from it. %s%n",
                run, off, end, result);
        }
        out.printf(
            "SimSearch: up to %.1f in off the path of run 1, ends up to %.1f in from it.%n", maxOff, maxEnd);
    }   //search

}   //class TrcSimAutoProgram
