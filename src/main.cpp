#include "main.h"
#include "Eigen/Core" // IWYU pragma: export
#include "hololib/chassis.hpp"
#include "hololib/config.hpp"
#include "hololib/localization/ApriltagLocalization.hpp"
#include "hololib/localization/odometry.hpp"
#include "hololib/motions/motion_handler.hpp"
#include "hololib/motions/motions.hpp"
#include "hololib/util/GainScheduler.hpp"
#include "hololib/util/replay.hpp"
#include "lift.hpp"
#include "pros/ai_vision.hpp"
#include "pros/imu.hpp"

#include <cstdio>
#include <print>

// Motor ports (negative for reversing motor)
int frontLPort = -3;
int frontRPort = -2;
int backLPort = -4;
int backRPort = -5;

// IMU port
int imuPort = 10;

Eigen::Matrix3f cameraMatrix = (Eigen::Matrix3f() << 383.57019326565296f * 0.5f,
                                0.0f,
                                322.50382974986405f * 0.5f,
                                0.0f,
                                385.93627187500545f * 0.5f,
                                230.00229561364546f * 0.5f,
                                0.0f,
                                0.0f,
                                1.0f)
                                   .finished();

Eigen::Vector<float, 5> distCoeffs = (Eigen::Vector<float, 5>() << -0.047271311979687029f,
                                      0.19589273312693006f,
                                      -0.0052232338824990303f,
                                      0.00058677141664816013f,
                                      -0.14778998923627218f)
                                         .finished();

pros::Controller master(pros::E_CONTROLLER_MASTER);

// Initalize motors, IMU, odometry, and chassis
pros::Motor frontLeft = pros::Motor(frontLPort, pros::MotorGear::green);
pros::Motor frontRight = pros::Motor(frontRPort, pros::MotorGear::green);
pros::Motor backLeft = pros::Motor(backLPort, pros::MotorGear::green);
pros::Motor backRight = pros::Motor(backRPort, pros::MotorGear::green);
pros::Imu imu = pros::Imu(imuPort);
pros::Motor roller1 = pros::Motor(16, pros::MotorGear::green); // 5.5W roller motor
pros::Motor roller2 = pros::Motor(17, pros::MotorGear::green); // 5.5W roller motor
pros::Motor clawMotor = pros::Motor(19, pros::MotorGear::green);
pros::AIVision visionSensor = pros::AIVision(8);

// Initialize odometry configuration. This has to be constructed before chassis:
// EncoderEKFOdometry reads the motors and IMU in its constructor, and chassis
// binds a reference to it, so defining chassis first would capture an object
// that has not run its constructor yet.
hololib::ChassisConfig chassis_config = {
    .drivetrainWidth = 9.1, .drivetrainLength = 10.25, .wheelDiameter = 3.25, .gearRatio = 0.5};
hololib::EncoderEKFOdometry odom =
    hololib::EncoderEKFOdometry(frontLeft, frontRight, backLeft, backRight, imu, chassis_config);
const std::function<hololib::Pose(bool)> poseGetter = [](bool radians) { return odom.getPose(radians); };

hololib::Chassis chassis = hololib::Chassis(frontLeft, frontRight, backLeft, backRight, imu, odom);
hololib::GainScheduler xSched = hololib::GainScheduler();
hololib::GainScheduler ySched = hololib::GainScheduler();
hololib::GainScheduler thetaSched = hololib::GainScheduler();
hololib::ApriltagLocalization tagOdom =
    hololib::ApriltagLocalization(visionSensor, imu, poseGetter, cameraMatrix, distCoeffs);

// Initialize obstacle manager
hololib::ObstacleManager obstacles = hololib::ObstacleManager();

// Lift on ports 11 (reversed) and 12, red cartridges. Positive voltage = up.
Lift lift({-11, 12}, pros::MotorGears::red);

void initialize() {
    pros::lcd::initialize();

    // Calibrate the chassis
    chassis.calibrate();
    odom.startTask();
    tagOdom.startTask(100);

    // Lift starts resting; its zero is wherever it sits now
    lift.rest();

    // Set PID gains for chassis
    xSched.setGains({
        {36.0, {15, 0, 2.4}},
        {0.0,  {25, 0, 0.5}},
    });
    ySched.setGains({
        {36.0, {15, 0, 1.6}},
        {0.0,  {20, 0, 1.5}},
    });
    thetaSched.setGains({
        {90.0, {2.76411f, 0.0116046f, 0.0384008f}},
        {0,    {3, 0, 0.04}                      }
    });

    // Basically allows you to see the velocity of the chassis (in/s) (helpful
    // for making custom motions)
    odom.setVelocityCalculations(true);

    // LCD screen task to display chassis data
    pros::Task screen_task([&]() {
        while (true) {
            hololib::Pose pose = odom.getPose(false); // false means degrees, true means radians
            pros::lcd::print(0, "X: %.3f", pose.x);
            pros::lcd::print(1, "Y: %.3f", pose.y);
            pros::lcd::print(2, "Theta: %.3f", pose.theta);
            pros::lcd::print(3, "X Velocity: %.3f", pose.velocity.vx);
            pros::lcd::print(4, "Y Velocity: %.3f", pose.velocity.vy);
            pros::lcd::print(5, "Theta Velocity: %.3f", pose.velocity.w);
            pros::delay(50);
        }
    });
}

void disabled() {
    odom.setPose(0, 0, 0);
    lift.rest();
}

void competition_initialize() {}

/*
Run:
python tools/sim_auton.py
then open the file with the browser of your choice.
*/
void simulation() {}

void autonomous() {
    // Example autonomous routine
    odom.setPose(48, 10, 0);
    hololib::Pose p = tagOdom.getPoseFromTag(false);

    chassisAsync(hololib::moveToPoint(24, 24));
    chassisAsync(hololib::turnToPoint(12, 12));

    // Motion Chaining
    chassisAsync(hololib::moveToPoint(12, 12, {.minSpeed = 35, .earlyExitRange = 7, .timeout = 2000}));
    chassisAsync(hololib::moveToPose(0, 0, 180));

    // Relative Motions
    chassisAsync(hololib::moveRelative(20, 10));
    chassisAsync(hololib::strafeDistance(10));

    // Driver replay, motion cancelling and other features can be learned from the docs

    // Obstacle Avoidance Example
    obstacles.addObstacle(0, 0, 5); // initializes an obstacle at 0,0 with a radius of 5in

    obstacles.setAvoidanceParams(2.0f, 4.0f); // set the avoidance parameters
    obstacles.setPotentialFieldParams(1.0f, 100.0f,
                                      24.0f);                                // set the potential field parameters
    obstacles.setRobotDimensions(9.1f, 10.25f);                              // set the robot dimensions
    obstacles.setAvoidanceMode(hololib::ObstacleManager::AvoidanceMode::On); // set the avoidance mode
}

void opcontrol() {
    odom.setPose(0, 0, 0);

    // Claw state machine (starts doing nothing)
    enum class ClawState { IDLE, INTAKE, HOLD_IN, REVERSE, SCORE_REVERSE };
    ClawState clawState = ClawState::IDLE;
    bool r1Down = false;
    bool r1IsHold = false;
    bool r1Consumed = false; // R1 press was used to end scoring, not for the claw
    uint32_t r1PressTime = 0;

    // All speeds and deadzones are in robot_config.hpp
    using cfg::MOVE_DEADZONE, cfg::STRAFE_DEADZONE, cfg::TURN_DEADZONE, cfg::CLAW_HOLD_MS, cfg::pctToMv;

    // Drive curves (stick deadzones ignore small inputs, the rest of the range is rescaled)
    hololib::Chassis::DriveCurve movement_curve{
        .curve_multipler = 1.01, .deadzone = MOVE_DEADZONE, .minimum_output = 5};
    hololib::Chassis::DriveCurve rotation_curve{
        .curve_multipler = 1.028, .deadzone = TURN_DEADZONE, .minimum_output = 5};

    // hololib::DriverReplay::logReplayData(master, 100, poseGetter); // allows logging for driver replay

    while (true) {
        // Receive inputs from controller
        int forward = master.get_analog(ANALOG_LEFT_Y);
        float sideways = master.get_analog(ANALOG_LEFT_X);

        // Strafe deadzone: ignore small sideways input, then remap so the output
        // starts right at the drive curve's deadzone edge (smooth ramp, no jump)
        if (std::abs(sideways) < STRAFE_DEADZONE) {
            sideways = 0.0f;
        } else {
            float sign = sideways > 0 ? 1.0f : -1.0f;
            sideways = sign * (MOVE_DEADZONE + (std::abs(sideways) - STRAFE_DEADZONE) * (127.0f - MOVE_DEADZONE) /
                                                   (127.0f - STRAFE_DEADZONE));
        }
        int rotation = master.get_analog(ANALOG_RIGHT_X);

        // Lift
        //   L1 held: raise, hold position on release
        //   L2:      scoring, slowly lower until R1 is pressed
        //   R2:      cancel and home back to zero
        bool l1 = master.get_digital(DIGITAL_L1);
        bool l2Pressed = master.get_digital_new_press(DIGITAL_L2);
        bool r2Pressed = master.get_digital_new_press(DIGITAL_R2);
        if (r2Pressed) {
            lift.home();
        } else if (l1) {
            lift.raise();
        } else if (lift.getState() == Lift::State::RAISING) {
            lift.hold(); // L1 released
        } else if (l2Pressed) {
            lift.score();
        }

        bool r1 = master.get_digital(DIGITAL_R1);
        uint32_t now = pros::millis();

        // R1 while scoring: stop the lift and spit out with the claw at full power
        if (r1 && !r1Down && lift.getState() == Lift::State::SCORING) {
            lift.hold();
            clawState = ClawState::SCORE_REVERSE;
            r1Down = true;
            r1Consumed = true;
        }

        lift.update();

        // Claw (R1): hold = intake, click/release = hold piece in,
        // click while holding in = open, click while open = stop
        if (r1 && !r1Down) {
            r1Down = true;
            r1IsHold = false;
            r1PressTime = now;
        }
        if (r1 && r1Down && !r1Consumed && !r1IsHold && now - r1PressTime >= CLAW_HOLD_MS) {
            r1IsHold = true;
            clawState = ClawState::INTAKE;
        }
        if (!r1 && r1Down) {
            r1Down = false;
            if (r1Consumed) {
                r1Consumed = false; // that press ended scoring; leave the claw reversing
            } else if (r1IsHold) {
                clawState = ClawState::HOLD_IN; // released from hold
            } else {
                switch (clawState) { // a click
                case ClawState::IDLE:    clawState = ClawState::HOLD_IN; break;
                case ClawState::HOLD_IN: clawState = ClawState::REVERSE; break;
                case ClawState::REVERSE: clawState = ClawState::IDLE; break;
                case ClawState::INTAKE:  clawState = ClawState::HOLD_IN; break;
                case ClawState::SCORE_REVERSE: clawState = ClawState::IDLE; break;
                }
            }
        }
        float clawMv = 0.0f;
        switch (clawState) {
        case ClawState::IDLE:    clawMv = 0.0f; break;
        case ClawState::INTAKE:        clawMv = pctToMv(cfg::CLAW_INTAKE_PCT); break;
        case ClawState::HOLD_IN:       clawMv = pctToMv(cfg::CLAW_HOLD_IN_PCT); break;
        case ClawState::REVERSE:       clawMv = -pctToMv(cfg::CLAW_OPEN_PCT); break;
        case ClawState::SCORE_REVERSE: clawMv = -pctToMv(cfg::CLAW_SCORE_OPEN_PCT); break;
        }
        clawMotor.move_voltage(clawMv);

        // Hold B to spin both rollers (16 and 17)
        float rollerMv = master.get_digital(DIGITAL_B) ? pctToMv(cfg::ROLLER_PCT) : 0.0f;
        roller1.move_voltage(rollerMv);
        roller2.move_voltage(rollerMv);

        // Detects collisions utilizing multiple information from the motors (velocity current, motor load and
        // effeciency)
        if (chassis.detectCollision()) {
            hololib::DriverReplay::getControllerInput(master); // Log controller input
            std::println("Collision Detected!");
        }

        // minor heading correction to assist drivers (only on when no joystick output)
        chassis.driveControl(forward, sideways, rotation, {.movement = movement_curve, .rotation = rotation_curve},
                             false, 0.0f, {.correctionOn = true, .kP = 0.15f, .kI = 0.01f, .kD = 0.01f});

        pros::delay(20); // delay for buffer
    }
}
