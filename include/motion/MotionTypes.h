// ============================================================================
//  motion/MotionTypes.h  --  the hand-off between a motion primitive and the controller.
//  Plain data, no logic.
// ============================================================================

#pragma once

// What a primitive wants this tick. Distance is on the odometer's scale; heading is the gyro's
// (deg, CCW positive, [-180, 180)).
struct MotionTarget {
    float distRefMm = 0.0f;
    float speedRefMmS = 0.0f;
    float headingRefDeg = 0.0f;
    float yawRateRefDps = 0.0f;
    bool pivot = false;       // turning in place: heading integral is kiTurn, else kiHold
    bool newMove = false;     // first tick of a move: the controller starts from zero integrals
    bool unwindTurn = false;  // drop the heading integral once the error changes side
    bool rolling = false;     // an arc: turning while rolling
    float boostDuty = 0.0f;   // extra forward duty for a robot held up (LineFollow.h)
    bool forwardOnly = false; // steering may not slow a wheel below half the drive
};

// What the robot is doing: odometer and gyro.
struct MotionFeedback {
    float distMm = 0.0f;
    float speedMmS = 0.0f;
    float headingDeg = 0.0f;
    float yawRateDps = 0.0f;
};
