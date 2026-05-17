
#include "mbed.h"

// ===== Distance Thresholds (cm) =====
#define MIN_DIST        15   // Closer than this → back up
#define MAX_DIST        30   // Farther than this → move forward
#define ECHO_TIMEOUT_US 30000   // 30 ms max wait (~5 m range limit)

// ===== Motor Speed (0.0 – 1.0) =====
#define MOTOR_SPEED     0.40f   // 50% duty cycle

// ===== Motor Direction Pins =====
DigitalOut in1(D4);   // Motor A – forward pin
DigitalOut in2(D7);   // Motor A – backward pin
DigitalOut in3(D11);  // Motor B – forward pin
DigitalOut in4(D12);  // Motor B – backward pin

// ===== Motor PWM (Speed Control) =====
PwmOut ena(D3);       // Motor A enable / speed
PwmOut enb(D9);      // Motor B enable / speed

// ===== Ultrasonic Sensor Pins =====
DigitalOut trigPin(D5);
DigitalIn  echoPin(D6);

// ===== Shared Timer for Echo Measurement =====
Timer echoTimer;

/* ------------------------------------------------------------
 *  readDistance()
 *  Sends a 10 µs trigger pulse to HC-SR04 and measures the
 *  echo pulse width to compute distance in centimetres.
 *
 *  Returns:
 *    distance in cm  (> 0) on success
 *    -1.0f           on timeout (no object / out of range)
 * ------------------------------------------------------------ */
float readDistance()
{
    // --- Send 10 µs trigger pulse ---
    trigPin = 0;
    wait_us(2);          // ensure clean LOW before pulse
    trigPin = 1;
    wait_us(10);         // 10 µs HIGH pulse
    trigPin = 0;

    // --- Wait for ECHO to go HIGH (start of echo pulse) ---
    int waitCount = 0;
    while (echoPin == 0) {
        wait_us(1);
        if (++waitCount >= ECHO_TIMEOUT_US) {
            return -1.0f;   // sensor not responding
        }
    }

    // --- Measure duration of ECHO HIGH (width = travel time) ---
    echoTimer.reset();
    echoTimer.start();

    waitCount = 0;
    while (echoPin == 1) {
        wait_us(1);
        if (++waitCount >= ECHO_TIMEOUT_US) {
            echoTimer.stop();
            return -1.0f;   // object too far or echo stuck
        }
    }
    echoTimer.stop();

    // elapsed_time().count() → microseconds (us)
    // Distance (cm) = time_us × 0.034 / 2
    //   (speed of sound ≈ 34000 cm/s → 0.034 cm/µs, divide by 2 for round trip)
float duration_us = (float)echoTimer.read_us();
    return (duration_us * 0.034f) / 2.0f;
}

/* ------------------------------------------------------------
 *  Motor helper functions
 *  All four pins are always set explicitly to avoid ghost states
 * ------------------------------------------------------------ */

// Move both motors FORWARD
void moveForward()
{
    in1 = 1; in2 = 0;   // Motor A forward
    in3 = 1; in4 = 0;   // Motor B forward
}

// Move both motors BACKWARD
void moveBackward()
{
    in1 = 0; in2 = 1;   // Motor A backward
    in3 = 0; in4 = 1;   // Motor B backward
}

// Brake both motors (coast-to-stop)
void stopMotors()
{
    in1 = 0; in2 = 0;
    in3 = 0; in4 = 0;
}

/* ============================================================
 *  main()
 *  Startup:  configure PWM period and speed, then enter the
 *            main control loop.
 *  Loop:     read distance → decide motion → repeat every 100 ms
 * ============================================================ */
int main()
{
    // --- PWM setup (1 kHz period = 1 ms) ---
    ena.period_ms(1);
    enb.period_ms(1);

    // --- Set motor speed (same for both motors) ---
    ena.write(MOTOR_SPEED);
    enb.write(MOTOR_SPEED);

    // --- Start the shared echo timer (used inside readDistance) ---
    echoTimer.start();

    printf("=== Object-Following Robot Started ===\r\n");
    fflush(stdout);

    while (true)
    {
        int distance = readDistance();

        // --- Print current distance for debugging ---
        if (distance < 0) {
            printf("Distance: NO ECHO (timeout)\r\n");
        } else {
            printf("Distance: %d cm\r\n", distance);
        }
        fflush(stdout);

        // -----------------------------------------------
        //  Control Logic (State Machine)
        //
        //  State 1: distance < MIN_DIST → too close → back up
        //  State 2: MIN_DIST ≤ distance ≤ MAX_DIST → safe → stop
        //  State 3: distance > MAX_DIST → too far → follow
        //  State 4: no echo (-1) → unknown → stop (safety)
        // -----------------------------------------------
        if ((distance < MIN_DIST)|| (distance >= MAX_DIST) ) {
            // No echo received – stop for safety
            stopMotors();
        }
      
        else {
            // Object is too far – follow it
            moveForward();
        }

        // Wait 100 ms before next measurement
        thread_sleep_for(100);
    }
}