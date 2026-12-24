#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

/**
 * @brief Controlador PID discreto.
 */
class PIDController
{
private:
    float kp;
    float ki;
    float kd;

    float integral;
    float previousError;

    float outputMin;
    float outputMax;

public:

    PIDController(float Kp = 0,
                  float Ki = 0,
                  float Kd = 0)
    {
        kp = Kp;
        ki = Ki;
        kd = Kd;

        integral = 0.0f;
        previousError = 0.0f;

        outputMin = -100.0f;
        outputMax = 100.0f;
    }

    void setTunings(float Kp, float Ki, float Kd)
    {
        kp = Kp;
        ki = Ki;
        kd = Kd;
    }

    void setOutputLimits(float minValue,
                         float maxValue)
    {
        outputMin = minValue;
        outputMax = maxValue;
    }

    void reset()
    {
        integral = 0;
        previousError = 0;
    }

    float compute(float setpoint,
                  float measurement,
                  float dt)
    {
        float error = setpoint - measurement;

        integral += error * dt;

        float derivative =
            (error - previousError) / dt;

        float output =
            kp * error +
            ki * integral +
            kd * derivative;

        if(output > outputMax)
            output = outputMax;

        if(output < outputMin)
            output = outputMin;

        previousError = error;

        return output;
    }
};

#endif