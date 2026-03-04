#include "drone_pid_controller/pid.hpp"

PID::PID(double kp, double ki, double kd,
         double min_output, double max_output)
: kp_(kp),
  ki_(ki),
  kd_(kd),
  min_output_(min_output),
  max_output_(max_output),
  previous_error_(0.0),
  integral_(0.0)
{
}

double PID::compute(double setpoint, double measurement, double dt)
{
    double error = setpoint - measurement;

    // Proportional
    double p = kp_ * error;

    // Integral
    integral_ += error * dt;
    double i = ki_ * integral_;

    // Derivative
    double derivative = (error - previous_error_) / dt;
    double d = kd_ * derivative;

    double output = p + i + d;

    // Clamp output
    if (output > max_output_)
        output = max_output_;
    else if (output < min_output_)
        output = min_output_;

    previous_error_ = error;

    return output;
}

void PID::reset()
{
    previous_error_ = 0.0;
    integral_ = 0.0;
}