#ifndef PID_HPP_
#define PID_HPP_

class PID
{
public:
    PID(double kp, double ki, double kd,
        double min_output, double max_output);

    double compute(double setpoint, double measurement, double dt);

    void reset();

private:
    double kp_;
    double ki_;
    double kd_;

    double min_output_;
    double max_output_;

    double previous_error_;
    double integral_;
};

#endif