#ifndef PID_H
#define PID_H

class PID {
public:
    PID(double kp, double ki, double kd) {
        this->kp = kp;
        this->ki = ki;
        this->kd = kd;
        this->integral = 0;
        this->last_error = 0;
        this->setpoint = 0;
    }

    void set_tunings(double kp, double ki, double kd) {
        this->kp = kp;
        this->ki = ki;
        this->kd = kd;
    }

    void set_setpoint(double setpoint) {
        this->setpoint = setpoint;
    }

    double compute(double input) {
        double error = this->setpoint - input;
        this->integral += error;
        double derivative = error - this->last_error;
        this->last_error = error;

        double output = (this->kp * error) + (this->ki * this->integral) + (this->kd * derivative);
        return output;
    }

private:
    double kp, ki, kd;
    double integral, last_error;
    double setpoint;
};

#endif // PID_H
