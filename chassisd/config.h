#pragma once

#include <filesystem>
#include <string>

struct SteeringConfig {
    double gamma;
    bool direction_revert;
};

struct DrivePidConfig {
    double feedforward_pwm;
    double kp;
    double ki;
    double kd;
    int forward_count_sign;
    int reverse_count_sign;
    int forward_deadband_pwm;
    int reverse_deadband_pwm;
    int max_pwm;
};

struct AuxConfig {
    int button_line;
    int sensor_line;
    int button_debounce_ms;
    int button_long_ms;
    int button_reset_ms;
    int sensor_debounce_ms;
    int sensor_target_count;
    int sensor_stop_delay_ms;
};

struct ChassisConfig {
    double service_hz;
    int control_timeout_ms = 250;
    SteeringConfig steering;
    DrivePidConfig drive_pid;
    AuxConfig aux;
    double counts_per_mm;
};

ChassisConfig load_config(const std::filesystem::path& path);
void validate_config(const ChassisConfig& config);
