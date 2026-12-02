#pragma once

#include "config.h"

#include <atomic>
#include <chrono>
#include <filesystem>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>

struct AuxSnapshot {
    int button_value = -1;
    std::string button_event = "none";
    unsigned long long button_seq = 0;
    int sensor_value = -1;
    unsigned long long sensor_count = 0;
    unsigned long long sensor_done_seq = 0;
};

struct CounterSnapshot {
    long long count = 0;
    int direction = 0;
    unsigned long long invalid_transitions = 0;
    int last_state = 0;
    unsigned long long a_edges = 0;
    unsigned long long b_edges = 0;
    unsigned long long last_edge_ns = 0;
    int power_gpio = -1;
    int power_value = -1;
};

struct PwmSnapshot {
    int motor_pwm = 0;
    int motor_direction = 0;
    int motor_enable = 0;
    int steer = 0;
    int servo_us = 1500;
    int servo_enable = 0;
    int timed_out = 0;
    long long last_cmd_age_ms = 0;
    long long command_timeout_ms = 2000;
    long long motor_duty_ns = 0;
    long long servo_duty_ns = 0;
};

struct RuntimeSnapshot {
    CounterSnapshot counter;
    PwmSnapshot pwm;
    AuxSnapshot aux;
    double measured_encoder_rate = 0.0;
    unsigned long long loop_count = 0;
    double loop_hz = 0.0;
    long long last_loop_us = 0;
    long long max_loop_us = 0;
    unsigned long long command_count = 0;
    long long max_command_us = 0;
    long long state_age_ms = 0;
};

struct CommandStats {
    unsigned long long command_count = 0;
    long long max_command_us = 0;
};

class ChassisDaemon {
public:
    ChassisDaemon(std::filesystem::path config_path, ChassisConfig config);
    ~ChassisDaemon();

    std::string self_check() const;
    std::string reload_config();
    void stop_outputs();
    void start();
    void stop();
    std::string handle_command(const std::string& line);

private:
    enum class MotorMode { none, rate, pwm };
    enum class PwmOutput { steer, motor, coast, stop };

    struct DriveApplication {
        long long monotonic_ns = 0;
        const char* output = "none";
    };

    std::string state_line(std::optional<DriveApplication> applied = std::nullopt) const;
    CounterSnapshot read_counter_snapshot() const;
    PwmSnapshot read_pwm_snapshot() const;
    RuntimeSnapshot runtime_snapshot() const;
    void run_loop();
    void sample_aux(const ChassisConfig& config, std::chrono::steady_clock::time_point now);
    bool read_aux_values(const ChassisConfig& config, int& button, int& sensor);
    void close_aux_gpio();
    double store_loop_snapshot(
        const CounterSnapshot& counter,
        long long loop_us,
        std::chrono::steady_clock::time_point tick_start,
        double service_hz);
    ChassisConfig config_snapshot() const;
    bool beep_active() const;
    void start_beep(int duration_ms, int pwm);
    std::string apply_drive(
        std::optional<double> steering, MotorMode mode, double target,
        std::optional<long long> deadline_ns = std::nullopt);
    void advance_outputs(const ChassisConfig& config, bool service_tick, double measured_rate);
    void expire_outputs_locked(std::chrono::steady_clock::time_point now, int timeout_ms);
    void stop_outputs_locked(const std::string& reason);
    void try_stop_outputs_locked(const char* reason);
    void advance_drive_speed_control_locked(const ChassisConfig& config, double measured_rate);
    CommandStats record_command(long long command_us);
    int steering_steer_value(double value, const ChassisConfig& config) const;
    double steering_command_value(int steer) const;
    void write_pwm_locked(PwmOutput output, int value);
    void set_target_encoder_rate_locked(double target_rate, const ChassisConfig& config);
    void disable_speed_control_locked(const std::string& reason);
    std::string drive_speed_control_state(std::optional<DriveApplication> applied) const;
    void zero_odom();
    void reset_counter() const;
    void write_text(const std::filesystem::path& path, const std::string& value) const;

    mutable std::mutex config_mutex_;
    std::filesystem::path config_path_;
    ChassisConfig config_;
    std::filesystem::path counter_dir_ = "/sys/kernel/a733_chassis_counter";
    std::filesystem::path pwm_dir_ = "/sys/kernel/a733_chassis_pwm";
    int aux_fd_ = -1;
    long long odom_zero_count_ = 0;

    std::atomic<bool> running_ = false;
    std::thread loop_thread_;
    mutable std::mutex runtime_mutex_;
    std::chrono::steady_clock::time_point last_loop_tick_;
    std::chrono::steady_clock::time_point state_updated_;
    CounterSnapshot counter_;
    AuxSnapshot aux_;
    std::chrono::steady_clock::time_point aux_button_down_at_;
    bool aux_button_reset_sent_ = false;
    std::chrono::steady_clock::time_point aux_sensor_last_at_;
    std::chrono::steady_clock::time_point aux_sensor_stop_at_;
    long long last_rate_count_ = 0;
    unsigned long long loop_count_ = 0;
    double loop_hz_ = 0.0;
    double measured_encoder_rate_ = 0.0;
    long long last_loop_us_ = 0;
    long long max_loop_us_ = 0;
    unsigned long long command_count_ = 0;
    long long max_command_us_ = 0;

    mutable std::mutex drive_control_mutex_;
    bool drive_control_active_ = false;
    double drive_target_rate_ = 0.0;
    double drive_integral_ = 0.0;
    double drive_feedforward_pwm_ = 0.0;
    double drive_kp_ = 0.0;
    double drive_ki_ = 0.0;
    double drive_kd_ = 0.0;
    double drive_previous_rate_ = 0.0;
    double drive_rate_derivative_ = 0.0;
    double drive_measured_rate_ = 0.0;
    double drive_error_ = 0.0;
    double drive_desired_pwm_ = 0.0;
    int drive_output_pwm_ = 0;
    int drive_direction_ = 0;
    int drive_count_sign_ = 0;
    int drive_deadband_pwm_ = 0;
    int drive_max_pwm_ = 0;
    int drive_saturated_ = 0;
    int drive_rate_initialized_ = 0;
    std::string drive_control_reason_ = "idle";
    std::optional<std::chrono::steady_clock::time_point> motor_command_at_;
    std::optional<std::chrono::steady_clock::time_point> steering_command_at_;
    std::optional<long long> motor_deadline_ns_;
    bool drive_watchdog_timed_out_ = false;
    DriveApplication drive_application_;
    std::chrono::steady_clock::time_point beep_until_;
    int beep_pwm_ = 1;
};
