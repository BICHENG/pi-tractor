#include "chassisd.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <fcntl.h>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <linux/gpio.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/ioctl.h>
#include <thread>
#include <unordered_map>
#include <unistd.h>
#include <utility>

namespace {

constexpr auto watchdog_check_period = std::chrono::milliseconds(20);

long long monotonic_time_ns()
{
    timespec now {};
    if (::clock_gettime(CLOCK_MONOTONIC, &now) != 0) {
        throw std::runtime_error("cannot read CLOCK_MONOTONIC");
    }
    return static_cast<long long>(now.tv_sec) * 1'000'000'000LL + now.tv_nsec;
}

template <typename Number>
bool parse_number(const std::string& token, Number& value)
{
    std::istringstream input(token);
    return (input >> value) && input.eof();
}

std::string trim(std::string value)
{
    auto begin = value.begin();
    while (begin != value.end() && (*begin == ' ' || *begin == '\t' || *begin == '\r' || *begin == '\n')) {
        ++begin;
    }
    auto end = value.end();
    while (end != begin && (*(end - 1) == ' ' || *(end - 1) == '\t' || *(end - 1) == '\r' || *(end - 1) == '\n')) {
        --end;
    }
    return std::string(begin, end);
}

std::string read_file(const std::filesystem::path& path)
{
    std::ifstream input(path);
    if (!input) {
        throw std::runtime_error("cannot read " + path.string());
    }
    std::string value;
    std::getline(input, value);
    return trim(value);
}

std::unordered_map<std::string, std::string> parse_fields(const std::string& line)
{
    std::unordered_map<std::string, std::string> fields;
    std::istringstream input(line);
    std::string part;
    while (input >> part) {
        const auto equals = part.find('=');
        if (equals != std::string::npos) {
            fields[part.substr(0, equals)] = part.substr(equals + 1);
        }
    }
    return fields;
}

}  // namespace

ChassisDaemon::ChassisDaemon(std::filesystem::path config_path, ChassisConfig config) :
    config_path_(std::move(config_path)),
    config_(std::move(config))
{}

ChassisDaemon::~ChassisDaemon()
{
    stop();
}

std::string ChassisDaemon::self_check() const
{
    const auto config = config_snapshot();
    const int direction = config.steering.direction_revert ? -1 : 1;
    if (steering_steer_value(-1.0, config) != -255 * direction ||
        steering_steer_value(0.0, config) != 0 ||
        steering_steer_value(1.0, config) != 255 * direction) {
        throw std::runtime_error("steering steer self-check failed");
    }
    std::ostringstream out;
    out << "self_check=ok"
        << " service_hz=" << config.service_hz
        << " drive_watchdog_timeout_ms=" << config.control_timeout_ms
        << " steering_gamma=" << config.steering.gamma
        << " steering_direction_revert=" << (config.steering.direction_revert ? 1 : 0)
        << " drive_feedforward_pwm=" << config.drive_pid.feedforward_pwm
        << " drive_kp=" << config.drive_pid.kp
        << " drive_ki=" << config.drive_pid.ki
        << " drive_kd=" << config.drive_pid.kd
        << " aux_button_line=" << config.aux.button_line
        << " aux_button_reset_ms=" << config.aux.button_reset_ms
        << " aux_sensor_line=" << config.aux.sensor_line
        << " aux_sensor_stop_delay_ms=" << config.aux.sensor_stop_delay_ms
        << " counts_per_mm=" << config.counts_per_mm;
    return out.str();
}

std::string ChassisDaemon::reload_config()
{
    auto next = load_config(config_path_);
    {
        std::lock_guard<std::mutex> lock(config_mutex_);
        config_ = next;
    }
    {
        std::lock_guard<std::mutex> lock(runtime_mutex_);
        close_aux_gpio();
        aux_.button_value = -1;
        aux_.sensor_value = -1;
    }
    {
        std::lock_guard<std::mutex> lock(drive_control_mutex_);
        if (drive_control_active_) {
            const bool forward = drive_target_rate_ > 0.0;
            drive_feedforward_pwm_ = next.drive_pid.feedforward_pwm;
            drive_kp_ = next.drive_pid.kp;
            drive_ki_ = next.drive_pid.ki;
            drive_kd_ = next.drive_pid.kd;
            drive_count_sign_ = forward ? next.drive_pid.forward_count_sign : next.drive_pid.reverse_count_sign;
            drive_deadband_pwm_ = forward ? next.drive_pid.forward_deadband_pwm : next.drive_pid.reverse_deadband_pwm;
            drive_max_pwm_ = next.drive_pid.max_pwm;
        }
    }
    return self_check() + " reload_config=1";
}

void ChassisDaemon::stop_outputs()
{
    std::lock_guard<std::mutex> lock(drive_control_mutex_);
    stop_outputs_locked("stopped");
}

void ChassisDaemon::start()
{
    if (running_.load()) {
        return;
    }
    {
        std::lock_guard<std::mutex> lock(runtime_mutex_);
        counter_ = read_counter_snapshot();
        last_rate_count_ = counter_.count;
        state_updated_ = std::chrono::steady_clock::now();
    }
    running_.store(true);
    loop_thread_ = std::thread(&ChassisDaemon::run_loop, this);
}

void ChassisDaemon::stop()
{
    running_.store(false);
    if (loop_thread_.joinable()) {
        loop_thread_.join();
    }
    close_aux_gpio();
}

std::string ChassisDaemon::handle_command(const std::string& line)
{
    const auto started = std::chrono::steady_clock::now();
    const auto command = trim(line);
    std::string response;
    try {
        std::istringstream input(command);
        std::string verb;
        input >> verb;
        if (command == "stop") {
            stop_outputs();
            response = state_line();
        } else if (command == "state") {
            response = state_line();
        } else if (verb == "drive") {
            double steering = 0.0;
            double target = 0.0;
            std::string steering_token;
            std::string target_token;
            std::string mode;
            auto motor = MotorMode::none;
            if ((input >> steering_token >> mode >> target_token) &&
                parse_number(steering_token, steering) && std::isfinite(steering)) {
                if (mode == "rate" && parse_number(target_token, target) && std::isfinite(target)) {
                    motor = MotorMode::rate;
                } else if (mode == "pwm") {
                    int raw = 0;
                    if (parse_number(target_token, raw)) {
                        motor = MotorMode::pwm;
                        target = raw;
                    }
                }
            }
            std::optional<long long> deadline_ns;
            bool valid = motor != MotorMode::none;
            std::string deadline_token;
            if (valid && (input >> deadline_token)) {
                long long parsed = 0;
                std::string trailing;
                valid = parse_number(deadline_token, parsed) && parsed >= 0 && !(input >> trailing);
                if (valid) {
                    deadline_ns = parsed;
                }
            }
            if (!valid) {
                std::lock_guard<std::mutex> lock(drive_control_mutex_);
                try_stop_outputs_locked("invalid_drive");
                response = "err invalid_drive";
            } else {
                response = apply_drive(steering, motor, target, deadline_ns);
            }
        } else if (beep_active()) {
            response = state_line();
        } else if (command == "zero_odom") {
            zero_odom();
            response = state_line();
        } else if (command == "reload_config") {
            response = reload_config();
        } else if (verb == "motor_pwm") {
            int raw = 0;
            if (!(input >> raw)) {
                response = "err invalid_motor_pwm";
            } else {
                response = apply_drive(std::nullopt, MotorMode::pwm, raw);
            }
        } else if (verb == "target_encoder_rate") {
            double target = 0.0;
            if (!(input >> target) || !std::isfinite(target)) {
                response = "err invalid_target_encoder_rate";
            } else {
                response = apply_drive(std::nullopt, MotorMode::rate, target);
            }
        } else if (verb == "steering") {
            double value = 0.0;
            if (!(input >> value) || !std::isfinite(value)) {
                response = "err invalid_steering";
            } else {
                response = apply_drive(value, MotorMode::none, 0.0);
            }
        } else if (verb == "beep") {
            int duration_ms = 0;
            int raw = 1;
            if (!(input >> duration_ms) || duration_ms <= 0) {
                response = "err invalid_beep";
            } else {
                input >> std::ws;
                if ((!input.eof() && !(input >> raw)) || raw <= 0) {
                    response = "err invalid_beep";
                } else {
                    start_beep(duration_ms, std::clamp(raw, 1, 255));
                    response = state_line();
                }
            }
        } else {
            response = "err unknown_command";
        }
    } catch (const std::exception& exc) {
        response = std::string("err ") + exc.what();
    }
    const auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now() - started);
    const auto stats = record_command(elapsed.count());
    if (response.rfind("ok", 0) == 0) {
        std::ostringstream out;
        out << response
            << " command_us=" << elapsed.count()
            << " max_command_us=" << stats.max_command_us
            << " command_count=" << stats.command_count;
        return out.str();
    }
    return response;
}

std::string ChassisDaemon::state_line(std::optional<DriveApplication> applied) const
{
    const auto snapshot = runtime_snapshot();
    const long long odom_cnt = snapshot.counter.count - odom_zero_count_;
    const auto config = config_snapshot();
    const double odom_mm = config.counts_per_mm > 0.0 ? odom_cnt / config.counts_per_mm : 0.0;
    std::ostringstream out;
    out << std::fixed << std::setprecision(3)
        << "ok"
        << drive_speed_control_state(applied)
        << " steering=" << steering_command_value(snapshot.pwm.steer)
        << " steer=" << snapshot.pwm.steer
        << " servo_us=" << snapshot.pwm.servo_us
        << " servo_enable=" << snapshot.pwm.servo_enable
        << " pwm_timed_out=" << snapshot.pwm.timed_out
        << " pwm_last_cmd_age_ms=" << snapshot.pwm.last_cmd_age_ms
        << " pwm_command_timeout_ms=" << snapshot.pwm.command_timeout_ms
        << " drive_watchdog_timeout_ms=" << config.control_timeout_ms
        << " measured_encoder_rate=" << snapshot.measured_encoder_rate
        << " motor_pwm=" << snapshot.pwm.motor_pwm
        << " odom_cnt=" << odom_cnt
        << " odom_mm=" << odom_mm
        << " count=" << snapshot.counter.count
        << " direction=" << snapshot.counter.direction
        << " invalid_transitions=" << snapshot.counter.invalid_transitions
        << " last_state=" << snapshot.counter.last_state
        << " a_edges=" << snapshot.counter.a_edges
        << " b_edges=" << snapshot.counter.b_edges
        << " encoder_power_gpio=" << snapshot.counter.power_gpio
        << " encoder_power_value=" << snapshot.counter.power_value
        << " aux_button_value=" << snapshot.aux.button_value
        << " aux_button_event=" << snapshot.aux.button_event
        << " aux_button_seq=" << snapshot.aux.button_seq
        << " aux_sensor_value=" << snapshot.aux.sensor_value
        << " aux_sensor_count=" << snapshot.aux.sensor_count
        << " aux_sensor_done_seq=" << snapshot.aux.sensor_done_seq
        << " motor_direction=" << snapshot.pwm.motor_direction
        << " motor_enable=" << snapshot.pwm.motor_enable
        << " pwm_motor_duty_ns=" << snapshot.pwm.motor_duty_ns
        << " pwm_servo_duty_ns=" << snapshot.pwm.servo_duty_ns
        << " last_edge_ns=" << snapshot.counter.last_edge_ns
        << " loop_hz=" << snapshot.loop_hz
        << " loop_count=" << snapshot.loop_count
        << " last_loop_us=" << snapshot.last_loop_us
        << " max_loop_us=" << snapshot.max_loop_us
        << " state_age_ms=" << snapshot.state_age_ms;
    return out.str();
}

CounterSnapshot ChassisDaemon::read_counter_snapshot() const
{
    CounterSnapshot snapshot;
    const auto fields = parse_fields(read_file(counter_dir_ / "snapshot"));
    snapshot.count = std::stoll(fields.at("count"));
    snapshot.direction = std::stoi(fields.at("direction"));
    snapshot.invalid_transitions = std::stoull(fields.at("invalid_transitions"));
    snapshot.last_state = std::stoi(fields.at("last_state"));
    snapshot.a_edges = std::stoull(fields.at("a_edges"));
    snapshot.b_edges = std::stoull(fields.at("b_edges"));
    snapshot.last_edge_ns = std::stoull(fields.at("last_edge_ns"));
    if (const auto iter = fields.find("power_gpio"); iter != fields.end()) {
        snapshot.power_gpio = std::stoi(iter->second);
    }
    if (const auto iter = fields.find("power_value"); iter != fields.end()) {
        snapshot.power_value = std::stoi(iter->second);
    }
    return snapshot;
}

PwmSnapshot ChassisDaemon::read_pwm_snapshot() const
{
    PwmSnapshot snapshot;
    const auto fields = parse_fields(read_file(pwm_dir_ / "snapshot"));
    snapshot.motor_pwm = std::stoi(fields.at("motor_pwm"));
    snapshot.motor_direction = std::stoi(fields.at("motor_direction"));
    snapshot.motor_enable = std::stoi(fields.at("motor_enable"));
    snapshot.steer = std::stoi(fields.at("steer"));
    snapshot.servo_us = std::stoi(fields.at("servo_us"));
    snapshot.servo_enable = std::stoi(fields.at("servo_enable"));
    snapshot.timed_out = std::stoi(fields.at("timed_out"));
    snapshot.last_cmd_age_ms = std::stoll(fields.at("last_cmd_age_ms"));
    snapshot.command_timeout_ms = std::stoll(fields.at("command_timeout_ms"));
    snapshot.motor_duty_ns = std::stoll(fields.at("motor_duty_ns"));
    snapshot.servo_duty_ns = std::stoll(fields.at("servo_duty_ns"));
    return snapshot;
}

RuntimeSnapshot ChassisDaemon::runtime_snapshot() const
{
    RuntimeSnapshot snapshot;
    const auto now = std::chrono::steady_clock::now();
    snapshot.pwm = read_pwm_snapshot();
    std::lock_guard<std::mutex> lock(runtime_mutex_);
    snapshot.counter = counter_;
    snapshot.aux = aux_;
    snapshot.measured_encoder_rate = measured_encoder_rate_;
    snapshot.loop_count = loop_count_;
    snapshot.loop_hz = loop_hz_;
    snapshot.last_loop_us = last_loop_us_;
    snapshot.max_loop_us = max_loop_us_;
    snapshot.command_count = command_count_;
    snapshot.max_command_us = max_command_us_;
    if (state_updated_.time_since_epoch().count() > 0) {
        snapshot.state_age_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            now - state_updated_).count();
    }
    return snapshot;
}

void ChassisDaemon::run_loop()
{
    auto next_tick = std::chrono::steady_clock::now();
    while (running_.load()) {
        const auto config = config_snapshot();
        const auto tick_start = std::chrono::steady_clock::now();
        const bool service_tick = tick_start >= next_tick;
        double measured_rate = 0.0;
        if (service_tick) {
            const auto snapshot = read_counter_snapshot();
            sample_aux(config, tick_start);
            const auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now() - tick_start);
            measured_rate = store_loop_snapshot(snapshot, elapsed.count(), tick_start, config.service_hz);
        }
        advance_outputs(config, service_tick, measured_rate);
        const auto now = std::chrono::steady_clock::now();
        if (service_tick) {
            const auto period = std::chrono::microseconds(
                std::max<long long>(1, static_cast<long long>(std::llround(1'000'000.0 / config.service_hz))));
            next_tick += period;
            if (next_tick < now) {
                next_tick = now + period;
            }
        }
        std::this_thread::sleep_until(std::min(next_tick, now + watchdog_check_period));
    }
}

void ChassisDaemon::sample_aux(const ChassisConfig& config, std::chrono::steady_clock::time_point now)
{
    int button = -1;
    int sensor = -1;
    std::lock_guard<std::mutex> lock(runtime_mutex_);
    if (!read_aux_values(config, button, sensor)) {
        return;
    }

    const int prev_button = aux_.button_value;
    const int prev_sensor = aux_.sensor_value;
    aux_.button_value = button;
    aux_.sensor_value = sensor;

    if (prev_button != 0 && button == 0) {
        aux_button_down_at_ = now;
        aux_button_reset_sent_ = false;
    } else if (button == 0 && !aux_button_reset_sent_ && aux_button_down_at_.time_since_epoch().count() > 0) {
        const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - aux_button_down_at_).count();
        if (ms > config.aux.button_reset_ms) {
            aux_.button_event = "reset";
            ++aux_.button_seq;
            aux_button_reset_sent_ = true;
            aux_.sensor_count = 0;
            aux_sensor_stop_at_ = {};
            stop_outputs();
        }
    } else if (prev_button == 0 && button != 0 && aux_button_down_at_.time_since_epoch().count() > 0) {
        const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - aux_button_down_at_).count();
        aux_button_down_at_ = {};
        if (!aux_button_reset_sent_ && ms >= config.aux.button_debounce_ms) {
            aux_.button_event = ms > config.aux.button_long_ms ? "long" : "short";
            ++aux_.button_seq;
        }
    }

    if (prev_sensor >= 0 && prev_sensor != 0 && sensor == 0) {
        const auto since_last = std::chrono::duration_cast<std::chrono::milliseconds>(now - aux_sensor_last_at_).count();
        if (aux_sensor_last_at_.time_since_epoch().count() == 0 || since_last >= config.aux.sensor_debounce_ms) {
            aux_sensor_last_at_ = now;
            ++aux_.sensor_count;
            if (aux_.sensor_count % static_cast<unsigned long long>(config.aux.sensor_target_count) == 0 &&
                aux_sensor_stop_at_.time_since_epoch().count() == 0) {
                aux_sensor_stop_at_ = now + std::chrono::milliseconds(config.aux.sensor_stop_delay_ms);
            }
        }
    }
    if (aux_sensor_stop_at_.time_since_epoch().count() > 0 && now >= aux_sensor_stop_at_) {
        aux_sensor_stop_at_ = {};
        ++aux_.sensor_done_seq;
        aux_.sensor_count = 0;
        stop_outputs();
    }
}

bool ChassisDaemon::read_aux_values(const ChassisConfig& config, int& button, int& sensor)
{
    if (aux_fd_ < 0) {
        const int chip = ::open("/dev/gpiochip0", O_RDONLY | O_CLOEXEC);
        if (chip < 0) {
            return false;
        }
        gpiohandle_request req {};
        req.lineoffsets[0] = static_cast<unsigned int>(config.aux.button_line);
        req.lineoffsets[1] = static_cast<unsigned int>(config.aux.sensor_line);
        req.lines = 2;
        req.flags = GPIOHANDLE_REQUEST_INPUT;
        std::snprintf(req.consumer_label, sizeof(req.consumer_label), "a733-chassisd-aux");
        if (::ioctl(chip, GPIO_GET_LINEHANDLE_IOCTL, &req) < 0) {
            ::close(chip);
            return false;
        }
        ::close(chip);
        aux_fd_ = req.fd;
    }
    gpiohandle_data data {};
    if (::ioctl(aux_fd_, GPIOHANDLE_GET_LINE_VALUES_IOCTL, &data) < 0) {
        close_aux_gpio();
        return false;
    }
    button = data.values[0];
    sensor = data.values[1];
    return true;
}

void ChassisDaemon::close_aux_gpio()
{
    if (aux_fd_ >= 0) {
        ::close(aux_fd_);
        aux_fd_ = -1;
    }
}

double ChassisDaemon::store_loop_snapshot(
    const CounterSnapshot& counter,
    long long loop_us,
    std::chrono::steady_clock::time_point tick_start,
    double service_hz)
{
    std::lock_guard<std::mutex> lock(runtime_mutex_);
    if (last_loop_tick_.time_since_epoch().count() > 0) {
        const auto delta_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            tick_start - last_loop_tick_).count();
        if (delta_ns > 0) {
            loop_hz_ = 1'000'000'000.0 / static_cast<double>(delta_ns);
        }
    }
    if (last_loop_tick_.time_since_epoch().count() > 0) {
        const long long count_delta = counter.count - last_rate_count_;
        measured_encoder_rate_ = static_cast<double>(count_delta) * service_hz;
    }
    counter_ = counter;
    last_rate_count_ = counter.count;
    last_loop_tick_ = tick_start;
    state_updated_ = std::chrono::steady_clock::now();
    ++loop_count_;
    last_loop_us_ = loop_us;
    max_loop_us_ = std::max(max_loop_us_, loop_us);
    return measured_encoder_rate_;
}

ChassisConfig ChassisDaemon::config_snapshot() const
{
    std::lock_guard<std::mutex> lock(config_mutex_);
    return config_;
}

bool ChassisDaemon::beep_active() const
{
    std::lock_guard<std::mutex> lock(drive_control_mutex_);
    return std::chrono::steady_clock::now() < beep_until_;
}

void ChassisDaemon::start_beep(int duration_ms, int pwm)
{
    std::lock_guard<std::mutex> lock(drive_control_mutex_);
    try {
        stop_outputs_locked("beep");
        write_pwm_locked(PwmOutput::motor, pwm);
        beep_pwm_ = pwm;
        beep_until_ = std::chrono::steady_clock::now() + std::chrono::milliseconds(duration_ms);
    } catch (const std::exception&) {
        try_stop_outputs_locked("output_error");
        throw;
    }
}

std::string ChassisDaemon::apply_drive(
    std::optional<double> steering, MotorMode mode, double target, std::optional<long long> deadline_ns)
{
    const auto config = config_snapshot();
    DriveApplication applied;
    {
        std::lock_guard<std::mutex> lock(drive_control_mutex_);
        const auto now = std::chrono::steady_clock::now();
        try {
            expire_outputs_locked(now, config.control_timeout_ms);
            if (deadline_ns && monotonic_time_ns() >= *deadline_ns) {
                try_stop_outputs_locked("expired_drive");
                return "err expired_drive";
            }
            if (now < beep_until_) {
                return "err beep_active";
            }

            // A single-axis request cannot keep a previously commanded other axis alive.
            if (steering) {
                const int raw = steering_steer_value(*steering, config);
                write_pwm_locked(PwmOutput::steer, raw);
                steering_command_at_ = raw == 0 ? std::nullopt : std::optional{now};
            }
            if (mode != MotorMode::none) {
                if (mode == MotorMode::rate) {
                    set_target_encoder_rate_locked(target, config);
                } else {
                    const int raw = static_cast<int>(std::clamp(target, -255.0, 255.0));
                    disable_speed_control_locked("manual_motor_pwm");
                    write_pwm_locked(PwmOutput::motor, raw);
                }
                motor_command_at_ = std::abs(target) < 1.0 ? std::nullopt : std::optional{now};
                motor_deadline_ns_ = motor_command_at_ ? deadline_ns : std::nullopt;
            } else if (drive_watchdog_timed_out_) {
                drive_control_reason_ = "idle";
            }

            drive_watchdog_timed_out_ = false;
            applied = drive_application_;
        } catch (const std::exception&) {
            try_stop_outputs_locked(drive_watchdog_timed_out_ ? "watchdog_timeout" : "output_error");
            throw;
        }
    }
    return state_line(applied);
}

void ChassisDaemon::advance_outputs(const ChassisConfig& config, bool service_tick, double measured_rate)
{
    std::lock_guard<std::mutex> lock(drive_control_mutex_);
    try {
        expire_outputs_locked(std::chrono::steady_clock::now(), config.control_timeout_ms);
        if (service_tick && beep_until_ != std::chrono::steady_clock::time_point{}) {
            write_pwm_locked(PwmOutput::motor, beep_pwm_);
        } else if (service_tick && drive_control_active_) {
            advance_drive_speed_control_locked(config, measured_rate);
        }
    } catch (const std::exception& error) {
        std::cerr << "control output: " << error.what() << '\n';
        try_stop_outputs_locked(drive_watchdog_timed_out_ ? "watchdog_timeout" : "output_error");
    }
}

void ChassisDaemon::expire_outputs_locked(std::chrono::steady_clock::time_point now, int timeout_ms)
{
    const auto timeout = std::chrono::milliseconds(timeout_ms);
    if ((motor_command_at_ && now - *motor_command_at_ >= timeout) ||
        (steering_command_at_ && now - *steering_command_at_ >= timeout)) {
        stop_outputs_locked("watchdog_timeout");
    } else if (motor_deadline_ns_ && monotonic_time_ns() >= *motor_deadline_ns_) {
        // Keep the steering angle while the vehicle brakes. Its own watchdog still applies.
        disable_speed_control_locked("expired_drive");
        motor_deadline_ns_.reset();
        motor_command_at_.reset();
        write_pwm_locked(PwmOutput::motor, 0);
    } else if (beep_until_ != std::chrono::steady_clock::time_point{} && now >= beep_until_) {
        beep_until_ = {};
        write_pwm_locked(PwmOutput::motor, 0);
    }
}

void ChassisDaemon::stop_outputs_locked(const std::string& reason)
{
    disable_speed_control_locked(reason);
    motor_deadline_ns_.reset();
    motor_command_at_.reset();
    steering_command_at_.reset();
    drive_watchdog_timed_out_ = reason == "watchdog_timeout";
    write_pwm_locked(PwmOutput::stop, 1);
}

void ChassisDaemon::try_stop_outputs_locked(const char* reason)
{
    try {
        stop_outputs_locked(reason);
    } catch (const std::exception& error) {
        std::cerr << "stop outputs: " << error.what() << '\n';
    }
}

void ChassisDaemon::advance_drive_speed_control_locked(const ChassisConfig& config, double measured_rate)
{
    const double target = std::abs(drive_target_rate_);
    const double rate = static_cast<double>(drive_count_sign_) * measured_rate;
    const double error = target - rate;
    const double low = static_cast<double>(drive_deadband_pwm_);
    const double high = static_cast<double>(drive_max_pwm_);
    const double dt = 1.0 / config.service_hz;
    if (!drive_rate_initialized_) {
        drive_previous_rate_ = rate;
        drive_rate_derivative_ = 0.0;
        drive_rate_initialized_ = 1;
    }
    const double next_integral = std::clamp(drive_integral_ + error * dt, -2000.0, 2000.0);
    drive_rate_derivative_ = (rate - drive_previous_rate_) / dt;
    drive_previous_rate_ = rate;
    double desired = drive_feedforward_pwm_ + drive_kp_ * error + drive_ki_ * next_integral -
        drive_kd_ * drive_rate_derivative_;
    const bool saturating_high = desired >= high && error > 0.0;
    const bool saturating_low = desired <= 0.0 && error < 0.0;
    if (saturating_high || saturating_low) {
        desired = drive_feedforward_pwm_ + drive_kp_ * error + drive_ki_ * drive_integral_ -
            drive_kd_ * drive_rate_derivative_;
    } else {
        drive_integral_ = next_integral;
    }
    if (std::isnan(desired)) {
        throw std::runtime_error("invalid speed control output");
    }
    const double requested_output = std::clamp(desired, 0.0, high);
    double actual_output_value = requested_output;
    if (actual_output_value > 0.0 && actual_output_value < low) {
        actual_output_value = low;
    }
    const int actual_output = static_cast<int>(std::llround(actual_output_value));
    drive_measured_rate_ = rate;
    drive_error_ = error;
    drive_desired_pwm_ = requested_output;
    drive_saturated_ = desired <= 0.0 || desired >= high ? 1 : 0;
    drive_output_pwm_ = actual_output;
    write_pwm_locked(drive_output_pwm_ == 0 ? PwmOutput::coast : PwmOutput::motor,
                     drive_direction_ * drive_output_pwm_);
}

CommandStats ChassisDaemon::record_command(long long command_us)
{
    std::lock_guard<std::mutex> lock(runtime_mutex_);
    ++command_count_;
    max_command_us_ = std::max(max_command_us_, command_us);
    return CommandStats {command_count_, max_command_us_};
}

void ChassisDaemon::set_target_encoder_rate_locked(double target_rate, const ChassisConfig& config)
{
    if (std::abs(target_rate) < 1.0) {
        disable_speed_control_locked("idle");
        write_pwm_locked(PwmOutput::motor, 0);
        return;
    }

    if (drive_control_active_ && std::abs(drive_target_rate_ - target_rate) < 0.001) {
        return;
    }

    const double target = std::abs(target_rate);
    const int motor_direction = target_rate > 0.0 ? 1 : -1;
    const int count_sign = target_rate > 0.0 ?
        config.drive_pid.forward_count_sign : config.drive_pid.reverse_count_sign;
    const int deadband_pwm = target_rate > 0.0 ?
        config.drive_pid.forward_deadband_pwm : config.drive_pid.reverse_deadband_pwm;
    const double first_average = std::clamp(
        config.drive_pid.feedforward_pwm, 0.0, static_cast<double>(config.drive_pid.max_pwm));
    double first_output = first_average;
    if (first_output > 0.0 && first_output < static_cast<double>(deadband_pwm)) {
        first_output = static_cast<double>(deadband_pwm);
    }
    const int first_raw = motor_direction * static_cast<int>(std::llround(first_output));
    drive_control_active_ = true;
    drive_target_rate_ = target_rate;
    drive_integral_ = 0.0;
    drive_feedforward_pwm_ = config.drive_pid.feedforward_pwm;
    drive_kp_ = config.drive_pid.kp;
    drive_ki_ = config.drive_pid.ki;
    drive_kd_ = config.drive_pid.kd;
    drive_previous_rate_ = 0.0;
    drive_rate_derivative_ = 0.0;
    drive_measured_rate_ = 0.0;
    drive_error_ = target;
    drive_desired_pwm_ = first_average;
    drive_direction_ = motor_direction;
    drive_count_sign_ = count_sign;
    drive_deadband_pwm_ = deadband_pwm;
    drive_max_pwm_ = config.drive_pid.max_pwm;
    drive_output_pwm_ = std::abs(first_raw);
    drive_saturated_ = 0;
    drive_rate_initialized_ = 0;
    drive_control_reason_ = "ok";
    write_pwm_locked(first_raw == 0 ? PwmOutput::coast : PwmOutput::motor, first_raw);
}

void ChassisDaemon::disable_speed_control_locked(const std::string& reason)
{
    drive_control_active_ = false;
    drive_target_rate_ = 0.0;
    drive_integral_ = 0.0;
    drive_feedforward_pwm_ = 0.0;
    drive_kp_ = 0.0;
    drive_ki_ = 0.0;
    drive_kd_ = 0.0;
    drive_previous_rate_ = 0.0;
    drive_rate_derivative_ = 0.0;
    drive_measured_rate_ = 0.0;
    drive_error_ = 0.0;
    drive_desired_pwm_ = 0.0;
    drive_output_pwm_ = 0;
    drive_direction_ = 0;
    drive_count_sign_ = 0;
    drive_deadband_pwm_ = 0;
    drive_max_pwm_ = 0;
    drive_saturated_ = 0;
    drive_rate_initialized_ = 0;
    drive_control_reason_ = reason;
    beep_until_ = {};
}

std::string ChassisDaemon::drive_speed_control_state(std::optional<DriveApplication> applied) const
{
    std::lock_guard<std::mutex> lock(drive_control_mutex_);
    const auto application = applied.value_or(drive_application_);
    std::ostringstream out;
    out << " mode=" << (drive_control_active_ ? "target_encoder_rate" : "open_pwm")
        << " drive_watchdog_armed=" << (motor_command_at_ || steering_command_at_ ? 1 : 0)
        << " drive_watchdog_timed_out=" << (drive_watchdog_timed_out_ ? 1 : 0)
        << " drive_applied_monotonic_ns=" << application.monotonic_ns
        << " drive_applied_output=" << application.output
        << " drive_speed_control_active=" << (drive_control_active_ ? 1 : 0)
        << " drive_speed_control_reason=" << drive_control_reason_
        << " target_encoder_rate=" << drive_target_rate_
        << " drive_feedforward_pwm=" << drive_feedforward_pwm_
        << " drive_kp=" << drive_kp_
        << " drive_ki=" << drive_ki_
        << " drive_kd=" << drive_kd_
        << " drive_rate_derivative=" << drive_rate_derivative_
        << " drive_measured_rate=" << drive_measured_rate_
        << " drive_error=" << drive_error_
        << " drive_integral=" << drive_integral_
        << " drive_desired_pwm=" << drive_desired_pwm_
        << " drive_output_pwm=" << drive_output_pwm_
        << " drive_deadband_pwm=" << drive_deadband_pwm_
        << " drive_max_pwm=" << drive_max_pwm_
        << " drive_saturated=" << drive_saturated_;
    return out.str();
}

void ChassisDaemon::zero_odom()
{
    odom_zero_count_ = runtime_snapshot().counter.count;
}

void ChassisDaemon::reset_counter() const
{
    write_text(counter_dir_ / "reset", "1");
}

int ChassisDaemon::steering_steer_value(double value, const ChassisConfig& config) const
{
    value = std::clamp(value, -1.0, 1.0);
    const double magnitude = std::abs(value);
    const double shaped = std::pow(magnitude, config.steering.gamma);
    const double output = value >= 0.0 ? shaped : -shaped;
    const double directed = config.steering.direction_revert ? -output : output;
    return static_cast<int>(std::llround(directed * 255.0));
}

double ChassisDaemon::steering_command_value(int steer) const
{
    steer = std::clamp(steer, -255, 255);
    const auto config = config_snapshot();
    if (config.steering.direction_revert) {
        steer = -steer;
    }
    const double magnitude = std::abs(static_cast<double>(steer)) / 255.0;
    const double shaped = magnitude > 0.0 ? std::pow(magnitude, 1.0 / config.steering.gamma) : 0.0;
    return steer >= 0 ? shaped : -shaped;
}

void ChassisDaemon::write_pwm_locked(PwmOutput output, int value)
{
    const char* name = "stop";
    const char* attribute = "stop";
    if (output == PwmOutput::steer) {
        name = "steer";
        attribute = "steer";
    } else if (output == PwmOutput::motor || output == PwmOutput::coast) {
        name = "motor";
        attribute = "motor_pwm";
        if (output == PwmOutput::coast && std::filesystem::exists(pwm_dir_ / "motor_coast")) {
            attribute = "motor_coast";
        }
    }
    write_text(pwm_dir_ / attribute, std::to_string(value));
    drive_application_ = {monotonic_time_ns(), name};
}

void ChassisDaemon::write_text(const std::filesystem::path& path, const std::string& value) const
{
    std::ofstream output(path);
    if (!output) {
        throw std::runtime_error("cannot write " + path.string());
    }
    output << value << '\n';
    output.close();
    if (!output) {
        throw std::runtime_error("failed write " + path.string());
    }
}
