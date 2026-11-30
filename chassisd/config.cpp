#include "config.h"

#include <cctype>
#include <cmath>
#include <fstream>
#include <stdexcept>
#include <string>
#include <unordered_map>

namespace {

using Section = std::unordered_map<std::string, std::string>;
using Ini = std::unordered_map<std::string, Section>;

std::string trim(std::string value)
{
    auto begin = value.begin();
    while (begin != value.end() && std::isspace(static_cast<unsigned char>(*begin))) {
        ++begin;
    }
    auto end = value.end();
    while (end != begin && std::isspace(static_cast<unsigned char>(*(end - 1)))) {
        --end;
    }
    return std::string(begin, end);
}

Ini read_ini(const std::filesystem::path& path)
{
    std::ifstream input(path);
    if (!input) {
        throw std::runtime_error("cannot open config: " + path.string());
    }

    Ini ini;
    std::string section;
    std::string line;
    while (std::getline(input, line)) {
        const auto comment = line.find_first_of("#;");
        if (comment != std::string::npos) {
            line.erase(comment);
        }
        line = trim(line);
        if (line.empty()) {
            continue;
        }
        if (line.front() == '[' && line.back() == ']') {
            section = trim(line.substr(1, line.size() - 2));
            continue;
        }
        const auto equals = line.find('=');
        if (equals == std::string::npos || section.empty()) {
            continue;
        }
        ini[section][trim(line.substr(0, equals))] = trim(line.substr(equals + 1));
    }
    return ini;
}

std::string get_string(const Ini& ini, const std::string& section, const std::string& key)
{
    const auto section_it = ini.find(section);
    if (section_it == ini.end()) {
        throw std::runtime_error("missing config section: " + section);
    }
    const auto value_it = section_it->second.find(key);
    if (value_it == section_it->second.end()) {
        throw std::runtime_error("missing config value: " + section + "." + key);
    }
    return value_it->second;
}

double get_double(const Ini& ini, const std::string& section, const std::string& key)
{
    return std::stod(get_string(ini, section, key));
}

int get_int(const Ini& ini, const std::string& section, const std::string& key)
{
    return std::stoi(get_string(ini, section, key));
}

bool get_bool(const Ini& ini, const std::string& section, const std::string& key)
{
    auto value = get_string(ini, section, key);
    for (char& c : value) {
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    if (value == "1" || value == "true" || value == "yes" || value == "on") {
        return true;
    }
    if (value == "0" || value == "false" || value == "no" || value == "off") {
        return false;
    }
    throw std::runtime_error("invalid bool config value: " + section + "." + key);
}

}  // namespace

ChassisConfig load_config(const std::filesystem::path& path)
{
    const auto ini = read_ini(path);
    ChassisConfig config;

    config.service_hz = get_double(ini, "service", "hz");
    const auto safety = ini.find("safety");
    if (safety != ini.end() && safety->second.count("control_timeout_ms")) {
        const auto& value = safety->second.at("control_timeout_ms");
        size_t consumed = 0;
        config.control_timeout_ms = std::stoi(value, &consumed);
        if (consumed != value.size()) {
            throw std::runtime_error("invalid safety.control_timeout_ms");
        }
    }

    config.steering.gamma = get_double(ini, "pwm.steering", "steering_gamma");
    config.steering.direction_revert = get_bool(ini, "pwm.steering", "steering_direction_revert");

    config.drive_pid.feedforward_pwm = get_double(ini, "drive.pid", "feedforward_pwm");
    config.drive_pid.kp = get_double(ini, "drive.pid", "kp");
    config.drive_pid.ki = get_double(ini, "drive.pid", "ki");
    config.drive_pid.kd = get_double(ini, "drive.pid", "kd");
    config.drive_pid.forward_count_sign = get_int(ini, "drive.pid", "forward_count_sign");
    config.drive_pid.reverse_count_sign = get_int(ini, "drive.pid", "reverse_count_sign");
    config.drive_pid.forward_deadband_pwm = get_int(ini, "drive.pid", "forward_deadband_pwm");
    config.drive_pid.reverse_deadband_pwm = get_int(ini, "drive.pid", "reverse_deadband_pwm");
    config.drive_pid.max_pwm = get_int(ini, "drive.pid", "max_pwm");

    config.aux.button_line = get_int(ini, "aux", "button_line");
    config.aux.sensor_line = get_int(ini, "aux", "sensor_line");
    config.aux.button_debounce_ms = get_int(ini, "aux", "button_debounce_ms");
    config.aux.button_long_ms = get_int(ini, "aux", "button_long_ms");
    config.aux.button_reset_ms = get_int(ini, "aux", "button_reset_ms");
    config.aux.sensor_debounce_ms = get_int(ini, "aux", "sensor_debounce_ms");
    config.aux.sensor_target_count = get_int(ini, "aux", "sensor_target_count");
    config.aux.sensor_stop_delay_ms = get_int(ini, "aux", "sensor_stop_delay_ms");

    config.counts_per_mm = get_double(ini, "odometry", "counts_per_mm");
    validate_config(config);
    return config;
}

void validate_config(const ChassisConfig& config)
{
    if (!std::isfinite(config.service_hz) || config.service_hz <= 0.0) {
        throw std::runtime_error("service hz must be > 0");
    }
    if (config.control_timeout_ms < 50 || config.control_timeout_ms > 10000) {
        throw std::runtime_error("safety.control_timeout_ms must be between 50 and 10000");
    }
    if (!std::isfinite(config.steering.gamma) || config.steering.gamma <= 0.0 || config.steering.gamma > 5.0) {
        throw std::runtime_error("steering gamma must be > 0 and <= 5");
    }
    if (!std::isfinite(config.drive_pid.feedforward_pwm) ||
        config.drive_pid.feedforward_pwm < 0.0 ||
        config.drive_pid.feedforward_pwm > 255.0) {
        throw std::runtime_error("drive.pid.feedforward_pwm must be between 0 and 255");
    }
    if (!std::isfinite(config.drive_pid.kp) || !std::isfinite(config.drive_pid.ki) ||
        !std::isfinite(config.drive_pid.kd) ||
        config.drive_pid.kp < 0.0 || config.drive_pid.ki < 0.0 || config.drive_pid.kd < 0.0) {
        throw std::runtime_error("drive.pid values must be >= 0");
    }
    if ((config.drive_pid.forward_count_sign != 1 && config.drive_pid.forward_count_sign != -1) ||
        (config.drive_pid.reverse_count_sign != 1 && config.drive_pid.reverse_count_sign != -1)) {
        throw std::runtime_error("drive.pid count signs must be -1 or 1");
    }
    if (config.drive_pid.max_pwm < 1 || config.drive_pid.max_pwm > 255) {
        throw std::runtime_error("drive.pid.max_pwm must be between 1 and 255");
    }
    if (config.drive_pid.forward_deadband_pwm < 0 ||
        config.drive_pid.reverse_deadband_pwm < 0 ||
        config.drive_pid.forward_deadband_pwm > config.drive_pid.max_pwm ||
        config.drive_pid.reverse_deadband_pwm > config.drive_pid.max_pwm) {
        throw std::runtime_error("drive.pid deadband pwm must be between 0 and max_pwm");
    }
    if (config.aux.button_line < 0 || config.aux.sensor_line < 0 ||
        config.aux.button_line == config.aux.sensor_line) {
        throw std::runtime_error("aux lines must be different and >= 0");
    }
    if (config.aux.button_debounce_ms < 1 ||
        config.aux.button_debounce_ms >= 500 ||
        config.aux.button_long_ms < 500 ||
        config.aux.button_reset_ms <= config.aux.button_long_ms ||
        config.aux.sensor_debounce_ms < 1 ||
        config.aux.sensor_target_count < 1 ||
        config.aux.sensor_stop_delay_ms < 0) {
        throw std::runtime_error("aux timing values are invalid");
    }
}
