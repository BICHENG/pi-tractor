#include <linux/init.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/kobject.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pwm.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>

static int motor_forward_channel = -1;
static int motor_reverse_channel = -1;
static int motor_hz = -1;
static int servo_channel = -1;
static int servo_hz = -1;
static int servo_min_us = -1;
static int servo_center_us = -1;
static int servo_max_us = -1;
static int servo_left_limit = -1;
static int servo_right_limit = -1;
static int command_timeout_ms = -1;
static const int check_period_ms = 50;
static const unsigned int brake_ms = 900;

module_param(motor_forward_channel, int, 0444);
MODULE_PARM_DESC(motor_forward_channel, "Motor forward PWM channel");
module_param(motor_reverse_channel, int, 0444);
MODULE_PARM_DESC(motor_reverse_channel, "Motor reverse PWM channel");
module_param(motor_hz, int, 0444);
MODULE_PARM_DESC(motor_hz, "Motor PWM frequency");
module_param(servo_channel, int, 0444);
MODULE_PARM_DESC(servo_channel, "Servo PWM channel");
module_param(servo_hz, int, 0444);
MODULE_PARM_DESC(servo_hz, "Servo PWM frequency");
module_param(servo_min_us, int, 0444);
MODULE_PARM_DESC(servo_min_us, "Servo minimum high pulse width");
module_param(servo_center_us, int, 0444);
MODULE_PARM_DESC(servo_center_us, "Servo center high pulse width");
module_param(servo_max_us, int, 0444);
MODULE_PARM_DESC(servo_max_us, "Servo maximum high pulse width");
module_param(servo_left_limit, int, 0444);
MODULE_PARM_DESC(servo_left_limit, "Required servo left travel limit in steer units, 0..255");
module_param(servo_right_limit, int, 0444);
MODULE_PARM_DESC(servo_right_limit, "Required servo right travel limit in steer units, 0..255");
module_param(command_timeout_ms, int, 0444);
MODULE_PARM_DESC(command_timeout_ms, "Milliseconds before safe stop without a command");

static struct pwm_device *motor_forward_pwm_dev;
static struct pwm_device *motor_reverse_pwm_dev;
static struct pwm_device *servo_pwm_dev;
static struct kobject *pwm_kobj;
static DEFINE_MUTEX(chassis_lock);
static struct delayed_work timeout_work;
static struct delayed_work brake_work;
static unsigned long brake_until;

static int motor_value;
static int last_driven_direction;
static int servo_value_us;
static int steer_value;
static int motor_direction;
static bool motor_enabled;
static bool servo_enabled;
static bool timed_out;
static u64 last_cmd_ns;
static u64 motor_period_ns;
static u64 motor_duty_ns;
static u64 servo_period_ns;
static u64 servo_duty_ns;

static u64 hz_to_period_ns(int hz)
{
	if (hz <= 0)
		return 0;
	return DIV_ROUND_CLOSEST_ULL(NSEC_PER_SEC, hz);
}

static int clamp_motor(int value)
{
	if (value > 255)
		return 255;
	if (value < -255)
		return -255;
	return value;
}

static int clamp_steer(int value)
{
	if (value > 255)
		return 255;
	if (value < -255)
		return -255;
	return value;
}

static int clamp_steer_limit(int value)
{
	if (value < 0)
		return 0;
	if (value > 255)
		return 255;
	return value;
}

static int clamp_servo_us(int value)
{
	if (value < servo_min_us)
		return servo_min_us;
	if (value > servo_max_us)
		return servo_max_us;
	return value;
}

static int steer_to_servo_us(int value)
{
	int magnitude;
	int limit;
	int span;
	int offset;

	value = clamp_steer(value);
	if (!value)
		return servo_center_us;

	magnitude = value < 0 ? -value : value;
	limit = value < 0 ? clamp_steer_limit(servo_left_limit) : clamp_steer_limit(servo_right_limit);
	magnitude = magnitude > limit ? limit : magnitude;
	span = value < 0 ? servo_center_us - servo_min_us : servo_max_us - servo_center_us;
	offset = DIV_ROUND_CLOSEST(span * magnitude, 255);
	return value < 0 ? servo_center_us - offset : servo_center_us + offset;
}

static int apply_pwm(struct pwm_device *pwm, u64 period_ns, u64 duty_ns, bool enabled)
{
	struct pwm_state state;

	if (!pwm || !period_ns)
		return -EINVAL;

	pwm_get_state(pwm, &state);
	state.period = period_ns;
	state.duty_cycle = duty_ns > period_ns ? period_ns : duty_ns;
	state.polarity = PWM_POLARITY_NORMAL;
	state.enabled = enabled;
	state.usage_power = false;
	return pwm_apply_might_sleep(pwm, &state);
}

static int apply_motor_pwms(u64 forward_duty_ns, bool forward_enabled,
			    u64 reverse_duty_ns, bool reverse_enabled)
{
	int ret;
	int reverse_ret;

	ret = apply_pwm(motor_forward_pwm_dev, motor_period_ns, forward_duty_ns, forward_enabled);
	reverse_ret = apply_pwm(motor_reverse_pwm_dev, motor_period_ns, reverse_duty_ns, reverse_enabled);
	return ret ? ret : reverse_ret;
}

static void clear_motor_command_locked(void)
{
	motor_value = 0;
	motor_direction = 0;
	motor_duty_ns = 0;
	motor_enabled = false;
}

static int motor_coast_locked(void)
{
	clear_motor_command_locked();
	return apply_motor_pwms(0, true, 0, true);
}

static int motor_standby_locked(void)
{
	brake_until = 0;
	last_driven_direction = 0;
	return motor_coast_locked();
}

static void brake_worker(struct work_struct *work)
{
	mutex_lock(&chassis_lock);
	if (brake_until && time_after_eq(jiffies, brake_until)) {
		if (motor_standby_locked())
			pr_err_ratelimited("a733_chassis_pwm: failed to release motor brake\n");
	}
	mutex_unlock(&chassis_lock);
}

static int apply_motor_locked(int value)
{
	struct pwm_device *driven;
	struct pwm_device *other;
	int magnitude;
	u64 desired_high_ns;
	int ret;

	value = clamp_motor(value);
	if (value == 0) {
		if (brake_until)
			return 0;
		if (!last_driven_direction)
			return motor_standby_locked();

		/* Raise the driven input first so the bridge enters brake from the same direction. */
		driven = last_driven_direction > 0 ? motor_forward_pwm_dev : motor_reverse_pwm_dev;
		other = last_driven_direction > 0 ? motor_reverse_pwm_dev : motor_forward_pwm_dev;
		ret = apply_pwm(driven, motor_period_ns, motor_period_ns, true);
		if (!ret)
			ret = apply_pwm(other, motor_period_ns, motor_period_ns, true);
		if (ret) {
			motor_standby_locked();
			return ret;
		}
		clear_motor_command_locked();
		brake_until = jiffies + msecs_to_jiffies(brake_ms);
		mod_delayed_work(system_wq, &brake_work, msecs_to_jiffies(brake_ms));
		return 0;
	}

	ret = motor_standby_locked();
	if (ret)
		return ret;

	magnitude = value < 0 ? -value : value;
	desired_high_ns = DIV_ROUND_CLOSEST_ULL(motor_period_ns * (u64)magnitude, 255);
	motor_duty_ns = desired_high_ns > motor_period_ns ? motor_period_ns : desired_high_ns;
	ret = value > 0 ?
		apply_motor_pwms(motor_duty_ns, true, 0, true) :
		apply_motor_pwms(0, true, motor_duty_ns, true);
	if (ret) {
		motor_standby_locked();
		return ret;
	}

	motor_value = value;
	motor_direction = value > 0 ? 1 : -1;
	last_driven_direction = motor_direction;
	motor_enabled = true;
	return 0;
}

static int apply_servo_locked(int pulse_us)
{
	u64 desired_high_ns;
	int ret;

	pulse_us = clamp_servo_us(pulse_us);
	desired_high_ns = (u64)pulse_us * 1000ULL;
	servo_duty_ns = desired_high_ns > servo_period_ns ? servo_period_ns : desired_high_ns;
	ret = apply_pwm(servo_pwm_dev, servo_period_ns, servo_duty_ns, true);
	if (ret)
		return ret;

	servo_value_us = pulse_us;
	servo_enabled = true;
	return 0;
}

static int apply_steer_locked(int value)
{
	int ret;

	value = clamp_steer(value);
	ret = apply_servo_locked(steer_to_servo_us(value));
	if (ret)
		return ret;

	steer_value = value;
	return 0;
}

static int apply_safe_locked(bool timeout)
{
	int ret;
	int servo_ret;

	ret = apply_motor_locked(0);
	servo_ret = apply_steer_locked(0);
	timed_out = timeout;
	if (ret)
		return ret;
	return servo_ret;
}

static void mark_command_locked(void)
{
	last_cmd_ns = ktime_get_ns();
	timed_out = false;
}

static void timeout_worker(struct work_struct *work)
{
	u64 now;
	u64 age_ms;

	mutex_lock(&chassis_lock);
	now = ktime_get_ns();
	age_ms = last_cmd_ns ? div_u64(now - last_cmd_ns, NSEC_PER_MSEC) : 0;
	if (!timed_out && command_timeout_ms > 0 && age_ms > (u64)command_timeout_ms)
		apply_safe_locked(true);
	mutex_unlock(&chassis_lock);

	schedule_delayed_work(&timeout_work, msecs_to_jiffies(check_period_ms > 0 ? check_period_ms : 50));
}

static ssize_t motor_pwm_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	int value;

	mutex_lock(&chassis_lock);
	value = motor_value;
	mutex_unlock(&chassis_lock);
	return sysfs_emit(buf, "%d\n", value);
}

static ssize_t motor_pwm_store(struct kobject *kobj, struct kobj_attribute *attr,
			       const char *buf, size_t len)
{
	int value;
	int ret;

	ret = kstrtoint(buf, 0, &value);
	if (ret)
		return ret;

	mutex_lock(&chassis_lock);
	mark_command_locked();
	ret = apply_motor_locked(value);
	mutex_unlock(&chassis_lock);
	return ret ? ret : len;
}

static ssize_t motor_coast_store(struct kobject *kobj, struct kobj_attribute *attr,
				 const char *buf, size_t len)
{
	int value;
	int ret;

	if (kstrtoint(buf, 0, &value) || value != 0)
		return -EINVAL;
	mutex_lock(&chassis_lock);
	mark_command_locked();
	ret = brake_until ? 0 : motor_coast_locked();
	mutex_unlock(&chassis_lock);
	return ret ? ret : len;
}

static ssize_t steer_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	int value;

	mutex_lock(&chassis_lock);
	value = steer_value;
	mutex_unlock(&chassis_lock);
	return sysfs_emit(buf, "%d\n", value);
}

static ssize_t steer_store(struct kobject *kobj, struct kobj_attribute *attr,
			   const char *buf, size_t len)
{
	int value;
	int ret;

	ret = kstrtoint(buf, 0, &value);
	if (ret)
		return ret;

	mutex_lock(&chassis_lock);
	mark_command_locked();
	ret = apply_steer_locked(value);
	mutex_unlock(&chassis_lock);
	return ret ? ret : len;
}

static ssize_t servo_us_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	int value;

	mutex_lock(&chassis_lock);
	value = servo_value_us;
	mutex_unlock(&chassis_lock);
	return sysfs_emit(buf, "%d\n", value);
}

static ssize_t stop_store(struct kobject *kobj, struct kobj_attribute *attr,
			  const char *buf, size_t len)
{
	int value;
	int ret;

	ret = kstrtoint(buf, 0, &value);
	if (ret)
		return ret;
	if (!value)
		return len;

	mutex_lock(&chassis_lock);
	mark_command_locked();
	ret = apply_safe_locked(false);
	mutex_unlock(&chassis_lock);
	return ret ? ret : len;
}

static ssize_t command_timeout_ms_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%d\n", READ_ONCE(command_timeout_ms));
}

static ssize_t motor_period_ns_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%llu\n", (unsigned long long)motor_period_ns);
}

static ssize_t motor_duty_ns_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	u64 value;

	mutex_lock(&chassis_lock);
	value = motor_duty_ns;
	mutex_unlock(&chassis_lock);
	return sysfs_emit(buf, "%llu\n", (unsigned long long)value);
}

static ssize_t servo_duty_ns_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	u64 value;

	mutex_lock(&chassis_lock);
	value = servo_duty_ns;
	mutex_unlock(&chassis_lock);
	return sysfs_emit(buf, "%llu\n", (unsigned long long)value);
}

static ssize_t config_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf,
			  "motor_forward_channel=%d motor_reverse_channel=%d motor_hz=%d servo_channel=%d servo_hz=%d servo_min_us=%d servo_center_us=%d servo_max_us=%d servo_left_limit=%d servo_right_limit=%d command_timeout_ms=%d\n",
			  motor_forward_channel, motor_reverse_channel, motor_hz, servo_channel, servo_hz, servo_min_us,
			  servo_center_us, servo_max_us, clamp_steer_limit(servo_left_limit),
			  clamp_steer_limit(servo_right_limit), READ_ONCE(command_timeout_ms));
}

static ssize_t snapshot_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	u64 age_ms;
	u64 now;
	int motor;
	int servo;
	int steer;
	int direction;
	bool motor_on;
	bool servo_on;
	bool timeout;
	u64 motor_duty;
	u64 servo_duty;

	mutex_lock(&chassis_lock);
	now = ktime_get_ns();
	age_ms = last_cmd_ns ? div_u64(now - last_cmd_ns, NSEC_PER_MSEC) : 0;
	motor = motor_value;
	servo = servo_value_us;
	steer = steer_value;
	direction = motor_direction;
	motor_on = motor_enabled;
	servo_on = servo_enabled;
	timeout = timed_out;
	motor_duty = motor_duty_ns;
	servo_duty = servo_duty_ns;
	mutex_unlock(&chassis_lock);

	return sysfs_emit(buf,
			  "motor_pwm=%d motor_direction=%d motor_enable=%d motor_period_ns=%llu motor_duty_ns=%llu steer=%d servo_us=%d servo_enable=%d servo_period_ns=%llu servo_duty_ns=%llu timed_out=%d last_cmd_age_ms=%llu command_timeout_ms=%d\n",
			  motor, direction, motor_on ? 1 : 0,
			  (unsigned long long)motor_period_ns, (unsigned long long)motor_duty,
			  steer, servo, servo_on ? 1 : 0, (unsigned long long)servo_period_ns,
			  (unsigned long long)servo_duty, timeout ? 1 : 0,
			  (unsigned long long)age_ms, READ_ONCE(command_timeout_ms));
}

static struct kobj_attribute motor_pwm_attr = __ATTR_RW(motor_pwm);
static struct kobj_attribute motor_coast_attr = __ATTR_WO(motor_coast);
static struct kobj_attribute steer_attr = __ATTR_RW(steer);
static struct kobj_attribute servo_us_attr = __ATTR_RO(servo_us);
static struct kobj_attribute stop_attr = __ATTR_WO(stop);
static struct kobj_attribute command_timeout_ms_attr = __ATTR_RO(command_timeout_ms);
static struct kobj_attribute motor_period_ns_attr = __ATTR_RO(motor_period_ns);
static struct kobj_attribute motor_duty_ns_attr = __ATTR_RO(motor_duty_ns);
static struct kobj_attribute servo_duty_ns_attr = __ATTR_RO(servo_duty_ns);
static struct kobj_attribute config_attr = __ATTR_RO(config);
static struct kobj_attribute snapshot_attr = __ATTR_RO(snapshot);

static struct attribute *pwm_attrs[] = {
	&motor_pwm_attr.attr,
	&motor_coast_attr.attr,
	&steer_attr.attr,
	&servo_us_attr.attr,
	&stop_attr.attr,
	&command_timeout_ms_attr.attr,
	&motor_period_ns_attr.attr,
	&motor_duty_ns_attr.attr,
	&servo_duty_ns_attr.attr,
	&config_attr.attr,
	&snapshot_attr.attr,
	NULL,
};

static const struct attribute_group pwm_attr_group = {
	.attrs = pwm_attrs,
};

static int chassis_pwm_probe(struct platform_device *pdev)
{
	int ret;

	if (motor_forward_channel < 0 || motor_reverse_channel < 0 || servo_channel < 0 ||
	    motor_hz <= 0 || servo_hz <= 0)
		return -EINVAL;
	if (motor_forward_channel == motor_reverse_channel ||
	    motor_forward_channel == servo_channel ||
	    motor_reverse_channel == servo_channel)
		return -EINVAL;
	if (command_timeout_ms < 50 || command_timeout_ms > 10000)
		return -EINVAL;
	if (servo_min_us <= 0 || servo_center_us <= 0 || servo_max_us <= 0 ||
	    servo_min_us > servo_center_us || servo_center_us > servo_max_us)
		return -EINVAL;
	if (servo_left_limit < 0 || servo_left_limit > 255 ||
	    servo_right_limit < 0 || servo_right_limit > 255)
		return -EINVAL;

	motor_period_ns = hz_to_period_ns(motor_hz);
	servo_period_ns = hz_to_period_ns(servo_hz);
	servo_value_us = servo_center_us;
	steer_value = 0;

	motor_forward_pwm_dev = devm_pwm_get(&pdev->dev, "motor_forward");
	if (IS_ERR(motor_forward_pwm_dev)) {
		ret = PTR_ERR(motor_forward_pwm_dev);
		motor_forward_pwm_dev = NULL;
		return ret;
	}
	motor_reverse_pwm_dev = devm_pwm_get(&pdev->dev, "motor_reverse");
	if (IS_ERR(motor_reverse_pwm_dev)) {
		ret = PTR_ERR(motor_reverse_pwm_dev);
		motor_reverse_pwm_dev = NULL;
		return ret;
	}
	servo_pwm_dev = devm_pwm_get(&pdev->dev, "servo");
	if (IS_ERR(servo_pwm_dev)) {
		ret = PTR_ERR(servo_pwm_dev);
		servo_pwm_dev = NULL;
		return ret;
	}

	INIT_DELAYED_WORK(&timeout_work, timeout_worker);
	INIT_DELAYED_WORK(&brake_work, brake_worker);
	last_cmd_ns = ktime_get_ns();
	ret = apply_safe_locked(false);
	if (ret)
		return ret;

	pwm_kobj = kobject_create_and_add("a733_chassis_pwm", kernel_kobj);
	if (!pwm_kobj) {
		ret = -ENOMEM;
		return ret;
	}

	ret = sysfs_create_group(pwm_kobj, &pwm_attr_group);
	if (ret)
		goto put_kobj;

	schedule_delayed_work(&timeout_work, msecs_to_jiffies(check_period_ms > 0 ? check_period_ms : 50));
	platform_set_drvdata(pdev, pwm_kobj);
	pr_info("a733_chassis_pwm loaded: motor_forward_channel=%d motor_reverse_channel=%d servo_channel=%d timeout_ms=%d\n",
		motor_forward_channel, motor_reverse_channel, servo_channel, command_timeout_ms);
	return 0;

put_kobj:
	kobject_put(pwm_kobj);
	pwm_kobj = NULL;
	return ret;
}

static void chassis_pwm_remove(struct platform_device *pdev)
{
	if (pwm_kobj) {
		sysfs_remove_group(pwm_kobj, &pwm_attr_group);
		kobject_put(pwm_kobj);
		pwm_kobj = NULL;
	}
	cancel_delayed_work_sync(&timeout_work);
	cancel_delayed_work_sync(&brake_work);
	mutex_lock(&chassis_lock);
	motor_standby_locked();
	apply_steer_locked(0);
	mutex_unlock(&chassis_lock);
	pr_info("a733_chassis_pwm unloaded\n");
}

static const struct of_device_id chassis_pwm_of_match[] = {
	{ .compatible = "futureeng,a733-chassis-pwm" },
	{ }
};
MODULE_DEVICE_TABLE(of, chassis_pwm_of_match);

static struct platform_driver chassis_pwm_driver = {
	.probe = chassis_pwm_probe,
	.remove_new = chassis_pwm_remove,
	.driver = {
		.name = "a733_chassis_pwm",
		.of_match_table = chassis_pwm_of_match,
	},
};

module_platform_driver(chassis_pwm_driver);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("futureeng");
MODULE_DESCRIPTION("A733 chassis PWM safety owner");
