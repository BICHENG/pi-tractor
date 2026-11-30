#include <linux/gpio.h>
#include <linux/gpio/consumer.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/kobject.h>
#include <linux/module.h>
#include <linux/spinlock.h>
#include <linux/sysfs.h>

static int a_gpio = -1;
static int b_gpio = -1;
static int power_gpio = -1;

module_param(a_gpio, int, 0444);
MODULE_PARM_DESC(a_gpio, "GPIO number for encoder A");
module_param(b_gpio, int, 0444);
MODULE_PARM_DESC(b_gpio, "GPIO number for encoder B");
module_param(power_gpio, int, 0444);
MODULE_PARM_DESC(power_gpio, "GPIO number for encoder power/enable");

static int a_irq;
static int b_irq;
static s64 count;
static u64 a_edges;
static u64 b_edges;
static int direction;
static u64 invalid_transitions;
static int last_state;
static u64 last_edge_ns;
static DEFINE_SPINLOCK(counter_lock);
static struct kobject *counter_kobj;

static const s8 qdec[16] = {
	0, -1, 1, 0,
	1, 0, 0, -1,
	-1, 0, 0, 1,
	0, 1, -1, 0,
};

static int read_state(void)
{
	return (gpio_get_value(a_gpio) << 1) | gpio_get_value(b_gpio);
}

static irqreturn_t encoder_irq(int irq, void *data)
{
	bool is_a = irq == a_irq;
	int state;
	int delta;
	int idx;
	u64 edge_ns;

	edge_ns = ktime_get_ns();
	state = read_state();

	spin_lock(&counter_lock);
	if (is_a)
		a_edges++;
	else
		b_edges++;
	last_edge_ns = edge_ns;

	idx = (last_state << 2) | state;
	delta = qdec[idx];
	if (delta) {
		count += delta;
		direction = delta;
	} else if (state != last_state) {
		invalid_transitions++;
	}
	last_state = state;
	spin_unlock(&counter_lock);

	return IRQ_HANDLED;
}

static ssize_t count_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	unsigned long flags;
	s64 value;

	spin_lock_irqsave(&counter_lock, flags);
	value = count;
	spin_unlock_irqrestore(&counter_lock, flags);

	return sysfs_emit(buf, "%lld\n", (long long)value);
}

static ssize_t direction_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	unsigned long flags;
	int value;

	spin_lock_irqsave(&counter_lock, flags);
	value = direction;
	spin_unlock_irqrestore(&counter_lock, flags);

	return sysfs_emit(buf, "%d\n", value);
}

static ssize_t invalid_transitions_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	unsigned long flags;
	u64 value;

	spin_lock_irqsave(&counter_lock, flags);
	value = invalid_transitions;
	spin_unlock_irqrestore(&counter_lock, flags);

	return sysfs_emit(buf, "%llu\n", (unsigned long long)value);
}

static ssize_t last_state_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	unsigned long flags;
	int value;

	spin_lock_irqsave(&counter_lock, flags);
	value = last_state;
	spin_unlock_irqrestore(&counter_lock, flags);

	return sysfs_emit(buf, "%d\n", value);
}

static ssize_t a_edges_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	unsigned long flags;
	u64 value;

	spin_lock_irqsave(&counter_lock, flags);
	value = a_edges;
	spin_unlock_irqrestore(&counter_lock, flags);

	return sysfs_emit(buf, "%llu\n", (unsigned long long)value);
}

static ssize_t b_edges_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	unsigned long flags;
	u64 value;

	spin_lock_irqsave(&counter_lock, flags);
	value = b_edges;
	spin_unlock_irqrestore(&counter_lock, flags);

	return sysfs_emit(buf, "%llu\n", (unsigned long long)value);
}

static ssize_t last_edge_ns_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	unsigned long flags;
	u64 value;

	spin_lock_irqsave(&counter_lock, flags);
	value = last_edge_ns;
	spin_unlock_irqrestore(&counter_lock, flags);

	return sysfs_emit(buf, "%llu\n", (unsigned long long)value);
}

static ssize_t snapshot_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	unsigned long flags;
	s64 count_value;
	u64 a_value;
	u64 b_value;
	u64 last_edge_value;
	int direction_value;
	u64 invalid_value;
	int last_state_value;
	int power_value;

	spin_lock_irqsave(&counter_lock, flags);
	count_value = count;
	a_value = a_edges;
	b_value = b_edges;
	direction_value = direction;
	invalid_value = invalid_transitions;
	last_state_value = last_state;
	last_edge_value = last_edge_ns;
	spin_unlock_irqrestore(&counter_lock, flags);
	power_value = gpio_get_value(power_gpio);

	return sysfs_emit(buf,
			  "count=%lld direction=%d invalid_transitions=%llu last_state=%d a_edges=%llu b_edges=%llu last_edge_ns=%llu power_gpio=%d power_value=%d\n",
			  (long long)count_value, direction_value, (unsigned long long)invalid_value, last_state_value,
			  (unsigned long long)a_value, (unsigned long long)b_value,
			  (unsigned long long)last_edge_value, power_gpio, power_value);
}

static ssize_t reset_store(struct kobject *kobj, struct kobj_attribute *attr,
			   const char *buf, size_t len)
{
	unsigned long flags;
	int value;
	int state;
	int ret;

	ret = kstrtoint(buf, 0, &value);
	if (ret)
		return ret;
	if (!value)
		return len;

	state = read_state();
	spin_lock_irqsave(&counter_lock, flags);
	count = 0;
	a_edges = 0;
	b_edges = 0;
	direction = 0;
	invalid_transitions = 0;
	last_state = state;
	last_edge_ns = 0;
	spin_unlock_irqrestore(&counter_lock, flags);

	return len;
}

static struct kobj_attribute count_attr = __ATTR_RO(count);
static struct kobj_attribute a_edges_attr = __ATTR_RO(a_edges);
static struct kobj_attribute b_edges_attr = __ATTR_RO(b_edges);
static struct kobj_attribute direction_attr = __ATTR_RO(direction);
static struct kobj_attribute invalid_transitions_attr = __ATTR_RO(invalid_transitions);
static struct kobj_attribute last_state_attr = __ATTR_RO(last_state);
static struct kobj_attribute last_edge_ns_attr = __ATTR_RO(last_edge_ns);
static struct kobj_attribute snapshot_attr = __ATTR_RO(snapshot);
static struct kobj_attribute reset_attr = __ATTR_WO(reset);

static struct attribute *counter_attrs[] = {
	&count_attr.attr,
	&a_edges_attr.attr,
	&b_edges_attr.attr,
	&direction_attr.attr,
	&invalid_transitions_attr.attr,
	&last_state_attr.attr,
	&last_edge_ns_attr.attr,
	&snapshot_attr.attr,
	&reset_attr.attr,
	NULL,
};

static const struct attribute_group counter_attr_group = {
	.attrs = counter_attrs,
};

static int request_input_gpio(int gpio, const char *name)
{
	int ret;

	ret = gpio_request(gpio, name);
	if (ret)
		return ret;

	ret = gpio_direction_input(gpio);
	if (ret) {
		gpio_free(gpio);
		return ret;
	}

	return 0;
}

static int request_power_gpio(void)
{
	int ret;

	ret = gpio_request(power_gpio, "a733-enc-power");
	if (ret)
		return ret;
	ret = gpio_direction_output(power_gpio, 1);
	if (ret) {
		gpio_free(power_gpio);
		return ret;
	}
	return 0;
}

static int __init counter_init(void)
{
	int ret;

	if (a_gpio < 0 || b_gpio < 0 || power_gpio < 0)
		return -EINVAL;

	ret = request_input_gpio(a_gpio, "a733-enc-a");
	if (ret)
		return ret;

	ret = request_input_gpio(b_gpio, "a733-enc-b");
	if (ret)
		goto free_a_gpio;

	ret = request_power_gpio();
	if (ret)
		goto free_b_gpio;

	a_irq = gpio_to_irq(a_gpio);
	if (a_irq < 0) {
		ret = a_irq;
		goto free_power_gpio;
	}

	b_irq = gpio_to_irq(b_gpio);
	if (b_irq < 0) {
		ret = b_irq;
		goto free_power_gpio;
	}

	last_state = read_state();

	ret = request_irq(a_irq, encoder_irq, IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING,
			  "a733-enc-a", &count);
	if (ret)
		goto free_power_gpio;

	ret = request_irq(b_irq, encoder_irq, IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING,
			  "a733-enc-b", &count);
	if (ret)
		goto free_a_irq;

	counter_kobj = kobject_create_and_add("a733_chassis_counter", kernel_kobj);
	if (!counter_kobj) {
		ret = -ENOMEM;
		goto free_b_irq;
	}

	ret = sysfs_create_group(counter_kobj, &counter_attr_group);
	if (ret)
		goto put_kobj;

	pr_info("a733_chassis_counter loaded: a_gpio=%d b_gpio=%d power_gpio=%d a_irq=%d b_irq=%d\n",
		a_gpio, b_gpio, power_gpio, a_irq, b_irq);
	return 0;

put_kobj:
	kobject_put(counter_kobj);
free_b_irq:
	free_irq(b_irq, &count);
free_a_irq:
	free_irq(a_irq, &count);
free_power_gpio:
	gpio_set_value(power_gpio, 0);
	gpio_free(power_gpio);
free_b_gpio:
	gpio_free(b_gpio);
free_a_gpio:
	gpio_free(a_gpio);
	return ret;
}

static void __exit counter_exit(void)
{
	if (counter_kobj) {
		sysfs_remove_group(counter_kobj, &counter_attr_group);
		kobject_put(counter_kobj);
	}
	free_irq(b_irq, &count);
	free_irq(a_irq, &count);
	gpio_set_value(power_gpio, 0);
	gpio_free(power_gpio);
	gpio_free(b_gpio);
	gpio_free(a_gpio);
	pr_info("a733_chassis_counter unloaded\n");
}

module_init(counter_init);
module_exit(counter_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("futureeng");
MODULE_DESCRIPTION("Minimal A733 chassis quadrature counter");
