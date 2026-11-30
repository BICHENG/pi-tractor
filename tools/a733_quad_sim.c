#include <errno.h>
#include <fcntl.h>
#include <linux/gpio.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

static void die(const char *message)
{
	perror(message);
	exit(1);
}

static long parse_long(const char *value, const char *name)
{
	char *end = NULL;
	long parsed = strtol(value, &end, 10);
	if (!value[0] || *end) {
		fprintf(stderr, "invalid %s: %s\n", name, value);
		exit(2);
	}
	return parsed;
}

static long long monotonic_raw_ns(void)
{
	struct timespec ts;

	if (clock_gettime(CLOCK_MONOTONIC_RAW, &ts) < 0)
		die("clock_gettime");
	return (long long)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

static void delay(long delay_us, bool busy_wait)
{
	long long until;

	if (!delay_us)
		return;
	if (!busy_wait) {
		usleep((useconds_t)delay_us);
		return;
	}

	until = monotonic_raw_ns() + delay_us * 1000LL;
	while (monotonic_raw_ns() < until)
		;
}

int main(int argc, char **argv)
{
	const char *chip = "/dev/gpiochip0";
	unsigned int a_line = 99;
	unsigned int b_line = 100;
	long cycles = 20;
	long delay_us = 1000;
	bool reverse = false;
	bool busy_wait = false;
	int fd;
	struct gpiohandle_request req;
	struct gpiohandle_data data;
	static const int forward[][2] = {
		{1, 0}, {1, 1}, {0, 1}, {0, 0},
	};
	static const int backward[][2] = {
		{0, 1}, {1, 1}, {1, 0}, {0, 0},
	};
	const int (*seq)[2] = forward;

	for (int i = 1; i < argc; i++) {
		if (!strcmp(argv[i], "--chip") && i + 1 < argc) {
			chip = argv[++i];
		} else if (!strcmp(argv[i], "--a-line") && i + 1 < argc) {
			a_line = (unsigned int)parse_long(argv[++i], "a-line");
		} else if (!strcmp(argv[i], "--b-line") && i + 1 < argc) {
			b_line = (unsigned int)parse_long(argv[++i], "b-line");
		} else if (!strcmp(argv[i], "--cycles") && i + 1 < argc) {
			cycles = parse_long(argv[++i], "cycles");
		} else if (!strcmp(argv[i], "--delay-us") && i + 1 < argc) {
			delay_us = parse_long(argv[++i], "delay-us");
		} else if (!strcmp(argv[i], "--busy-wait")) {
			busy_wait = true;
		} else if (!strcmp(argv[i], "--reverse")) {
			reverse = true;
		} else {
			fprintf(stderr, "usage: %s [--chip /dev/gpiochip0] [--a-line 99] [--b-line 100] [--cycles N] [--delay-us US] [--busy-wait] [--reverse]\n", argv[0]);
			return 2;
		}
	}

	if (cycles <= 0 || delay_us < 0) {
		fprintf(stderr, "cycles must be > 0 and delay-us must be >= 0\n");
		return 2;
	}

	if (reverse)
		seq = backward;

	fd = open(chip, O_RDONLY | O_CLOEXEC);
	if (fd < 0)
		die("open gpiochip");

	memset(&req, 0, sizeof(req));
	req.lineoffsets[0] = a_line;
	req.lineoffsets[1] = b_line;
	req.lines = 2;
	req.flags = GPIOHANDLE_REQUEST_OUTPUT;
	req.default_values[0] = 0;
	req.default_values[1] = 0;
	snprintf(req.consumer_label, sizeof(req.consumer_label), "a733-quad-sim");

	if (ioctl(fd, GPIO_GET_LINEHANDLE_IOCTL, &req) < 0)
		die("GPIO_GET_LINEHANDLE_IOCTL");

	memset(&data, 0, sizeof(data));
	if (ioctl(req.fd, GPIOHANDLE_SET_LINE_VALUES_IOCTL, &data) < 0)
		die("set initial values");
	delay(delay_us, busy_wait);

	for (long c = 0; c < cycles; c++) {
		for (int s = 0; s < 4; s++) {
			data.values[0] = seq[s][0];
			data.values[1] = seq[s][1];
			if (ioctl(req.fd, GPIOHANDLE_SET_LINE_VALUES_IOCTL, &data) < 0)
				die("set line values");
			delay(delay_us, busy_wait);
		}
	}

	data.values[0] = 0;
	data.values[1] = 0;
	if (ioctl(req.fd, GPIOHANDLE_SET_LINE_VALUES_IOCTL, &data) < 0)
		die("set final values");

	close(req.fd);
	close(fd);
	printf("cycles=%ld transitions=%ld expected_delta=%ld direction=%s\n",
	       cycles, cycles * 4, reverse ? -(cycles * 4) : cycles * 4,
	       reverse ? "reverse" : "forward");
	return 0;
}
