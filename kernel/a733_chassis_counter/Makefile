obj-m += a733_chassis_counter.o
KDIR ?= /root/src/linux-orangepi

all:
	$(MAKE) -C $(KDIR) M=$(CURDIR) KBUILD_MODPOST_WARN=1 modules

clean:
	$(MAKE) -C $(KDIR) M=$(CURDIR) clean
