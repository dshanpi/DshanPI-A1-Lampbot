obj-m := ws2812_drv.o
KDIR ?= /lib/modules/$(shell uname -r)/build

.PHONY: all module clean test
all: module ws2812.dtbo

module:
	$(MAKE) -C $(KDIR) M=$(CURDIR) modules

ws2812.dtbo: ws2812.dts
	dtc -@ -I dts -O dtb -o $@ $<

test:
	python3 -B test_lamp.py

clean:
	$(MAKE) -C $(KDIR) M=$(CURDIR) clean
	$(RM) ws2812.dtbo
