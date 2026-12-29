// SPDX-License-Identifier: GPL-2.0
/* DshanPi-A1, single WS2812 chain. One write = one complete GRB frame.
 * Unlike the demo, keep the last latched colour when the caller exits.
 */
#include <linux/module.h>
#include <linux/miscdevice.h>
#include <linux/fs.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/uaccess.h>
#include "ws2812_encode.h"

#define MAX_LEDS 512
#define RESET_BYTES 320 /* Match the verified leading and trailing low interval. */
static DEFINE_MUTEX(bus_lock);
static struct spi_device *bus;
static unsigned int latched;

static int transmit(struct spi_device *spi, const u8 *grb, size_t length)
{
    size_t i, len = RESET_BYTES * 2 + length * SYMBOL_BYTES;
    u8 *frame, *p;
    struct spi_transfer transfer = { .len = len, .speed_hz = LAMP_SPI_HZ,
                                     .bits_per_word = 8 };
    int ret;

    frame = kzalloc(len, GFP_KERNEL);
    if (!frame)
        return -ENOMEM;
    p = frame + RESET_BYTES;
    for (i = 0; i < length; i++)
        lamp_encode_byte(grb ? grb[i] : 0, p + SYMBOL_BYTES * i);
    transfer.tx_buf = frame;
    ret = spi_sync_transfer(spi, &transfer, 1);
    kfree(frame);
    return ret;
}

static ssize_t lamp_write(struct file *file, const char __user *buf,
                          size_t size, loff_t *pos)
{
    int ret;
    u8 *grb;

    if (!size)
        return 0;
    if (size % 3 || size > 3 * MAX_LEDS)
        return -EINVAL;
    grb = memdup_user(buf, size);
    if (IS_ERR(grb))
        return PTR_ERR(grb);
    mutex_lock(&bus_lock);
    ret = bus ? transmit(bus, grb, size) : -ENODEV;
    if (!ret && size > latched)
        latched = size;
    mutex_unlock(&bus_lock);
    kfree(grb);
    return ret ? ret : (ssize_t)size;
}

static const struct file_operations lamp_ops = {
    .owner = THIS_MODULE,
    .write = lamp_write,
    .llseek = no_llseek,
};

static struct miscdevice lamp = {
    .minor = MISC_DYNAMIC_MINOR,
    .name = "ws2812-leds",
    .fops = &lamp_ops,
    .mode = 0600,
};

static int lamp_probe(struct spi_device *spi)
{
    u32 n;
    int ret;

    if (device_property_read_u32(&spi->dev, "leds,number", &n) ||
        !n || n > MAX_LEDS)
        return -EINVAL;
    if (spi->max_speed_hz < LAMP_SPI_HZ)
        return -EINVAL;
    spi->mode = SPI_MODE_0;
    spi->bits_per_word = 8;
    ret = spi_setup(spi);
    if (ret)
        return ret;
    mutex_lock(&bus_lock);
    if (bus) {
        ret = -EBUSY;
        goto out;
    }
    latched = 3 * n;
    ret = transmit(spi, NULL, latched);
    if (ret)
        goto out;
    ret = misc_register(&lamp);
    if (!ret) {
        bus = spi;
        dev_info(&spi->dev, "%u LEDs, SPI max %u Hz\n", n, spi->max_speed_hz);
    }
out:
    mutex_unlock(&bus_lock);
    return ret;
}

static void lamp_shutdown(struct spi_device *spi)
{
    mutex_lock(&bus_lock);
    if (bus == spi)
        transmit(spi, NULL, latched);
    mutex_unlock(&bus_lock);
}

static void lamp_remove(struct spi_device *spi)
{
    misc_deregister(&lamp);
    mutex_lock(&bus_lock);
    transmit(spi, NULL, latched);
    bus = NULL;
    mutex_unlock(&bus_lock);
}

static const struct of_device_id matches[] = {
    { .compatible = "dshanpi-a1,ws2812" }, {}
};
MODULE_DEVICE_TABLE(of, matches);
static const struct spi_device_id ids[] = {
    { "ws2812", 0 }, {}
};
MODULE_DEVICE_TABLE(spi, ids);

static struct spi_driver lamp_driver = {
    .driver = { .name = "ws2812", .of_match_table = matches },
    .id_table = ids,
    .probe = lamp_probe,
    .remove = lamp_remove,
    .shutdown = lamp_shutdown,
};
module_spi_driver(lamp_driver);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("DshanPi-A1 synchronous WS2812 desk lamp");
