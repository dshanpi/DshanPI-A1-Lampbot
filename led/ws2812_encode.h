/* SPDX-License-Identifier: GPL-2.0 */
#ifndef LAMP_WS2812_ENCODE_H
#define LAMP_WS2812_ENCODE_H

/* At 3 MHz one data bit uses three SPI clocks. GRB order is set by the
 * application. Use whole 24-bit words for each input byte, MSB first. */
#define LAMP_SPI_HZ 3000000U
#define SYMBOL_BYTES 3
static inline void lamp_encode_byte(unsigned char value, unsigned char *out)
{
    unsigned int word = 0;
    int bit;

    for (bit = 7; bit >= 0; --bit)
        word = (word << 3) | ((value & (1U << bit)) ? 6U : 4U);
    out[0] = word >> 16;
    out[1] = word >> 8;
    out[2] = word;
}
#endif
