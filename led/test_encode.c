/* SPDX-License-Identifier: GPL-2.0 */
#include <assert.h>
#include "ws2812_encode.h"

int main(void)
{
    unsigned char bytes[SYMBOL_BYTES];
    unsigned int input, k, word, symbol;

    for (input = 0; input < 256; input++) {
        lamp_encode_byte(input, bytes);
        word = (bytes[0] << 16) | (bytes[1] << 8) | bytes[2];
        for (k = 0; k < 8; k++) {
            symbol = (word >> (3*k)) & 7;
            assert(symbol == ((input & (1U << k)) ? 6U : 4U));
        }
    }
    return 0;
}
