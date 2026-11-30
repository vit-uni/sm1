#ifndef MIDDLEWARE_CODEC_H
#define MIDDLEWARE_CODEC_H

#include <stdint.h>

int codec_encode_soc(uint8_t soc, uint8_t *out, uint16_t *len);
int codec_decode_command(const uint8_t *in, uint16_t len);

#endif
