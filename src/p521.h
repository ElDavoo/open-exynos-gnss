/* SPDX-License-Identifier: MIT */
#ifndef KG_P521_H
#define KG_P521_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
struct kg_p521 { uint32_t x[17], y[17]; };
bool kg_p521_key(const uint8_t point[67], struct kg_p521 *k);   /* compressed point; false: not on the curve */
bool kg_p521_check(const struct kg_p521 *k, const uint8_t *m, size_t n, const uint8_t sig[132]);
void kg_sha512(const uint8_t *d, size_t n, uint8_t out[64]);
#endif
