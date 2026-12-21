/*
 * Copyright (c) 2026 Rezha Julio
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "muse_ed25519.h"

#include <string.h>

/* Field mod p = 2^255 - 19. 16-bit limbs with 64-bit accumulation:
 * Xtensa GCC has no 128-bit ints, and this keeps every product exact.
 * Invariant: value < p, limbs < 2^16. */
typedef struct { uint32_t v[16]; } fe;

static const uint32_t P_LIMBS[16] = {
    0xffed, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff,
    0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0x7fff
};

static void fe_0(fe *h) { memset(h, 0, sizeof(*h)); }
static void fe_1(fe *h) { fe_0(h); h->v[0] = 1; }
static void fe_small(fe *h, uint32_t n) { fe_0(h); h->v[0] = n; }

static int fe_cmp_p(const fe *h)
{
    for (int i = 15; i >= 0; i--) {
        if (h->v[i] != P_LIMBS[i]) return h->v[i] > P_LIMBS[i] ? 1 : -1;
    }
    return 0;
}

/* h -= p, assuming h >= p. */
static void fe_sub_p(fe *h)
{
    int64_t borrow = 0;
    for (int i = 0; i < 16; i++) {
        int64_t v = (int64_t)h->v[i] - P_LIMBS[i] - borrow;
        h->v[i] = (uint32_t)(v & 0xffff);
        borrow = v < 0 ? 1 : 0;
    }
}

static void fe_add(fe *h, const fe *f, const fe *g)
{
    uint32_t carry = 0;
    for (int i = 0; i < 16; i++) {
        uint32_t v = f->v[i] + g->v[i] + carry;
        h->v[i] = v & 0xffff;
        carry = v >> 16;
    }
    /* f, g < p so the sum is < 2p; one conditional subtraction,
     * with carry meaning the sum reached 2^256 > p for sure. */
    if (carry || fe_cmp_p(h) >= 0) fe_sub_p(h);
}

static void fe_sub(fe *h, const fe *f, const fe *g)
{
    int64_t borrow = 0;
    for (int i = 0; i < 16; i++) {
        int64_t v = (int64_t)f->v[i] - g->v[i] - borrow;
        h->v[i] = (uint32_t)(v & 0xffff);
        borrow = v < 0 ? 1 : 0;
    }
    if (borrow) {   /* add p back */
        uint32_t carry = 0;
        for (int i = 0; i < 16; i++) {
            uint32_t v = h->v[i] + P_LIMBS[i] + carry;
            h->v[i] = v & 0xffff;
            carry = v >> 16;
        }
    }
}

static void fe_neg(fe *h, const fe *f)
{
    fe zero;
    fe_0(&zero);
    fe_sub(h, &zero, f);
}

/* Reduce a 32-limb (512-bit) product mod p by folding at bit 255:
 * x = lo + hi*2^255 == lo + 19*hi (mod p), twice, then subtract p
 * while needed. */
static void fe_reduce(fe *h, const uint32_t t[32])
{
    uint64_t acc[18] = {0};
    for (int i = 0; i < 16; i++) acc[i] = t[i];
    acc[15] &= 0x7fff;                    /* lo: bits 0..254 */
    /* hi: bits 255..511, as 17 limbs, times 19. */
    for (int i = 0; i < 17; i++) {
        uint32_t limb = 0;
        int bit = 255 + i * 16;
        int byte_limb = bit / 16, shift = bit % 16;
        if (byte_limb < 32) {
            limb = t[byte_limb] >> shift;
            if (shift && byte_limb + 1 < 32) {
                limb |= t[byte_limb + 1] << (16 - shift);
            }
        }
        acc[i] += 19ull * (limb & 0xffff);
    }
    /* Carry-normalise; value now < 2^255 + 19*2^255 < 2^260. */
    for (int i = 0; i < 17; i++) {
        acc[i + 1] += acc[i] >> 16;
        acc[i] &= 0xffff;
    }
    /* Fold the bits above 255 (acc[15] high bit + acc[16..17]). */
    uint64_t hi = (acc[15] >> 15) | (acc[16] << 1) | (acc[17] << 17);
    acc[15] &= 0x7fff;
    acc[16] = acc[17] = 0;
    acc[0] += 19 * hi;
    for (int i = 0; i < 16; i++) {
        acc[i + 1] += acc[i] >> 16;
        acc[i] &= 0xffff;
    }
    for (int i = 0; i < 16; i++) h->v[i] = (uint32_t)acc[i];
    while (fe_cmp_p(h) >= 0) fe_sub_p(h);
}

static void fe_mul(fe *h, const fe *f, const fe *g)
{
    uint64_t acc[32] = {0};
    for (int i = 0; i < 16; i++) {
        for (int j = 0; j < 16; j++) {
            acc[i + j] += (uint64_t)f->v[i] * g->v[j];
        }
    }
    uint32_t t[32];
    for (int i = 0; i < 32; i++) {
        t[i] = (uint32_t)(acc[i] & 0xffff);
        if (i + 1 < 32) acc[i + 1] += acc[i] >> 16;
    }
    fe_reduce(h, t);
}

static void fe_sq(fe *h, const fe *f) { fe_mul(h, f, f); }

/* Square-and-multiply, exponent little-endian. Public exponent only. */
static void fe_pow(fe *h, const fe *f, const uint8_t exp[32])
{
    fe r, base = *f;
    fe_1(&r);
    for (int i = 254; i >= 0; i--) {
        fe_sq(&r, &r);
        if ((exp[i >> 3] >> (i & 7)) & 1) fe_mul(&r, &r, &base);
    }
    *h = r;
}

static void fe_inv(fe *h, const fe *f)
{
    /* p - 2 = 2^255 - 21 */
    static const uint8_t exp[32] = {0xeb, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
                                    0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
                                    0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
                                    0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x7f};
    fe_pow(h, f, exp);
}

static void fe_tobytes(uint8_t out[32], const fe *f)
{
    for (int i = 0; i < 16; i++) {
        out[2 * i] = (uint8_t)f->v[i];
        out[2 * i + 1] = (uint8_t)(f->v[i] >> 8);
    }
}

static void fe_frombytes(fe *h, const uint8_t in[32])
{
    for (int i = 0; i < 16; i++) {
        h->v[i] = (uint32_t)in[2 * i] | ((uint32_t)in[2 * i + 1] << 8);
    }
    h->v[15] &= 0x7fff;   /* sign bit is the caller's */
    if (fe_cmp_p(h) >= 0) fe_sub_p(h);
}

static bool fe_equal(const fe *f, const fe *g)
{
    return memcmp(f->v, g->v, sizeof(f->v)) == 0;
}

static bool fe_iszero(const fe *f)
{
    uint32_t acc = 0;
    for (int i = 0; i < 16; i++) acc |= f->v[i];
    return acc == 0;
}

static void fe_d(fe *d)
{
    fe a, b;
    fe_small(&a, 121665);
    fe_small(&b, 121666);
    fe_inv(&b, &b);
    fe_mul(d, &a, &b);
    fe_neg(d, d);
}

static void fe_sqrt_m1(fe *h)
{
    /* (p - 1) / 4 = 2^253 - 5 */
    static const uint8_t exp[32] = {0xfb, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
                                    0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
                                    0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
                                    0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x1f};
    fe two;
    fe_small(&two, 2);
    fe_pow(h, &two, exp);
}

/* Extended coordinates (X, Y, Z, T), a = -1: -x^2 + y^2 = 1 + d x^2 y^2. */
typedef struct { fe X, Y, Z, T; } ge;

static void ge_identity(ge *p)
{
    fe_0(&p->X);
    fe_1(&p->Y);
    fe_1(&p->Z);
    fe_0(&p->T);
}

/* Hisil et al. addition for a = -1. */
static void ge_add(ge *r, const ge *p, const ge *q, const fe *d2)
{
    fe a, b, c, dd, e, f, g, h, t1, t2;
    fe_sub(&t1, &p->Y, &p->X);
    fe_sub(&t2, &q->Y, &q->X);
    fe_mul(&a, &t1, &t2);
    fe_add(&t1, &p->Y, &p->X);
    fe_add(&t2, &q->Y, &q->X);
    fe_mul(&b, &t1, &t2);
    fe_mul(&t1, &p->T, &q->T);
    fe_mul(&c, &t1, d2);
    fe_mul(&t1, &p->Z, &q->Z);
    fe_add(&dd, &t1, &t1);
    fe_sub(&e, &b, &a);
    fe_sub(&f, &dd, &c);
    fe_add(&g, &dd, &c);
    fe_add(&h, &b, &a);
    fe_mul(&r->X, &e, &f);
    fe_mul(&r->Y, &g, &h);
    fe_mul(&r->T, &e, &h);
    fe_mul(&r->Z, &f, &g);
}

static void ge_double(ge *r, const ge *p)
{
    fe a, b, c, dd, e, f, g, h, t;
    fe_sq(&a, &p->X);
    fe_sq(&b, &p->Y);
    fe_sq(&t, &p->Z);
    fe_add(&c, &t, &t);
    fe_neg(&dd, &a);
    fe_add(&t, &p->X, &p->Y);
    fe_sq(&e, &t);
    fe_sub(&e, &e, &a);
    fe_sub(&e, &e, &b);
    fe_add(&g, &dd, &b);
    fe_sub(&f, &g, &c);
    fe_sub(&h, &dd, &b);
    fe_mul(&r->X, &e, &f);
    fe_mul(&r->Y, &g, &h);
    fe_mul(&r->T, &e, &h);
    fe_mul(&r->Z, &f, &g);
}

static void ge_scalarmult(ge *r, const ge *p, const uint8_t scalar[32],
                          const fe *d2)
{
    ge acc, cur = *p;
    ge_identity(&acc);
    for (int i = 0; i < 256; i++) {
        if ((scalar[i >> 3] >> (i & 7)) & 1) {
            ge next;
            ge_add(&next, &acc, &cur, d2);
            acc = next;
        }
        ge next;
        ge_double(&next, &cur);
        cur = next;
    }
    *r = acc;
}

static bool ge_unpack(ge *p, const uint8_t in[32], const fe *d)
{
    int sign = (in[31] >> 7) & 1;
    fe y;
    fe_frombytes(&y, in);
    fe y2, num, den, u, x, x2, one;
    fe_1(&one);
    fe_sq(&y2, &y);
    fe_sub(&num, &y2, &one);
    fe_mul(&den, d, &y2);
    fe_add(&den, &den, &one);
    fe_inv(&den, &den);
    fe_mul(&u, &num, &den);
    /* x = u^((p+3)/8); (p+3)/8 = 2^252 - 2 */
    static const uint8_t exp[32] = {0xfe, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
                                    0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
                                    0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
                                    0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x0f};
    fe_pow(&x, &u, exp);
    fe_sq(&x2, &x);
    if (!fe_equal(&x2, &u)) {
        fe i;
        fe_sqrt_m1(&i);
        fe_mul(&x, &x, &i);
        fe_sq(&x2, &x);
        if (!fe_equal(&x2, &u)) return false;
    }
    if (fe_iszero(&x) && sign) return false;
    uint8_t xb[32];
    fe_tobytes(xb, &x);
    if ((xb[0] & 1) != sign) fe_neg(&x, &x);
    p->X = x;
    p->Y = y;
    fe_1(&p->Z);
    fe_mul(&p->T, &x, &y);
    return true;
}

static void ge_encode(uint8_t out[32], const ge *p)
{
    fe zinv, x, y;
    fe_inv(&zinv, &p->Z);
    fe_mul(&x, &p->X, &zinv);
    fe_mul(&y, &p->Y, &zinv);
    fe_tobytes(out, &y);
    uint8_t xb[32];
    fe_tobytes(xb, &x);
    out[31] |= (uint8_t)((xb[0] & 1) << 7);
}

/* L = 2^252 + 27742317777372353535851937790883648493, little-endian. */
static const uint8_t L_BYTES[32] = {
    0xed, 0xd3, 0xf5, 0x5c, 0x1a, 0x63, 0x12, 0x58,
    0xd6, 0x9c, 0xf7, 0xa2, 0xde, 0xf9, 0xde, 0x14,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10
};

static bool scalar_lt_l(const uint8_t s[32])
{
    for (int i = 31; i >= 0; i--) {
        if (s[i] != L_BYTES[i]) return s[i] < L_BYTES[i];
    }
    return false;   /* equal is not < L */
}

/* Reduce a 64-byte little-endian hash mod L, bit by bit. */
static void hash_mod_l(uint8_t out[32], const uint8_t h[64])
{
    uint64_t r[4] = {0, 0, 0, 0};
    uint64_t l[4];
    for (int i = 0; i < 4; i++) {
        l[i] = 0;
        for (int j = 7; j >= 0; j--) l[i] = (l[i] << 8) | L_BYTES[i * 8 + j];
    }
    for (int i = 511; i >= 0; i--) {
        uint64_t carry = (h[i >> 3] >> (i & 7)) & 1;
        for (int j = 0; j < 4; j++) {
            uint64_t next = r[j] >> 63;
            r[j] = (r[j] << 1) | carry;
            carry = next;
        }
        bool ge_l = true;
        for (int j = 3; j >= 0; j--) {
            if (r[j] != l[j]) { ge_l = r[j] > l[j]; break; }
        }
        if (ge_l) {
            uint64_t borrow = 0;
            for (int j = 0; j < 4; j++) {
                uint64_t sub = l[j] + borrow;
                borrow = (sub < l[j] || r[j] < sub) ? 1 : 0;
                r[j] -= sub;
            }
        }
    }
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 8; j++) out[i * 8 + j] = (uint8_t)(r[i] >> (8 * j));
    }
}

bool muse_ed25519_verify(const uint8_t pubkey[32], const uint8_t sig[64],
                         const uint8_t *msg, size_t msg_len,
                         muse_sha512_fn sha512, void *sha512_ctx)
{
    if (!pubkey || !sig || !sha512 || (msg_len && !msg) || msg_len > 960)
        return false;
    if (!scalar_lt_l(sig + 32)) return false;

    fe d, d2;
    fe_d(&d);
    fe_add(&d2, &d, &d);

    ge a, r_point, base;
    if (!ge_unpack(&a, pubkey, &d)) return false;
    if (!ge_unpack(&r_point, sig, &d)) return false;
    /* Base point, compressed: y = 4/5, x even. */
    uint8_t base_bytes[32];
    base_bytes[0] = 0x58;
    memset(base_bytes + 1, 0x66, 31);
    if (!ge_unpack(&base, base_bytes, &d)) return false;

    uint8_t buf[64 + 960];
    memcpy(buf, sig, 32);
    memcpy(buf + 32, pubkey, 32);
    if (msg_len) memcpy(buf + 64, msg, msg_len);
    uint8_t hash[64];
    sha512(sha512_ctx, buf, 64 + msg_len, hash);
    uint8_t k[32];
    hash_mod_l(k, hash);

    ge lhs, ka, rhs;
    ge_scalarmult(&lhs, &base, sig + 32, &d2);
    ge_scalarmult(&ka, &a, k, &d2);
    ge_add(&rhs, &r_point, &ka, &d2);

    uint8_t lhs_enc[32], rhs_enc[32];
    ge_encode(lhs_enc, &lhs);
    ge_encode(rhs_enc, &rhs);
    return memcmp(lhs_enc, rhs_enc, 32) == 0;
}
