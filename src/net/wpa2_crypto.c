/* ============================================================================
 * MeshCore Shared Freestanding C — WPA2-PSK Crypto Primitives
 * SHA-1, HMAC-SHA1, PBKDF2-SHA1, IEEE 802.11i PRF-384/512,
 * RFC 3394 AES-128 Key Wrap/Unwrap, IEEE 802.11i AES-128-CCMP (non-QoS & QoS).
 * Reuses arch/<isa>/crypto/aes128.S.
 * ============================================================================ */
#include "mc_net.h"

extern void hal_wdt_feed(void)     __attribute__((weak));
extern void hal_ble_poll(u32 ms)   __attribute__((weak));
extern u32  hal_millis(void)       __attribute__((weak));

static inline void wpa2_yield_bg(void) {
    void (*wdt)(void) = (void (*)(void))mc_weak_ptr((void *)hal_wdt_feed);
    if (wdt) wdt();
    void (*bp)(u32) = (void (*)(u32))mc_weak_ptr((void *)hal_ble_poll);
    if (bp) {
        u32 (*ms)(void) = (u32 (*)(void))mc_weak_ptr((void *)hal_millis);
        bp(ms ? ms() : 0u);
    }
}

static inline u32 rotl32(u32 x, u32 n) { return (x << n) | (x >> (32u - n)); }

typedef struct {
    u32 state[5];
    u32 total_len;
    u32 buf_len;
    u8  buf[64];
} Sha1Ctx;

static void sha1_transform(u32 state[5], const u8 block[64]) {
    u32 w[16];
    for (u32 i = 0; i < 16u; i++) w[i] = mc_rd_be32(block + i * 4u);

    u32 a = state[0], b = state[1], c = state[2], d = state[3], e = state[4];
    for (u32 t = 0; t < 80u; t++) {
        u32 wt;
        if (t < 16u) {
            wt = w[t];
        } else {
            wt = rotl32(w[(t - 3u) & 15u] ^ w[(t - 8u) & 15u] ^
                        w[(t - 14u) & 15u] ^ w[t & 15u], 1u);
            w[t & 15u] = wt;
        }
        u32 f, k;
        if (t < 20u)      { f = ((c ^ d) & b) ^ d;             k = 0x5A827999u; }
        else if (t < 40u) { f = b ^ c ^ d;                     k = 0x6ED9EBA1u; }
        else if (t < 60u) { f = (b & c) | ((b | c) & d);       k = 0x8F1BBCDCu; }
        else              { f = b ^ c ^ d;                     k = 0xCA62C1D6u; }

        u32 tmp = rotl32(a, 5u) + f + e + k + wt;
        e = d; d = c; c = rotl32(b, 30u); b = a; a = tmp;
    }
    state[0] += a; state[1] += b; state[2] += c; state[3] += d; state[4] += e;
}

static void sha1_init(Sha1Ctx *c) {
    c->state[0] = 0x67452301u;
    c->state[1] = 0xEFCDAB89u;
    c->state[2] = 0x98BADCFEu;
    c->state[3] = 0x10325476u;
    c->state[4] = 0xC3D2E1F0u;
    c->total_len = 0u;
    c->buf_len   = 0u;
}

static void sha1_update(Sha1Ctx *c, const u8 *data, u32 len) {
    c->total_len += len;
    for (u32 i = 0; i < len; i++) {
        c->buf[c->buf_len++] = data[i];
        if (c->buf_len == 64u) {
            sha1_transform(c->state, c->buf);
            c->buf_len = 0u;
        }
    }
}

static void sha1_final(Sha1Ctx *c, u8 out20[20]) {
    u32 n = c->buf_len;
    c->buf[n++] = 0x80u;
    if (n > 56u) {
        memset(c->buf + n, 0, 64u - n);
        sha1_transform(c->state, c->buf);
        n = 0u;
    }
    memset(c->buf + n, 0, 56u - n);
    mc_wr_be32(c->buf + 56u, c->total_len >> 29);
    mc_wr_be32(c->buf + 60u, c->total_len << 3);
    sha1_transform(c->state, c->buf);
    for (u32 i = 0; i < 5u; i++) mc_wr_be32(out20 + i * 4u, c->state[i]);
}

void mc_sha1(const u8 *data, u32 len, u8 *out20) {
    Sha1Ctx c;
    sha1_init(&c);
    sha1_update(&c, data, len);
    sha1_final(&c, out20);
}

void mc_hmac_sha1(const u8 *key, u32 key_len, const u8 *msg, u32 msg_len, u8 *out20) {
    u8 kpad[64], inner[20];
    memset(kpad, 0, sizeof(kpad));
    if (key_len > 64u) mc_sha1(key, key_len, kpad);
    else               memcpy(kpad, key, key_len);

    for (u32 i = 0; i < 64u; i++) kpad[i] ^= 0x36u;
    Sha1Ctx c;
    sha1_init(&c);
    sha1_update(&c, kpad, 64u);
    sha1_update(&c, msg, msg_len);
    sha1_final(&c, inner);

    for (u32 i = 0; i < 64u; i++) kpad[i] ^= 0x6Au; /* 0x36 ^ 0x5C */
    sha1_init(&c);
    sha1_update(&c, kpad, 64u);
    sha1_update(&c, inner, 20u);
    sha1_final(&c, out20);
}

static void sha1_hmac_20_fast(const u32 ipad_st[5], const u32 opad_st[5],
                              const u8 in20[20], u8 out20[20]) {
    u32 st[5];
    u8 blk[64];
    for (u32 i = 0; i < 5u; i++) st[i] = ipad_st[i];
    memcpy(blk, in20, 20u);
    blk[20] = 0x80u;
    memset(blk + 21u, 0, 41u);
    blk[62] = 0x02u; /* (64 + 20) * 8 = 672 = 0x02A0 */
    blk[63] = 0xA0u;
    sha1_transform(st, blk);

    for (u32 i = 0; i < 5u; i++) mc_wr_be32(blk + i * 4u, st[i]);
    for (u32 i = 0; i < 5u; i++) st[i] = opad_st[i];
    sha1_transform(st, blk);
    for (u32 i = 0; i < 5u; i++) mc_wr_be32(out20 + i * 4u, st[i]);
}

void mc_pbkdf2_sha1(const u8 *pass, u32 pass_len, const u8 *salt, u32 salt_len,
                    u32 iter, u8 *out32) {
    if (salt_len > 60u) salt_len = 60u;

    /* Precompute SHA-1 states after ipad and opad blocks once (halves SHA-1 calls) */
    u8 kpad[64];
    memset(kpad, 0, sizeof(kpad));
    if (pass_len > 64u) mc_sha1(pass, pass_len, kpad);
    else                memcpy(kpad, pass, pass_len);

    Sha1Ctx c;
    for (u32 i = 0; i < 64u; i++) kpad[i] ^= 0x36u;
    sha1_init(&c);
    sha1_transform(c.state, kpad);
    u32 ipad_st[5];
    for (u32 i = 0; i < 5u; i++) ipad_st[i] = c.state[i];

    for (u32 i = 0; i < 64u; i++) kpad[i] ^= 0x6Au; /* 0x36 ^ 0x5C */
    sha1_init(&c);
    sha1_transform(c.state, kpad);
    u32 opad_st[5];
    for (u32 i = 0; i < 5u; i++) opad_st[i] = c.state[i];

    u8 sblk[64], u[20], t[20];
    memcpy(sblk, salt, salt_len);

    for (u32 blk = 1u; blk <= 2u; blk++) {
        mc_wr_be32(sblk + salt_len, blk);
        mc_hmac_sha1(pass, pass_len, sblk, salt_len + 4u, u);
        memcpy(t, u, 20u);
        for (u32 it = 1u; it < iter; it++) {
            if ((it & 63u) == 0u) wpa2_yield_bg();
            sha1_hmac_20_fast(ipad_st, opad_st, u, u);
            for (u32 i = 0; i < 20u; i++) t[i] ^= u[i];
        }
        if (blk == 1u) memcpy(out32, t, 20u);
        else           memcpy(out32 + 20u, t, 12u);
    }
}

void mc_wpa2_prf512(const u8 *pmk32, const u8 *data, u32 data_len, u8 *out, u32 out_len) {
    if (data_len > 96u) data_len = 96u;
    u8 msg[128], dig[20];
    memcpy(msg, "Pairwise key expansion", 23u); /* includes NUL byte */
    memcpy(msg + 23u, data, data_len);

    u32 written = 0u;
    for (u32 ctr = 0u; written < out_len; ctr++) {
        msg[23u + data_len] = (u8)ctr;
        mc_hmac_sha1(pmk32, 32u, msg, data_len + 24u, dig);
        u32 n = out_len - written;
        if (n > 20u) n = 20u;
        memcpy(out + written, dig, n);
        written += n;
    }
}

/* ============================================================================
 * RFC 3394 AES-128 Key Wrap & Unwrap
 * ============================================================================ */
u32 mc_aes_key_wrap(const u8 *kek16, const u8 *plain, u32 n_blocks, u8 *out) {
    u8 rk[176], b[16];
    mc_aes128_expand_key(kek16, rk);
    memset(out, 0xA6, 8u);
    memcpy(out + 8u, plain, n_blocks * 8u);

    for (u32 j = 0; j < 6u; j++) {
        for (u32 i = 1u; i <= n_blocks; i++) {
            memcpy(b, out, 8u);
            memcpy(b + 8u, out + i * 8u, 8u);
            mc_aes128_encrypt_block(rk, b);
            u32 t = n_blocks * j + i;
            b[7] ^= (u8)(t & 0xFFu);
            b[6] ^= (u8)((t >> 8) & 0xFFu);
            memcpy(out, b, 8u);
            memcpy(out + i * 8u, b + 8u, 8u);
        }
    }
    return (n_blocks + 1u) * 8u;
}

u32 mc_aes_key_unwrap(const u8 *kek16, const u8 *cipher, u32 n_blocks, u8 *out) {
    u8 rk[176], b[16], a[8];
    mc_aes128_expand_key(kek16, rk);
    memcpy(a, cipher, 8u);
    memcpy(out, cipher + 8u, n_blocks * 8u);

    for (i32 j = 5; j >= 0; j--) {
        for (u32 i = n_blocks; i >= 1u; i--) {
            u32 t = n_blocks * (u32)j + i;
            memcpy(b, a, 8u);
            b[7] ^= (u8)(t & 0xFFu);
            b[6] ^= (u8)((t >> 8) & 0xFFu);
            memcpy(b + 8u, out + (i - 1u) * 8u, 8u);
            mc_aes128_decrypt_block(rk, b);
            memcpy(a, b, 8u);
            memcpy(out + (i - 1u) * 8u, b + 8u, 8u);
        }
    }
    u32 diff = 0u;
    for (u32 i = 0; i < 8u; i++) diff |= (u32)(a[i] ^ 0xA6u);
    return (diff == 0u) ? 1u : 0u;
}

/* ============================================================================
 * IEEE 802.11i AES-128-CCMP Encrypt & Decrypt (supports non-QoS & QoS Data)
 * ============================================================================ */
static void ccmp_build_blk(const u8 *hdr, const u8 pn6[6], u8 b[16], u8 flags, u16 val) {
    b[0] = flags;
    b[1] = (hdr[0] & 0x80u) ? (u8)(hdr[24] & 0x0Fu) : 0u;
    memcpy(b + 2u, hdr + 10u, 6u);
    b[8]  = pn6[5]; b[9]  = pn6[4]; b[10] = pn6[3];
    b[11] = pn6[2]; b[12] = pn6[1]; b[13] = pn6[0];
    b[14] = (u8)(val >> 8);
    b[15] = (u8)(val & 0xFFu);
}

static void ccmp_cbc_mac(const u8 rk[176], const u8 *hdr, const u8 pn6[6],
                         const u8 *pt, u32 pt_len, u8 out_t8[8]) {
    u8 x[16], tmp[16];
    ccmp_build_blk(hdr, pn6, x, 0x59u, (u16)pt_len);
    mc_aes128_encrypt_block(rk, x);

    /* AAD block 1 (22B non-QoS, 24B QoS) */
    tmp[0] = 0u;
    tmp[1] = (hdr[0] & 0x80u) ? 24u : 22u;
    tmp[2] = hdr[0] & 0x8Fu;
    tmp[3] = (u8)((hdr[1] & 0xC7u) | 0x40u);
    memcpy(tmp + 4u, hdr + 4u, 12u);
    for (u32 i = 0; i < 16u; i++) x[i] ^= tmp[i];
    mc_aes128_encrypt_block(rk, x);

    /* AAD block 2 */
    memset(tmp, 0, 16u);
    memcpy(tmp, hdr + 16u, 6u);
    tmp[6] = hdr[22] & 0x0Fu;
    if (hdr[0] & 0x80u) tmp[8] = hdr[24] & 0x0Fu;
    for (u32 i = 0; i < 16u; i++) x[i] ^= tmp[i];
    mc_aes128_encrypt_block(rk, x);

    /* Plaintext blocks */
    u32 off = 0u;
    while (off < pt_len) {
        u32 n = pt_len - off;
        if (n > 16u) n = 16u;
        for (u32 i = 0; i < n; i++) x[i] ^= pt[off + i];
        mc_aes128_encrypt_block(rk, x);
        off += n;
    }
    memcpy(out_t8, x, 8u);
}

static void ccmp_ctr(const u8 rk[176], const u8 *hdr, const u8 pn6[6],
                     const u8 *src, u8 *dst, u32 len, u8 s0_out8[8]) {
    u8 blk[16];
    ccmp_build_blk(hdr, pn6, blk, 0x01u, 0u);
    mc_aes128_encrypt_block(rk, blk);
    memcpy(s0_out8, blk, 8u);

    u32 off = 0u;
    for (u16 ctr = 1u; off < len; ctr++) {
        ccmp_build_blk(hdr, pn6, blk, 0x01u, ctr);
        mc_aes128_encrypt_block(rk, blk);
        u32 n = len - off;
        if (n > 16u) n = 16u;
        for (u32 i = 0; i < n; i++) dst[off + i] = (u8)(src[off + i] ^ blk[i]);
        off += n;
    }
}

u32 mc_ccmp_encrypt(const u8 *tk16, const u8 *hdr24, const u8 *pn6,
                    const u8 *pt, u32 pt_len, u8 *out) {
    u8 rk[176], t8[8], s0[8];
    mc_aes128_expand_key(tk16, rk);

    out[0] = pn6[0]; out[1] = pn6[1]; out[2] = 0u; out[3] = 0x20u;
    out[4] = pn6[2]; out[5] = pn6[3]; out[6] = pn6[4]; out[7] = pn6[5];

    ccmp_cbc_mac(rk, hdr24, pn6, pt, pt_len, t8);
    ccmp_ctr(rk, hdr24, pn6, pt, out + 8u, pt_len, s0);
    for (u32 i = 0; i < 8u; i++) out[8u + pt_len + i] = (u8)(t8[i] ^ s0[i]);
    return pt_len + 16u;
}

i32 mc_ccmp_decrypt(const u8 *tk16, const u8 *hdr24, const u8 *in, u32 in_len, u8 *out_pt) {
    if (in_len < 16u) return -1;
    u32 pt_len = in_len - 16u;
    u8 rk[176], t8[8], s0[8], pn6[6];
    mc_aes128_expand_key(tk16, rk);

    pn6[0] = in[0]; pn6[1] = in[1];
    pn6[2] = in[4]; pn6[3] = in[5]; pn6[4] = in[6]; pn6[5] = in[7];

    ccmp_ctr(rk, hdr24, pn6, in + 8u, out_pt, pt_len, s0);
    ccmp_cbc_mac(rk, hdr24, pn6, out_pt, pt_len, t8);

    u32 diff = 0u;
    for (u32 i = 0; i < 8u; i++) diff |= (u32)((t8[i] ^ s0[i]) ^ in[8u + pt_len + i]);
    return (diff == 0u) ? (i32)pt_len : -1;
}
