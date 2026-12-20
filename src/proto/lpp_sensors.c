/* ============================================================================
 * MeshCore Freestanding C — CayenneLPP & I2C Sensor Decoders
 * Replaces arch/{arm,rv32,xtensa}/proto/lpp_sensors.S.
 * ============================================================================ */
#include "mc_core.h"

/* ---- Shared CayenneLPP core writers ---- */
static u32 lpp_put2_core(u8 *buf, u32 cap, u32 pos, u8 ch, u8 kind, u16 val) {
    if (pos + 4u > cap) return 0u;
    u8 *p = buf + pos;
    p[0] = ch;
    p[1] = kind;
    p[2] = (u8)(val >> 8);
    p[3] = (u8)(val & 0xFFu);
    return pos + 4u;
}

static u32 lpp_put_hum_core(u8 *buf, u32 cap, u32 pos, u8 ch, u32 hum_x2) {
    if (pos + 3u > cap) return 0u;
    if (hum_x2 > 200u) hum_x2 = 200u;
    u8 *p = buf + pos;
    p[0] = ch;
    p[1] = LPP_HUMIDITY;
    p[2] = (u8)hum_x2;
    return pos + 3u;
}

static u32 lpp_put_gps_core(u8 *buf, u32 cap, u32 pos, u8 ch,
                            i32 lat_udeg, i32 lon_udeg, i32 alt_mm) {
    if (pos + 11u > cap) return 0u;
    u8 *p = buf + pos;
    p[0] = ch;
    p[1] = LPP_GPS;
    i32 la = mc_sdiv32(lat_udeg, 100);
    i32 lo = mc_sdiv32(lon_udeg, 100);
    i32 al = mc_sdiv32(alt_mm, 10);
    p[2] = (u8)((u32)la >> 16); p[3] = (u8)((u32)la >> 8); p[4]  = (u8)la;
    p[5] = (u8)((u32)lo >> 16); p[6] = (u8)((u32)lo >> 8); p[7]  = (u8)lo;
    p[8] = (u8)((u32)al >> 16); p[9] = (u8)((u32)al >> 8); p[10] = (u8)al;
    return pos + 11u;
}

u32 mc_lpp_add_temp(u8 *b, u32 cap, u32 pos, u8 ch, i32 t10) {
    return lpp_put2_core(b, cap, pos, ch, LPP_TEMPERATURE, (u16)(i16)t10);
}
u32 mc_lpp_add_hum(u8 *b, u32 cap, u32 pos, u8 ch, u32 h2) {
    return lpp_put_hum_core(b, cap, pos, ch, h2);
}
u32 mc_lpp_add_baro(u8 *b, u32 cap, u32 pos, u8 ch, u32 p10) {
    return lpp_put2_core(b, cap, pos, ch, LPP_BAROMETER, (u16)p10);
}
u32 mc_lpp_add_volt(u8 *b, u32 cap, u32 pos, u8 ch, i32 mv) {
    return lpp_put2_core(b, cap, pos, ch, LPP_VOLTAGE, (u16)(i16)mc_sdiv32(mv, 10));
}
u32 mc_lpp_add_curr(u8 *b, u32 cap, u32 pos, u8 ch, i32 ma) {
    return lpp_put2_core(b, cap, pos, ch, LPP_CURRENT, (u16)(i16)ma);
}
u32 mc_lpp_add_power(u8 *b, u32 cap, u32 pos, u8 ch, i32 w) {
    if (w < 0) w = -w;
    return lpp_put2_core(b, cap, pos, ch, LPP_POWER, (u16)w);
}
u32 mc_lpp_add_gps(u8 *b, u32 cap, u32 pos, u8 ch, i32 lat, i32 lon, i32 alt) {
    return lpp_put_gps_core(b, cap, pos, ch, lat, lon, alt);
}

/* ---- INA219 & INA226 ---- */
u32 mc_sensor_decode_ina219(const u8 *regs6, u16 cfg, i32 *out3) {
    if (!regs6 || !out3) return 0u;
    if ((cfg & 0x0078u) != 0x0018u) return 0u; /* reject 128-avg 0x39FF (#dev.17) */
    out3[0] = (i32)((mc_rd_be16(regs6 + 0u) >> 3) << 2);
    out3[1] = (i32)(i16)mc_rd_be16(regs6 + 2u) * 100;
    out3[2] = (i32)(i16)mc_rd_be16(regs6 + 4u) * 2;
    return 1u;
}
u32 mc_sensor_decode_ina226(const u8 *regs6, u16 die_id, u16 cfg, i32 *out3) {
    if (!regs6 || !out3) return 0u;
    if (die_id != 0x2260u && die_id != 0x2261u) return 0u;
    if (cfg == 0u || (cfg & 7u) == 7u) return 0u;
    out3[0] = (i32)(((u32)mc_rd_be16(regs6 + 0u) * 5u) >> 2);
    out3[1] = mc_sdiv32((i32)(i16)mc_rd_be16(regs6 + 2u) * 3125, 128);
    out3[2] = (i32)(((u32)mc_rd_be16(regs6 + 4u) * 625u) >> 10);
    return 1u;
}

/* ---- Bosch BME280 exact 64-bit compensation (zero libgcc/muluh) ---- */
static inline i64 s64_mul(i64 a, i64 b) {
    return (i64)mc_u64_mul((u64)a, (u64)b);
}

static u32 bme280_core(const u8 *tp26, const u8 *h7, const u8 *d8, i32 *out, int write_tfine) {
    if (!tp26 || !h7 || !d8 || !out) return 0u;
    i32 adc_p = ((i32)d8[0] << 12) | ((i32)d8[1] << 4) | ((i32)d8[2] >> 4);
    i32 adc_t = ((i32)d8[3] << 12) | ((i32)d8[4] << 4) | ((i32)d8[5] >> 4);
    i32 adc_h = ((i32)d8[6] << 8)  | (i32)d8[7];

    u16 t1 = mc_rd_le16(tp26 + 0u);
    i16 t2 = (i16)mc_rd_le16(tp26 + 2u);
    i16 t3 = (i16)mc_rd_le16(tp26 + 4u);

    i32 v1 = (((adc_t >> 3) - ((i32)t1 << 1)) * (i32)t2) >> 11;
    i32 dt = (adc_t >> 4) - (i32)t1;
    i32 v2 = ((((dt * dt) >> 12) * (i32)t3)) >> 14;
    i32 t_fine = v1 + v2;
    if (write_tfine) out[3] = t_fine;
    out[0] = (t_fine * 5 + 128) >> 8;

    u16 p1 = mc_rd_le16(tp26 + 6u);
    i16 p2 = (i16)mc_rd_le16(tp26 + 8u);
    i16 p3 = (i16)mc_rd_le16(tp26 + 10u);
    i16 p4 = (i16)mc_rd_le16(tp26 + 12u);
    i16 p5 = (i16)mc_rd_le16(tp26 + 14u);
    i16 p6 = (i16)mc_rd_le16(tp26 + 16u);
    i16 p7 = (i16)mc_rd_le16(tp26 + 18u);
    i16 p8 = (i16)mc_rd_le16(tp26 + 20u);
    i16 p9 = (i16)mc_rd_le16(tp26 + 22u);

    i64 vv_in = (i64)t_fine - 128000;
    i64 vv    = s64_mul(vv_in, vv_in);
    i64 var2  = s64_mul(vv, (i64)p6);
    var2     += s64_mul(vv_in, (i64)p5) << 17;
    var2     += ((i64)p4) << 35;
    i64 var1  = (s64_mul(vv, (i64)p3) >> 8) + (s64_mul(vv_in, (i64)p2) << 12);
    var1      = s64_mul(((i64)1 << 47) + var1, (i64)p1) >> 33;
    u32 press_pa = 0u;
    if (var1 != 0) {
        i64 p = 1048576 - (i64)adc_p;
        p = mc_s64_div(s64_mul((p << 31) - var2, 3125), var1);
        i64 p13 = p >> 13;
        var1 = s64_mul((i64)p9, s64_mul(p13, p13)) >> 25;
        var2 = s64_mul((i64)p8, p) >> 19;
        p = ((p + var1 + var2) >> 8) + ((i64)p7 << 4);
        press_pa = (u32)((u64)p >> 8);
    }
    out[1] = (i32)press_pa;

    u8  h1 = tp26[25];
    i16 h2 = (i16)mc_rd_le16(h7 + 0u);
    u8  h3 = h7[2];
    i32 h4 = ((i32)(i8)h7[3] << 4) | (i32)(h7[4] & 0x0Fu);
    i32 h5 = ((i32)(i8)h7[5] << 4) | (i32)(h7[4] >> 4);
    i8  h6 = (i8)h7[6];

    i32 hv = t_fine - 76800;
    i32 ta = (((adc_h << 14) - (h4 << 20) - (h5 * hv)) + 16384) >> 15;
    i32 inner = ((((hv * (i32)h6) >> 10) * (((hv * (i32)h3) >> 11) + 32768)) >> 10) + 2097152;
    i32 tb = (inner * (i32)h2 + 8192) >> 14;
    hv = ta * tb;
    hv = hv - (((((hv >> 15) * (hv >> 15)) >> 7) * (i32)h1) >> 4);
    if (hv < 0) hv = 0;
    if (hv > 419430400) hv = 419430400;
    u32 hum_q = (u32)hv >> 12;
    out[2] = (i32)((hum_q * 100u) >> 10);
    return 1u;
}

u32 mc_sensor_decode_bme280(const u8 *cal33, const u8 *d8, i32 *out4) {
    if (!cal33) return 0u;
    return bme280_core(cal33, cal33 + 26u, d8, out4, 1);
}

/* ---- CRC-8 & SHT3x/4x ---- */
static u8 crc8_calc(const u8 *buf, u32 len, u8 poly, u8 init) {
    u8 crc = init;
    for (u32 i = 0; i < len; i++) {
        crc ^= buf[i];
        for (u32 b = 0; b < 8u; b++) {
            crc = (crc & 0x80u) ? (u8)((crc << 1) ^ poly) : (u8)(crc << 1);
        }
    }
    return crc;
}

u32 mc_sensor_decode_sht3x_4x(const u8 *raw6, u32 is_sht4x, i32 *out2) {
    if (!raw6 || !out2) return 0u;
    if (crc8_calc(raw6, 2u, 0x31u, 0xFFu) != raw6[2]) return 0u;
    if (crc8_calc(raw6 + 3u, 2u, 0x31u, 0xFFu) != raw6[5]) return 0u;

    u32 raw_t = mc_rd_be16(raw6 + 0u);
    u32 raw_h = mc_rd_be16(raw6 + 3u);
    out2[0] = (i32)mc_udiv32(raw_t * 17500u, 65535u) - 4500;
    if (!is_sht4x) {
        out2[1] = (i32)mc_udiv32(raw_h * 10000u, 65535u);
    } else {
        i32 h = (i32)mc_udiv32(raw_h * 12500u, 65535u) - 600;
        if (h < 0) h = 0;
        if (h > 10000) h = 10000;
        out2[1] = h;
    }
    return 1u;
}

/* ---- DS3231 RTC decoder (FIX #37) ---- */
static i32 from_bcd(u8 b) {
    u32 hi = b >> 4, lo = b & 0x0Fu;
    if (hi >= 10u || lo >= 10u) return -1;
    return (i32)(hi * 10u + lo);
}

u32 mc_sensor_decode_ds3231(const u8 *cal7, u8 ctrl, u8 status, u32 *out_epoch) {
    if (!cal7 || !out_epoch) return 0u;
    if ((ctrl & 0x80u) || (status & 0xF0u)) return 0u;
    if ((cal7[0] | cal7[1] | cal7[2]) & 0x80u) return 0u;
    if (cal7[3] < 1u || cal7[3] > 7u) return 0u;
    if ((cal7[4] & 0xC0u) || (cal7[5] & 0xE0u)) return 0u;

    i32 sec = from_bcd(cal7[0]);
    i32 min = from_bcd(cal7[1]);
    if (sec < 0 || sec > 59 || min < 0 || min > 59) return 0u;

    i32 hr;
    if ((cal7[2] & 0x40u) == 0u) {
        hr = from_bcd(cal7[2]);
        if (hr < 0 || hr > 23) return 0u;
    } else {
        hr = from_bcd(cal7[2] & 0x1Fu);
        if (hr < 1 || hr > 12) return 0u;
        if (hr == 12) hr = 0;
        if (cal7[2] & 0x20u) hr += 12;
    }

    i32 day = from_bcd(cal7[4]);
    i32 mon = from_bcd(cal7[5]);
    i32 yy  = from_bcd(cal7[6]);
    if (day < 1 || day > 31 || mon < 1 || mon > 12 || yy < 0 || yy > 99) return 0u;

    u32 ep = mc_ymd_to_epoch((u32)yy, (u32)mon, (u32)day, (u32)hr, (u32)min, (u32)sec);
    if (ep == 0u) return 0u;
    *out_epoch = ep;
    return 1u;
}

/* ---- Generic linear sensor descriptor evaluator ---- */
u32 mc_sensor_eval_descriptor(const SensorDesc *desc, const u8 *raw, u32 raw_len, i32 *out_val) {
    if (!desc || !raw || !out_val) return 0u;
    u32 w = desc->width;
    if (w < 1u || w > 4u || desc->scale_den == 0) return 0u;
    u32 pec = (desc->flags >> 2) & 1u;
    if (raw_len < w + pec) return 0u;

    if (pec) {
        u8 pbuf[8];
        pbuf[0] = (u8)(desc->i2c_addr << 1);
        pbuf[1] = desc->reg_addr;
        pbuf[2] = (u8)(pbuf[0] | 1u);
        memcpy(pbuf + 3u, raw, w);
        if (crc8_calc(pbuf, w + 3u, 0x07u, 0x00u) != raw[w]) return 0u;
    }

    u32 acc = 0;
    if (desc->flags & 2u) {
        for (u32 i = w; i > 0u; i--) acc = (acc << 8) | raw[i - 1u];
    } else {
        for (u32 i = 0; i < w; i++) acc = (acc << 8) | raw[i];
    }
    i64 sval;
    if (desc->flags & 1u) {
        u32 sh = (4u - w) * 8u;
        sval = (i64)((i32)(acc << sh) >> sh);
    } else {
        sval = (i64)(u64)acc;
    }
    i64 res = mc_s64_div(s64_mul(sval, (i64)desc->scale_num), (i64)desc->scale_den);
    *out_val = (i32)res + desc->offset;
    return 1u;
}
