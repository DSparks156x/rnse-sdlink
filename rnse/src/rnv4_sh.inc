/* RNV4 block modes on the SH-4A: 4-byte-aligned Stream-3 strips and pre-packed YUY2 words.
 * Included by rnv2sh.c in the RNV_FAST build.
 *
 * Design goals vs RNV3:
 *  - Stream 3 is always 4-byte aligned: LAT8/LAT4 corners, BTC2/BTC4 endpoints+masks, and RAW strips all read as aligned u32 words.
 *  - LAT8 and LAT4 share one pre-packed corner row (s->crn_w[BW + 1]), eliminating 3-array unpacking, bit-level se() parsing, and LAT8/LAT4 seams.
 *  - LAT8, LAT4, and RAW run in horizontal strips (1..BW-bx) so the main loop + bounds check execute once per strip, not per block.
 *  - Row-by-row lat4/lat8 output keeps live values in SH-4A's 16 registers without spilling row pointers and writes 4 sequential words per row. */

#define R4_ST4(p, x0, x1, x2, x3) do { STW((p), (x0)); STW((p) + 4, (x1)); STW((p) + 8, (x2)); STW((p) + 12, (x3)); } while (0)
#define R4_ST4D(p, x0, x1, x2, x3, D) do { STW((p), (x0) + (D)); STW((p) + 4, (x1) + (D)); STW((p) + 8, (x2) + (D)); STW((p) + 12, (x3) + (D)); } while (0)

/* Write rows 0..7 of a soft block from its 3 horizontal edge rows (r0, r4, r8: 4 words each), row-by-row.
 * Keeps register pressure low and writes 4 adjacent words per row for write-through burst stores. */
AI void r4_lat_rows(rnv_u8 *d, rnv_u32 a0, rnv_u32 a1, rnv_u32 a2, rnv_u32 a3,
                    rnv_u32 c0, rnv_u32 c1, rnv_u32 c2, rnv_u32 c3,
                    rnv_u32 e0, rnv_u32 e1, rnv_u32 e2, rnv_u32 e3,
                    const rnv_u32 D0, const rnv_u32 D1)
{
    rnv_u8 *p = d;
    R4_ST4D(p, a0, a1, a2, a3, D0); p += S;
    R4_ST4D(p, a0, a1, a2, a3, D1); p += S;
    {
        rnv_u32 b0 = LV_D(a0, c0), b1 = LV_D(a1, c1), b2 = LV_D(a2, c2), b3 = LV_D(a3, c3);
        R4_ST4D(p, b0, b1, b2, b3, D0); p += S;
        R4_ST4D(p, b0, b1, b2, b3, D1); p += S;
    }
    R4_ST4D(p, c0, c1, c2, c3, D0); p += S;
    R4_ST4D(p, c0, c1, c2, c3, D1); p += S;
    {
        rnv_u32 f0 = LV_D(c0, e0), f1 = LV_D(c1, e1), f2 = LV_D(c2, e2), f3 = LV_D(c3, e3);
        R4_ST4D(p, f0, f1, f2, f3, D0); p += S;
        R4_ST4D(p, f0, f1, f2, f3, D1);
    }
}

AI void r4_lat8_blk(rnv_u8 *d, rnv_u32 P0, rnv_u32 P1, rnv_u32 P2, rnv_u32 P3, const rnv_u32 D0, const rnv_u32 D1)
{
    rnv_u32 a2 = LV_D(P0, P1), a1 = LV_U(P0, a2), a3 = LV_U(a2, P1);
    rnv_u32 Ma = LV_U(P0, P2), Me = LV_U(P1, P3);
    rnv_u32 c2 = LV_D(Ma, Me), c1 = LV_U(Ma, c2), c3 = LV_U(c2, Me);
    rnv_u32 p0 = P0;
    rnv_u8 *p = d;
    R4_ST4D(p, p0, a1, a2, a3, D0); p += S;
    R4_ST4D(p, p0, a1, a2, a3, D1); p += S;
    {
        rnv_u32 b0 = LV_D(p0, Ma), b1 = LV_D(a1, c1), b2 = LV_D(a2, c2), b3 = LV_D(a3, c3);
        R4_ST4D(p, b0, b1, b2, b3, D0); p += S;
        R4_ST4D(p, b0, b1, b2, b3, D1); p += S;
    }
    R4_ST4D(p, Ma, c1, c2, c3, D0); p += S;
    R4_ST4D(p, Ma, c1, c2, c3, D1); p += S;
    {
        rnv_u32 e2 = LV_D(P2, P3), e1 = LV_U(P2, e2), e3 = LV_U(e2, P3);
        rnv_u32 f0 = LV_D(Ma, P2), f1 = LV_D(c1, e1), f2 = LV_D(c2, e2), f3 = LV_D(c3, e3);
        R4_ST4D(p, f0, f1, f2, f3, D0); p += S;
        R4_ST4D(p, f0, f1, f2, f3, D1);
    }
}

/* LAT8 strip decoder: K consecutive blocks on one row (bx .. bx + K - 1).
 * Fast loop when all K blocks share their top row (all_top != 0: 98% of interior transition blocks). */
AI const rnv_u8 *r4_lat8_strip_impl(rnv_u8 *d, rnv_u32 *crn, rnv_u8 *rowm, const rnv_u8 *s3,
                                    rnv_u32 *rgt, int bx, int K, int all_top, const rnv_u32 D0, const rnv_u32 D1)
{
    rnv_u32 P0 = rgt[0], P2 = rgt[1];
    int i;
    if (all_top) {
        for (i = 0; i < K; i++, bx++, d += 16) {
            rnv_u32 P1 = crn[bx + 1];
            rnv_u32 P3 = LDW(s3); s3 += 4;
            crn[bx] = P2;
            r4_lat8_blk(d, P0, P1, P2, P3, D0, D1);
            P0 = P1; P2 = P3;
        }
    } else {
        for (i = 0; i < K; i++, bx++, d += 16) {
            rnv_u32 P1 = (rowm[bx] | rowm[bx + 1]) ? crn[bx + 1] : (s3 += 4, LDW(s3 - 4));
            rnv_u32 P3 = LDW(s3); s3 += 4;
            crn[bx] = P2;
            r4_lat8_blk(d, P0, P1, P2, P3, D0, D1);
            P0 = P1; P2 = P3;
        }
    }
    crn[bx] = P2;
    rgt[0] = P0; rgt[1] = P2;
    return s3;
}

static __attribute__((noinline)) const rnv_u8 *r4_lat8_strip_n(rnv_u8 *d, rnv_state *s, const rnv_u8 *s3, rnv_u32 *rgt, int bxk)
{
    return r4_lat8_strip_impl(d, s->crn_w, s->rowm, s3, rgt, bxk & 255, (bxk >> 8) & 255, bxk >> 16, 0, 0);
}
static __attribute__((noinline)) const rnv_u8 *r4_lat8_strip_d(rnv_u8 *d, rnv_state *s, const rnv_u8 *s3, rnv_u32 *rgt, int bxk)
{
    return r4_lat8_strip_impl(d, s->crn_w, s->rowm, s3, rgt, bxk & 255, (bxk >> 8) & 255, bxk >> 16, DW0, DW1);
}

AI void r4_lat4_blk(rnv_u8 *d, rnv_u32 P0, rnv_u32 P1, rnv_u32 P2, rnv_u32 P3, rnv_u32 W1, rnv_u32 e5,
                    const rnv_u32 D0, const rnv_u32 D1)
{
    const rnv_u32 CM = 0x00FF00FFu;
    rnv_u32 C01 = LV_U(P0, P1) & CM, C21 = LV_U(P2, P3) & CM;
    rnv_u32 C10 = LV_U(P0, P2) & CM, C12 = LV_U(P1, P3) & CM, C11 = LV_U(C10, C12);
    rnv_u32 a2 = LAT_YW(W1 >> 24) | C01;
    rnv_u32 c0 = LAT_YW((W1 >> 16) & 0xFFu) | C10;
    rnv_u32 c2 = LAT_YW(e5) | C11;
    rnv_u32 c4 = LAT_YW((W1 >> 8) & 0xFFu) | C12;
    rnv_u32 e2 = LAT_YW(W1 & 0xFFu) | C21;
    rnv_u32 a1 = LV_U(P0, a2), a3 = LV_U(a2, P1);
    rnv_u32 c1 = LV_U(c0, c2), c3 = LV_U(c2, c4);
    rnv_u32 e1 = LV_U(P2, e2), e3 = LV_U(e2, P3);
    r4_lat_rows(d, P0, a1, a2, a3, c0, c1, c2, c3, P2, e1, e2, e3, D0, D1);
}

AI const rnv_u8 *r4_lat4_strip_impl(rnv_u8 *d, rnv_u32 *crn, rnv_u8 *rowm, const rnv_u8 *s3,
                                    rnv_u32 *rgt, int bx, int K, int all_top, const rnv_u32 D0, const rnv_u32 D1)
{
    rnv_u32 P0 = rgt[0], P2 = rgt[1];
    int i;
    if (all_top) {
        for (i = 0; i < K; i++, bx++, d += 16) {
            rnv_u32 P1 = crn[bx + 1];
            rnv_u32 W0 = LDW(s3), W1 = LDW(s3 + 4);
            rnv_u32 P3 = (W0 & 0xFFFF00FFu) | ((W0 >> 16) & 0x0000FF00u);
            s3 += 8;
            crn[bx] = P2;
            r4_lat4_blk(d, P0, P1, P2, P3, W1, (W0 >> 8) & 0xFFu, D0, D1);
            P0 = P1; P2 = P3;
        }
    } else {
        for (i = 0; i < K; i++, bx++, d += 16) {
            rnv_u32 P1 = (rowm[bx] | rowm[bx + 1]) ? crn[bx + 1] : (s3 += 4, LDW(s3 - 4));
            rnv_u32 W0 = LDW(s3), W1 = LDW(s3 + 4);
            rnv_u32 P3 = (W0 & 0xFFFF00FFu) | ((W0 >> 16) & 0x0000FF00u);
            s3 += 8;
            crn[bx] = P2;
            r4_lat4_blk(d, P0, P1, P2, P3, W1, (W0 >> 8) & 0xFFu, D0, D1);
            P0 = P1; P2 = P3;
        }
    }
    crn[bx] = P2;
    rgt[0] = P0; rgt[1] = P2;
    return s3;
}

static __attribute__((noinline)) const rnv_u8 *r4_lat4_strip_n(rnv_u8 *d, rnv_state *s, const rnv_u8 *s3, rnv_u32 *rgt, int bxk)
{
    return r4_lat4_strip_impl(d, s->crn_w, s->rowm, s3, rgt, bxk & 255, (bxk >> 8) & 255, bxk >> 16, 0, 0);
}
static __attribute__((noinline)) const rnv_u8 *r4_lat4_strip_d(rnv_u8 *d, rnv_state *s, const rnv_u8 *s3, rnv_u32 *rgt, int bxk)
{
    return r4_lat4_strip_impl(d, s->crn_w, s->rowm, s3, rgt, bxk & 255, (bxk >> 8) & 255, bxk >> 16, DW0, DW1);
}

/* RNV4 BTC2: 16 bytes in aligned s3 = W0 (Y0 Cb0 Y0 Cr0), W1 (Y1 Cb1 Y1 Cr1), M0 (rows 0..3), M1 (rows 4..7). */
static __attribute__((noinline)) void r4_btc2_block(rnv_u8 *d, const rnv_u8 *s3)
{
    rnv_u32 T[4];
    rnv_u32 W0 = LDW(s3), W1 = LDW(s3 + 4);
    rnv_u32 Cm = LV_U(W0, W1) & 0x00FF00FFu;
    const rnv_u8 *m = s3 + 8;
    int r;
    T[0] = W0;
    T[3] = W1;
    T[1] = (W0 & 0xFF000000u) | (W1 & 0x0000FF00u) | Cm;
    T[2] = (W1 & 0xFF000000u) | (W0 & 0x0000FF00u) | Cm;
    _Pragma("GCC unroll 8") for (r = 0; r < 8; r++, d += S) {
        rnv_u32 v = m[r];
        STW(d, T[v >> 6]); STW(d + 4, T[(v >> 4) & 3]); STW(d + 8, T[(v >> 2) & 3]); STW(d + 12, T[v & 3]);
    }
}

/* RNV4 BTC4: 24 bytes in aligned s3 = W0 (Y0 Cb0 Y0 Cr0), W1 (Y3 Cb3 Y3 Cr3), M0..M3 (16 mask bytes). */
static __attribute__((noinline)) void r4_btc4_block(rnv_u8 *d, const rnv_u8 *s3)
{
    rnv_u32 T[16], Cw[7];
    rnv_u32 W0 = LDW(s3), W1 = LDW(s3 + 4);
    int y0 = (int)(W0 >> 24), y3 = (int)(W1 >> 24), Y[4];
    int u0 = (int)((W0 >> 16) & 0xFFu), u3 = (int)((W1 >> 16) & 0xFFu);
    int v0 = (int)(W0 & 0xFFu), v3 = (int)(W1 & 0xFFu);
    const rnv_u8 *m = s3 + 8;
    int r, i, j;
    Y[0] = y0; Y[3] = y3; Y[1] = (5 * y0 + 3 * y3 + 4) >> 3; Y[2] = (3 * y0 + 5 * y3 + 4) >> 3;
    Cw[0] = W0 & 0x00FF00FFu; Cw[6] = W1 & 0x00FF00FFu;
    Cw[1] = LAT_CW((7 * u0 + u3 + 4) >> 3, (7 * v0 + v3 + 4) >> 3);
    Cw[2] = LAT_CW((5 * u0 + 3 * u3 + 4) >> 3, (5 * v0 + 3 * v3 + 4) >> 3);
    Cw[3] = LV_U(W0, W1) & 0x00FF00FFu;
    Cw[4] = LAT_CW((3 * u0 + 5 * u3 + 4) >> 3, (3 * v0 + 5 * v3 + 4) >> 3);
    Cw[5] = LAT_CW((u0 + 7 * u3 + 4) >> 3, (v0 + 7 * v3 + 4) >> 3);
    _Pragma("GCC unroll 4") for (i = 0; i < 4; i++) {
        rnv_u32 yi = (rnv_u32)Y[i] << 24;
        _Pragma("GCC unroll 4") for (j = 0; j < 4; j++) T[(i << 2) | j] = yi | ((rnv_u32)Y[j] << 8) | Cw[i + j];
    }
    _Pragma("GCC unroll 8") for (r = 0; r < 8; r++, d += S, m += 2) {
        rnv_u32 a = m[0], b = m[1];
        STW(d, T[a >> 4]); STW(d + 4, T[a & 15]); STW(d + 8, T[b >> 4]); STW(d + 12, T[b & 15]);
    }
}

/* RNV4 RAW strip: K consecutive aligned 128-byte RAW blocks on one row. */
static __attribute__((noinline)) const rnv_u8 *r4_raw_strip(rnv_u8 *d, const rnv_u8 *s3, int K)
{
    while (K--) {
        copy8r(d, S, s3, 16);
        s3 += 128;
        d += 16;
    }
    return s3;
}
