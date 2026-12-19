// minimp3_rp2.h: the fixed-point minimp3 port the USB host module runs (fw/rp2_codec_bench/minimp3_rp2040/minimp3.h
// in the Zorro2-Tang25k repository, CC0, supplied by the project's author), copied unchanged but for the name of
// its second header, so the emulated codec decodes exactly as the module does. Public domain (CC0 1.0).
#ifndef MINIMP3_H
#define MINIMP3_H
/*
    https://github.com/lieff/minimp3
    To the extent possible under law, the author(s) have dedicated all copyright and related and neighboring rights to this software to the public domain worldwide.
    This software is distributed without any warranty.
    See <http://creativecommons.org/publicdomain/zero/1.0/>.
*/
#include <stdint.h>

#ifdef MINIMP3_FLOAT_OUTPUT
#error minimp3-rp2040 supports only signed 16-bit PCM output
#endif

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#define MINIMP3_MAX_SAMPLES_PER_FRAME (1152*2)

typedef struct
{
    int frame_bytes, frame_offset, channels, hz, layer, bitrate_kbps;
} mp3dec_frame_info_t;

typedef struct
{
    int32_t mdct_overlap[2][9*32], qmf_state[15*2*32];
    int reserv, free_format_bytes;
    unsigned char header[4], reserv_buf[511];
} mp3dec_t;

/* Caller-owned scratch for stack-constrained builds. Fields are internal. */
typedef struct
{
    const uint8_t *buf;
    int pos, limit;
} mp3dec_bits_t;

typedef struct
{
    const uint8_t *sfbtab;
    uint16_t part_23_length, big_values, scalefac_compress;
    uint8_t global_gain, block_type, mixed_block_flag, n_long_sfb, n_short_sfb;
    uint8_t table_select[3], region_count[3], subblock_gain[3];
    uint8_t preflag, scalefac_scale, count1_table, scfsi;
} mp3dec_granule_t;

typedef struct
{
    mp3dec_bits_t bs;
    uint8_t maindata[511 + 2304 + 4]; /* Huffman lookahead */
    mp3dec_granule_t gr_info[4];
    int32_t grbuf[2*576], syn[(18 + 15)*2*32];
    int16_t scf[40];
    uint8_t ist_pos[2][39];
} mp3dec_workspace_t;

void mp3dec_init(mp3dec_t *dec);
typedef int16_t mp3d_sample_t;
int mp3dec_decode_frame(mp3dec_t *dec, const uint8_t *mp3, int mp3_bytes, mp3d_sample_t *pcm, mp3dec_frame_info_t *info);
int mp3dec_decode_frame_with_workspace(mp3dec_t *dec, const uint8_t *mp3, int mp3_bytes,
                                       mp3d_sample_t *pcm, mp3dec_frame_info_t *info,
                                       mp3dec_workspace_t *workspace);

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* MINIMP3_H */
#if defined(MINIMP3_IMPLEMENTATION) && !defined(_MINIMP3_IMPLEMENTATION_GUARD)
#define _MINIMP3_IMPLEMENTATION_GUARD

#include <stdlib.h>
#include <string.h>

#define MAX_FREE_FORMAT_FRAME_SIZE  2304    /* more than ISO spec's */
#ifndef MAX_FRAME_SYNC_MATCHES
#define MAX_FRAME_SYNC_MATCHES      10
#endif /* MAX_FRAME_SYNC_MATCHES */

#define MAX_BITRESERVOIR_BYTES      511
#define SHORT_BLOCK_TYPE            2
#define STOP_BLOCK_TYPE             3
#define MODE_MONO                   3
#define MODE_JOINT_STEREO           1
#define HDR_SIZE                    4
#define HDR_IS_MONO(h)              (((h[3]) & 0xC0) == 0xC0)
#define HDR_IS_MS_STEREO(h)         (((h[3]) & 0xE0) == 0x60)
#define HDR_IS_FREE_FORMAT(h)       (((h[2]) & 0xF0) == 0)
#define HDR_IS_CRC(h)               (!((h[1]) & 1))
#define HDR_TEST_PADDING(h)         ((h[2]) & 0x2)
#define HDR_TEST_MPEG1(h)           ((h[1]) & 0x8)
#define HDR_TEST_NOT_MPEG25(h)      ((h[1]) & 0x10)
#define HDR_TEST_I_STEREO(h)        ((h[3]) & 0x10)
#define HDR_TEST_MS_STEREO(h)       ((h[3]) & 0x20)
#define HDR_GET_STEREO_MODE(h)      (((h[3]) >> 6) & 3)
#define HDR_GET_STEREO_MODE_EXT(h)  (((h[3]) >> 4) & 3)
#define HDR_GET_LAYER(h)            (((h[1]) >> 1) & 3)
#define HDR_GET_BITRATE(h)          ((h[2]) >> 4)
#define HDR_GET_SAMPLE_RATE(h)      (((h[2]) >> 2) & 3)
#define HDR_GET_MY_SAMPLE_RATE(h)   (HDR_GET_SAMPLE_RATE(h) + (((h[1] >> 3) & 1) + ((h[1] >> 4) & 1))*3)
#define HDR_IS_FRAME_576(h)         ((h[1] & 14) == 2)
#define HDR_IS_LAYER_1(h)           ((h[1] & 6) == 6)

#define BITS_DEQUANTIZER_OUT        -1

#define MINIMP3_MIN(a, b)           ((a) > (b) ? (b) : (a))
#define MINIMP3_MAX(a, b)           ((a) < (b) ? (b) : (a))

typedef mp3dec_bits_t bs_t;
typedef mp3dec_granule_t L3_gr_info_t;

static void bs_init(bs_t *bs, const uint8_t *data, int bytes)
{
    bs->buf   = data;
    bs->pos   = 0;
    bs->limit = bytes*8;
}

static uint32_t get_bits(bs_t *bs, int n)
{
    uint32_t next, cache = 0, s = bs->pos & 7;
    int shl = n + s;
    const uint8_t *p = bs->buf + (bs->pos >> 3);
    if ((bs->pos += n) > bs->limit)
        return 0;
    next = *p++ & (255 >> s);
    while ((shl -= 8) > 0)
    {
        cache |= next << shl;
        next = *p++;
    }
    return cache | (next >> -shl);
}

static int hdr_valid(const uint8_t *h)
{
    return h[0] == 0xff &&
        ((h[1] & 0xF0) == 0xf0 || (h[1] & 0xFE) == 0xe2) &&
        (HDR_GET_LAYER(h) != 0) &&
        (HDR_GET_BITRATE(h) != 15) &&
        (HDR_GET_SAMPLE_RATE(h) != 3);
}

static int hdr_compare(const uint8_t *h1, const uint8_t *h2)
{
    return hdr_valid(h2) &&
        ((h1[1] ^ h2[1]) & 0xFE) == 0 &&
        ((h1[2] ^ h2[2]) & 0x0C) == 0 &&
        !(HDR_IS_FREE_FORMAT(h1) ^ HDR_IS_FREE_FORMAT(h2));
}

static unsigned hdr_bitrate_kbps(const uint8_t *h)
{
    static const uint8_t halfrate[2][3][15] = {
        { { 0,4,8,12,16,20,24,28,32,40,48,56,64,72,80 }, { 0,4,8,12,16,20,24,28,32,40,48,56,64,72,80 }, { 0,16,24,28,32,40,48,56,64,72,80,88,96,112,128 } },
        { { 0,16,20,24,28,32,40,48,56,64,80,96,112,128,160 }, { 0,16,24,28,32,40,48,56,64,80,96,112,128,160,192 }, { 0,16,32,48,64,80,96,112,128,144,160,176,192,208,224 } },
    };
    return 2*halfrate[!!HDR_TEST_MPEG1(h)][HDR_GET_LAYER(h) - 1][HDR_GET_BITRATE(h)];
}

static unsigned hdr_sample_rate_hz(const uint8_t *h)
{
    static const unsigned g_hz[3] = { 44100, 48000, 32000 };
    return g_hz[HDR_GET_SAMPLE_RATE(h)] >> (int)!HDR_TEST_MPEG1(h) >> (int)!HDR_TEST_NOT_MPEG25(h);
}

/**
 * Returns the number of PCM samples per channel stored in one frame.
 * Layer I always has 384 samples; Layer II always has 1152. Layer III has
 * 1152 samples for MPEG-1 and 576 for MPEG-2/MPEG-2.5.
 * @param h pointer to a 4-byte frame header
 * @return samples per channel
 */
static unsigned hdr_frame_samples(const uint8_t *h)
{
    return HDR_IS_LAYER_1(h) ? 384 : (1152 >> (int)HDR_IS_FRAME_576(h));
}

/**
 * Computes the frame length in bytes, including the 4-byte header but not the
 * padding slot (see hdr_padding). Free-format frames (bitrate index 0) do not
 * carry their length, so free_format_size is returned for them.
 * @param h pointer to a 4-byte frame header
 * @param free_format_size fallback frame length for free-format streams
 * @return frame length in bytes
 */
static int hdr_frame_bytes(const uint8_t *h, int free_format_size)
{
    int frame_bytes = hdr_frame_samples(h)*hdr_bitrate_kbps(h)*125/hdr_sample_rate_hz(h);
    if (HDR_IS_LAYER_1(h))
    {
        frame_bytes &= ~3; /* slot align */
    }
    return frame_bytes ? frame_bytes : free_format_size;
}

static int hdr_padding(const uint8_t *h)
{
    return HDR_TEST_PADDING(h) ? (HDR_IS_LAYER_1(h) ? 4 : 1) : 0;
}


static int L3_read_side_info(bs_t *bs, L3_gr_info_t *gr, const uint8_t *hdr)
{
    static const uint8_t g_scf_long[8][23] = {
        { 6,6,6,6,6,6,8,10,12,14,16,20,24,28,32,38,46,52,60,68,58,54,0 },
        { 12,12,12,12,12,12,16,20,24,28,32,40,48,56,64,76,90,2,2,2,2,2,0 },
        { 6,6,6,6,6,6,8,10,12,14,16,20,24,28,32,38,46,52,60,68,58,54,0 },
        { 6,6,6,6,6,6,8,10,12,14,16,18,22,26,32,38,46,54,62,70,76,36,0 },
        { 6,6,6,6,6,6,8,10,12,14,16,20,24,28,32,38,46,52,60,68,58,54,0 },
        { 4,4,4,4,4,4,6,6,8,8,10,12,16,20,24,28,34,42,50,54,76,158,0 },
        { 4,4,4,4,4,4,6,6,6,8,10,12,16,18,22,28,34,40,46,54,54,192,0 },
        { 4,4,4,4,4,4,6,6,8,10,12,16,20,24,30,38,46,56,68,84,102,26,0 }
    };
    static const uint8_t g_scf_short[8][40] = {
        { 4,4,4,4,4,4,4,4,4,6,6,6,8,8,8,10,10,10,12,12,12,14,14,14,18,18,18,24,24,24,30,30,30,40,40,40,18,18,18,0 },
        { 8,8,8,8,8,8,8,8,8,12,12,12,16,16,16,20,20,20,24,24,24,28,28,28,36,36,36,2,2,2,2,2,2,2,2,2,26,26,26,0 },
        { 4,4,4,4,4,4,4,4,4,6,6,6,6,6,6,8,8,8,10,10,10,14,14,14,18,18,18,26,26,26,32,32,32,42,42,42,18,18,18,0 },
        { 4,4,4,4,4,4,4,4,4,6,6,6,8,8,8,10,10,10,12,12,12,14,14,14,18,18,18,24,24,24,32,32,32,44,44,44,12,12,12,0 },
        { 4,4,4,4,4,4,4,4,4,6,6,6,8,8,8,10,10,10,12,12,12,14,14,14,18,18,18,24,24,24,30,30,30,40,40,40,18,18,18,0 },
        { 4,4,4,4,4,4,4,4,4,4,4,4,6,6,6,8,8,8,10,10,10,12,12,12,14,14,14,18,18,18,22,22,22,30,30,30,56,56,56,0 },
        { 4,4,4,4,4,4,4,4,4,4,4,4,6,6,6,6,6,6,10,10,10,12,12,12,14,14,14,16,16,16,20,20,20,26,26,26,66,66,66,0 },
        { 4,4,4,4,4,4,4,4,4,4,4,4,6,6,6,8,8,8,12,12,12,16,16,16,20,20,20,26,26,26,34,34,34,42,42,42,12,12,12,0 }
    };
    static const uint8_t g_scf_mixed[8][40] = {
        { 6,6,6,6,6,6,6,6,6,8,8,8,10,10,10,12,12,12,14,14,14,18,18,18,24,24,24,30,30,30,40,40,40,18,18,18,0 },
        { 12,12,12,4,4,4,8,8,8,12,12,12,16,16,16,20,20,20,24,24,24,28,28,28,36,36,36,2,2,2,2,2,2,2,2,2,26,26,26,0 },
        { 6,6,6,6,6,6,6,6,6,6,6,6,8,8,8,10,10,10,14,14,14,18,18,18,26,26,26,32,32,32,42,42,42,18,18,18,0 },
        { 6,6,6,6,6,6,6,6,6,8,8,8,10,10,10,12,12,12,14,14,14,18,18,18,24,24,24,32,32,32,44,44,44,12,12,12,0 },
        { 6,6,6,6,6,6,6,6,6,8,8,8,10,10,10,12,12,12,14,14,14,18,18,18,24,24,24,30,30,30,40,40,40,18,18,18,0 },
        { 4,4,4,4,4,4,6,6,4,4,4,6,6,6,8,8,8,10,10,10,12,12,12,14,14,14,18,18,18,22,22,22,30,30,30,56,56,56,0 },
        { 4,4,4,4,4,4,6,6,4,4,4,6,6,6,6,6,6,10,10,10,12,12,12,14,14,14,16,16,16,20,20,20,26,26,26,66,66,66,0 },
        { 4,4,4,4,4,4,6,6,4,4,4,6,6,6,8,8,8,12,12,12,16,16,16,20,20,20,26,26,26,34,34,34,42,42,42,12,12,12,0 }
    };

    unsigned tables, scfsi = 0;
    int main_data_begin, part_23_sum = 0;
    int gr_count = HDR_IS_MONO(hdr) ? 1 : 2;
    int sr_idx = HDR_GET_MY_SAMPLE_RATE(hdr); sr_idx -= (sr_idx != 0);

    if (HDR_TEST_MPEG1(hdr))
    {
        gr_count *= 2;
        main_data_begin = get_bits(bs, 9);
        scfsi = get_bits(bs, 7 + gr_count);
    } else
    {
        main_data_begin = get_bits(bs, 8 + gr_count) >> gr_count;
    }

    do
    {
        if (HDR_IS_MONO(hdr))
        {
            scfsi <<= 4;
        }
        gr->part_23_length = (uint16_t)get_bits(bs, 12);
        part_23_sum += gr->part_23_length;
        gr->big_values = (uint16_t)get_bits(bs,  9);
        if (gr->big_values > 288)
        {
            return -1;
        }
        gr->global_gain = (uint8_t)get_bits(bs, 8);
        gr->scalefac_compress = (uint16_t)get_bits(bs, HDR_TEST_MPEG1(hdr) ? 4 : 9);
        gr->sfbtab = g_scf_long[sr_idx];
        gr->n_long_sfb  = 22;
        gr->n_short_sfb = 0;
        if (get_bits(bs, 1))
        {
            gr->block_type = (uint8_t)get_bits(bs, 2);
            if (!gr->block_type)
            {
                return -1;
            }
            gr->mixed_block_flag = (uint8_t)get_bits(bs, 1);
            gr->region_count[0] = 7;
            gr->region_count[1] = 255;
            if (gr->block_type == SHORT_BLOCK_TYPE)
            {
                scfsi &= 0x0F0F;
                if (!gr->mixed_block_flag)
                {
                    gr->region_count[0] = 8;
                    gr->sfbtab = g_scf_short[sr_idx];
                    gr->n_long_sfb = 0;
                    gr->n_short_sfb = 39;
                } else
                {
                    gr->sfbtab = g_scf_mixed[sr_idx];
                    gr->n_long_sfb = HDR_TEST_MPEG1(hdr) ? 8 : 6;
                    gr->n_short_sfb = 30;
                }
            }
            tables = get_bits(bs, 10);
            tables <<= 5;
            gr->subblock_gain[0] = (uint8_t)get_bits(bs, 3);
            gr->subblock_gain[1] = (uint8_t)get_bits(bs, 3);
            gr->subblock_gain[2] = (uint8_t)get_bits(bs, 3);
        } else
        {
            gr->block_type = 0;
            gr->mixed_block_flag = 0;
            tables = get_bits(bs, 15);
            gr->region_count[0] = (uint8_t)get_bits(bs, 4);
            gr->region_count[1] = (uint8_t)get_bits(bs, 3);
            gr->region_count[2] = 255;
        }
        gr->table_select[0] = (uint8_t)(tables >> 10);
        gr->table_select[1] = (uint8_t)((tables >> 5) & 31);
        gr->table_select[2] = (uint8_t)((tables) & 31);
        gr->preflag = HDR_TEST_MPEG1(hdr) ? get_bits(bs, 1) : (gr->scalefac_compress >= 500);
        gr->scalefac_scale = (uint8_t)get_bits(bs, 1);
        gr->count1_table = (uint8_t)get_bits(bs, 1);
        gr->scfsi = (uint8_t)((scfsi >> 12) & 15);
        scfsi <<= 4;
        gr++;
    } while(--gr_count);

    if (part_23_sum + bs->pos > bs->limit + main_data_begin*8)
    {
        return -1;
    }

    return main_data_begin;
}

static void L3_read_scalefactors(uint8_t *scf, uint8_t *ist_pos, const uint8_t *scf_size, const uint8_t *scf_count, bs_t *bitbuf, int scfsi)
{
    int i, k;
    for (i = 0; i < 4 && scf_count[i]; i++, scfsi *= 2)
    {
        int cnt = scf_count[i];
        if (scfsi & 8)
        {
            memcpy(scf, ist_pos, cnt);
        } else
        {
            int bits = scf_size[i];
            if (!bits)
            {
                memset(scf, 0, cnt);
                memset(ist_pos, 0, cnt);
            } else
            {
                int max_scf = (scfsi < 0) ? (1 << bits) - 1 : -1;
                for (k = 0; k < cnt; k++)
                {
                    int s = get_bits(bitbuf, bits);
                    ist_pos[k] = (s == max_scf ? -1 : s);
                    scf[k] = s;
                }
            }
        }
        ist_pos += cnt;
        scf += cnt;
    }
    scf[0] = scf[1] = scf[2] = 0;
}

/* Hybrid and transform samples use Q22. Split the Q16 coefficient
   into integer and fractional parts, then split the sample into 16-bit
   halves so the Cortex-M0+ needs only native 32-bit multiplication. */
static inline int32_t mp3d_mul_q16(int32_t sample, int32_t coefficient)
{
    uint32_t low = (uint32_t)sample & 65535;
    uint32_t fraction = (uint32_t)coefficient & 65535;
    return (sample >> 16)*(int32_t)fraction +
           (int32_t)((low*fraction + 32768u) >> 16) +
           sample*(coefficient >> 16);
}

/* The Q20 coefficients add a small signed correction to the Q16 product. */
static inline int32_t mp3d_mul_q20(int32_t sample, int32_t coefficient)
{
    int32_t coarse = (coefficient + 8) >> 4;
    int32_t residual = coefficient - coarse*16;
    return mp3d_mul_q16(sample, coarse) +
           (((sample >> 4)*residual + 32768) >> 16);
}

static int32_t L3_stereo_gain(int exponent)
{
    static const int32_t quarter[4] = { 65536, 55109, 46341, 38968 };
    return quarter[exponent & 3] >> (exponent >> 2);
}

static void L3_decode_scalefactors(const uint8_t *hdr, uint8_t *ist_pos, bs_t *bs, const L3_gr_info_t *gr, int16_t *scf, int ch)
{
    static const uint8_t g_scf_partitions[3][28] = {
        { 6,5,5, 5,6,5,5,5,6,5, 7,3,11,10,0,0, 7, 7, 7,0, 6, 6,6,3, 8, 8,5,0 },
        { 8,9,6,12,6,9,9,9,6,9,12,6,15,18,0,0, 6,15,12,0, 6,12,9,6, 6,18,9,0 },
        { 9,9,6,12,9,9,9,9,9,9,12,6,18,18,0,0,12,12,12,0,12, 9,9,6,15,12,9,0 }
    };
    const uint8_t *scf_partition = g_scf_partitions[!!gr->n_short_sfb + !gr->n_long_sfb];
    uint8_t scf_size[4], iscf[40];
    int i, scf_shift = gr->scalefac_scale + 1, gain_exp, scfsi = gr->scfsi;

    if (HDR_TEST_MPEG1(hdr))
    {
        static const uint8_t g_scfc_decode[16] = { 0,1,2,3, 12,5,6,7, 9,10,11,13, 14,15,18,19 };
        int part = g_scfc_decode[gr->scalefac_compress];
        scf_size[1] = scf_size[0] = (uint8_t)(part >> 2);
        scf_size[3] = scf_size[2] = (uint8_t)(part & 3);
    } else
    {
        static const uint8_t g_mod[6*4] = { 5,5,4,4,5,5,4,1,4,3,1,1,5,6,6,1,4,4,4,1,4,3,1,1 };
        int k, modprod, sfc, ist = HDR_TEST_I_STEREO(hdr) && ch;
        sfc = gr->scalefac_compress >> ist;
        for (k = ist*3*4; sfc >= 0; sfc -= modprod, k += 4)
        {
            for (modprod = 1, i = 3; i >= 0; i--)
            {
                scf_size[i] = (uint8_t)(sfc / modprod % g_mod[k + i]);
                modprod *= g_mod[k + i];
            }
        }
        scf_partition += k;
        scfsi = -16;
    }
    L3_read_scalefactors(iscf, ist_pos, scf_size, scf_partition, bs, scfsi);

    if (gr->n_short_sfb)
    {
        int sh = 3 - scf_shift;
#if defined(__clang__) || (defined(__GNUC__) && (__GNUC__ >= 8))
        /* n_long_sfb + n_short_sfb <= 39 by construction (see L3_read_side_info);
           hint it to silence -Wstringop-overflow and drop the bounds branch.
           GCC < 7 has no -Wstringop-overflow to silence, but mishandles the hint
           and reports a bogus -Warray-bounds instead (issue #157), so don't emit
           it there. */
        if ((unsigned)(gr->n_long_sfb + gr->n_short_sfb) >= sizeof(iscf))
            __builtin_unreachable();
#endif
        for (i = 0; i < gr->n_short_sfb; i += 3)
        {
            iscf[gr->n_long_sfb + i + 0] += gr->subblock_gain[0] << sh;
            iscf[gr->n_long_sfb + i + 1] += gr->subblock_gain[1] << sh;
            iscf[gr->n_long_sfb + i + 2] += gr->subblock_gain[2] << sh;
        }
    } else if (gr->preflag)
    {
        static const uint8_t g_preamp[10] = { 1,1,1,1,2,2,3,3,3,2 };
        for (i = 0; i < 10; i++)
        {
            iscf[11 + i] += g_preamp[i];
        }
    }

    gain_exp = gr->global_gain + BITS_DEQUANTIZER_OUT*4 - 210 - (HDR_IS_MS_STEREO(hdr) ? 2 : 0);
    for (i = 0; i < (int)(gr->n_long_sfb + gr->n_short_sfb); i++)
    {
        scf[i] = (int16_t)(gain_exp - (iscf[i] << scf_shift));
    }
}

#include "minimp3_rp2_pow43.h"

/* Power table entries use Q13. The two coarser regions use quadratic
   interpolation and have power-of-two spacing to avoid division. */
static inline uint32_t L3_pow_43(unsigned x)
{
    if (x < 128)
        return mp3d_pow43_small[x];

    const uint32_t *table;
    unsigned index, fraction, shift;
    if (x < 1024)
    {
        x -= 128;
        table = mp3d_pow43_medium;
        shift = 1;
    } else
    {
        x -= 1024;
        table = mp3d_pow43_large;
        shift = 4;
    }
    index = x >> shift;
    fraction = x & ((1u << shift) - 1);
    uint32_t delta = table[index + 1] - table[index];
    uint32_t curvature = table[index + 2] - table[index + 1] - delta;
    uint32_t linear = delta*fraction;
    uint32_t correction = curvature*fraction*((1u << shift) - fraction);
    correction = (correction + (1u << shift)) >> (shift + 1);
    return table[index] + ((linear - correction) >> shift);
}

static inline uint32_t L3_dequantize(unsigned value, int exponent)
{
    static const uint32_t quarter_fraction[4] = { 0, 12400, 27146, 44682 };
    if (!value)
        return 0;

    uint32_t power = L3_pow_43(value);
    uint32_t fraction = quarter_fraction[exponent & 3];
    uint32_t magnitude = power + (power >> 16)*fraction +
                         (((power & 65535)*fraction + 32768u) >> 16);
    int shift = -9 - (exponent >> 2); /* Q13 table to Q22 signal */

    /* Allow ample headroom before the hybrid filter. The minimum
       nonzero value preserves band occupancy for intensity stereo. */
    const uint32_t limit = 4u << 22;
    if (shift > 0)
    {
        if (shift >= 32)
            magnitude = 1;
        else
            magnitude = MINIMP3_MAX(1u, ((magnitude >> (shift - 1)) + 1u) >> 1);
    } else if (shift <= -24 || magnitude > (limit >> -shift))
    {
        magnitude = limit;
    } else
    {
        magnitude <<= -shift;
    }
    return MINIMP3_MIN(magnitude, limit);
}

static inline int32_t L3_signed(uint32_t magnitude, uint32_t sign)
{
    return (int32_t)(magnitude ^ (0u - sign)) + (int32_t)sign;
}

static void L3_huffman(int32_t *dst, bs_t *bs, const L3_gr_info_t *gr_info, const int16_t *scf, int layer3gr_limit)
{
    static const int16_t tabs[] = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        785,785,785,785,784,784,784,784,513,513,513,513,513,513,513,513,256,256,256,256,256,256,256,256,256,256,256,256,256,256,256,256,
        -255,1313,1298,1282,785,785,785,785,784,784,784,784,769,769,769,769,256,256,256,256,256,256,256,256,256,256,256,256,256,256,256,256,290,288,
        -255,1313,1298,1282,769,769,769,769,529,529,529,529,529,529,529,529,528,528,528,528,528,528,528,528,512,512,512,512,512,512,512,512,290,288,
        -253,-318,-351,-367,785,785,785,785,784,784,784,784,769,769,769,769,256,256,256,256,256,256,256,256,256,256,256,256,256,256,256,256,819,818,547,547,275,275,275,275,561,560,515,546,289,274,288,258,
        -254,-287,1329,1299,1314,1312,1057,1057,1042,1042,1026,1026,784,784,784,784,529,529,529,529,529,529,529,529,769,769,769,769,768,768,768,768,563,560,306,306,291,259,
        -252,-413,-477,-542,1298,-575,1041,1041,784,784,784,784,769,769,769,769,256,256,256,256,256,256,256,256,256,256,256,256,256,256,256,256,-383,-399,1107,1092,1106,1061,849,849,789,789,1104,1091,773,773,1076,1075,341,340,325,309,834,804,577,577,532,532,516,516,832,818,803,816,561,561,531,531,515,546,289,289,288,258,
        -252,-429,-493,-559,1057,1057,1042,1042,529,529,529,529,529,529,529,529,784,784,784,784,769,769,769,769,512,512,512,512,512,512,512,512,-382,1077,-415,1106,1061,1104,849,849,789,789,1091,1076,1029,1075,834,834,597,581,340,340,339,324,804,833,532,532,832,772,818,803,817,787,816,771,290,290,290,290,288,258,
        -253,-349,-414,-447,-463,1329,1299,-479,1314,1312,1057,1057,1042,1042,1026,1026,785,785,785,785,784,784,784,784,769,769,769,769,768,768,768,768,-319,851,821,-335,836,850,805,849,341,340,325,336,533,533,579,579,564,564,773,832,578,548,563,516,321,276,306,291,304,259,
        -251,-572,-733,-830,-863,-879,1041,1041,784,784,784,784,769,769,769,769,256,256,256,256,256,256,256,256,256,256,256,256,256,256,256,256,-511,-527,-543,1396,1351,1381,1366,1395,1335,1380,-559,1334,1138,1138,1063,1063,1350,1392,1031,1031,1062,1062,1364,1363,1120,1120,1333,1348,881,881,881,881,375,374,359,373,343,358,341,325,791,791,1123,1122,-703,1105,1045,-719,865,865,790,790,774,774,1104,1029,338,293,323,308,-799,-815,833,788,772,818,803,816,322,292,307,320,561,531,515,546,289,274,288,258,
        -251,-525,-605,-685,-765,-831,-846,1298,1057,1057,1312,1282,785,785,785,785,784,784,784,784,769,769,769,769,512,512,512,512,512,512,512,512,1399,1398,1383,1367,1382,1396,1351,-511,1381,1366,1139,1139,1079,1079,1124,1124,1364,1349,1363,1333,882,882,882,882,807,807,807,807,1094,1094,1136,1136,373,341,535,535,881,775,867,822,774,-591,324,338,-671,849,550,550,866,864,609,609,293,336,534,534,789,835,773,-751,834,804,308,307,833,788,832,772,562,562,547,547,305,275,560,515,290,290,
        -252,-397,-477,-557,-622,-653,-719,-735,-750,1329,1299,1314,1057,1057,1042,1042,1312,1282,1024,1024,785,785,785,785,784,784,784,784,769,769,769,769,-383,1127,1141,1111,1126,1140,1095,1110,869,869,883,883,1079,1109,882,882,375,374,807,868,838,881,791,-463,867,822,368,263,852,837,836,-543,610,610,550,550,352,336,534,534,865,774,851,821,850,805,593,533,579,564,773,832,578,578,548,548,577,577,307,276,306,291,516,560,259,259,
        -250,-2107,-2507,-2764,-2909,-2974,-3007,-3023,1041,1041,1040,1040,769,769,769,769,256,256,256,256,256,256,256,256,256,256,256,256,256,256,256,256,-767,-1052,-1213,-1277,-1358,-1405,-1469,-1535,-1550,-1582,-1614,-1647,-1662,-1694,-1726,-1759,-1774,-1807,-1822,-1854,-1886,1565,-1919,-1935,-1951,-1967,1731,1730,1580,1717,-1983,1729,1564,-1999,1548,-2015,-2031,1715,1595,-2047,1714,-2063,1610,-2079,1609,-2095,1323,1323,1457,1457,1307,1307,1712,1547,1641,1700,1699,1594,1685,1625,1442,1442,1322,1322,-780,-973,-910,1279,1278,1277,1262,1276,1261,1275,1215,1260,1229,-959,974,974,989,989,-943,735,478,478,495,463,506,414,-1039,1003,958,1017,927,942,987,957,431,476,1272,1167,1228,-1183,1256,-1199,895,895,941,941,1242,1227,1212,1135,1014,1014,490,489,503,487,910,1013,985,925,863,894,970,955,1012,847,-1343,831,755,755,984,909,428,366,754,559,-1391,752,486,457,924,997,698,698,983,893,740,740,908,877,739,739,667,667,953,938,497,287,271,271,683,606,590,712,726,574,302,302,738,736,481,286,526,725,605,711,636,724,696,651,589,681,666,710,364,467,573,695,466,466,301,465,379,379,709,604,665,679,316,316,634,633,436,436,464,269,424,394,452,332,438,363,347,408,393,448,331,422,362,407,392,421,346,406,391,376,375,359,1441,1306,-2367,1290,-2383,1337,-2399,-2415,1426,1321,-2431,1411,1336,-2447,-2463,-2479,1169,1169,1049,1049,1424,1289,1412,1352,1319,-2495,1154,1154,1064,1064,1153,1153,416,390,360,404,403,389,344,374,373,343,358,372,327,357,342,311,356,326,1395,1394,1137,1137,1047,1047,1365,1392,1287,1379,1334,1364,1349,1378,1318,1363,792,792,792,792,1152,1152,1032,1032,1121,1121,1046,1046,1120,1120,1030,1030,-2895,1106,1061,1104,849,849,789,789,1091,1076,1029,1090,1060,1075,833,833,309,324,532,532,832,772,818,803,561,561,531,560,515,546,289,274,288,258,
        -250,-1179,-1579,-1836,-1996,-2124,-2253,-2333,-2413,-2477,-2542,-2574,-2607,-2622,-2655,1314,1313,1298,1312,1282,785,785,785,785,1040,1040,1025,1025,768,768,768,768,-766,-798,-830,-862,-895,-911,-927,-943,-959,-975,-991,-1007,-1023,-1039,-1055,-1070,1724,1647,-1103,-1119,1631,1767,1662,1738,1708,1723,-1135,1780,1615,1779,1599,1677,1646,1778,1583,-1151,1777,1567,1737,1692,1765,1722,1707,1630,1751,1661,1764,1614,1736,1676,1763,1750,1645,1598,1721,1691,1762,1706,1582,1761,1566,-1167,1749,1629,767,766,751,765,494,494,735,764,719,749,734,763,447,447,748,718,477,506,431,491,446,476,461,505,415,430,475,445,504,399,460,489,414,503,383,474,429,459,502,502,746,752,488,398,501,473,413,472,486,271,480,270,-1439,-1455,1357,-1471,-1487,-1503,1341,1325,-1519,1489,1463,1403,1309,-1535,1372,1448,1418,1476,1356,1462,1387,-1551,1475,1340,1447,1402,1386,-1567,1068,1068,1474,1461,455,380,468,440,395,425,410,454,364,467,466,464,453,269,409,448,268,432,1371,1473,1432,1417,1308,1460,1355,1446,1459,1431,1083,1083,1401,1416,1458,1445,1067,1067,1370,1457,1051,1051,1291,1430,1385,1444,1354,1415,1400,1443,1082,1082,1173,1113,1186,1066,1185,1050,-1967,1158,1128,1172,1097,1171,1081,-1983,1157,1112,416,266,375,400,1170,1142,1127,1065,793,793,1169,1033,1156,1096,1141,1111,1155,1080,1126,1140,898,898,808,808,897,897,792,792,1095,1152,1032,1125,1110,1139,1079,1124,882,807,838,881,853,791,-2319,867,368,263,822,852,837,866,806,865,-2399,851,352,262,534,534,821,836,594,594,549,549,593,593,533,533,848,773,579,579,564,578,548,563,276,276,577,576,306,291,516,560,305,305,275,259,
        -251,-892,-2058,-2620,-2828,-2957,-3023,-3039,1041,1041,1040,1040,769,769,769,769,256,256,256,256,256,256,256,256,256,256,256,256,256,256,256,256,-511,-527,-543,-559,1530,-575,-591,1528,1527,1407,1526,1391,1023,1023,1023,1023,1525,1375,1268,1268,1103,1103,1087,1087,1039,1039,1523,-604,815,815,815,815,510,495,509,479,508,463,507,447,431,505,415,399,-734,-782,1262,-815,1259,1244,-831,1258,1228,-847,-863,1196,-879,1253,987,987,748,-767,493,493,462,477,414,414,686,669,478,446,461,445,474,429,487,458,412,471,1266,1264,1009,1009,799,799,-1019,-1276,-1452,-1581,-1677,-1757,-1821,-1886,-1933,-1997,1257,1257,1483,1468,1512,1422,1497,1406,1467,1496,1421,1510,1134,1134,1225,1225,1466,1451,1374,1405,1252,1252,1358,1480,1164,1164,1251,1251,1238,1238,1389,1465,-1407,1054,1101,-1423,1207,-1439,830,830,1248,1038,1237,1117,1223,1148,1236,1208,411,426,395,410,379,269,1193,1222,1132,1235,1221,1116,976,976,1192,1162,1177,1220,1131,1191,963,963,-1647,961,780,-1663,558,558,994,993,437,408,393,407,829,978,813,797,947,-1743,721,721,377,392,844,950,828,890,706,706,812,859,796,960,948,843,934,874,571,571,-1919,690,555,689,421,346,539,539,944,779,918,873,932,842,903,888,570,570,931,917,674,674,-2575,1562,-2591,1609,-2607,1654,1322,1322,1441,1441,1696,1546,1683,1593,1669,1624,1426,1426,1321,1321,1639,1680,1425,1425,1305,1305,1545,1668,1608,1623,1667,1592,1638,1666,1320,1320,1652,1607,1409,1409,1304,1304,1288,1288,1664,1637,1395,1395,1335,1335,1622,1636,1394,1394,1319,1319,1606,1621,1392,1392,1137,1137,1137,1137,345,390,360,375,404,373,1047,-2751,-2767,-2783,1062,1121,1046,-2799,1077,-2815,1106,1061,789,789,1105,1104,263,355,310,340,325,354,352,262,339,324,1091,1076,1029,1090,1060,1075,833,833,788,788,1088,1028,818,818,803,803,561,561,531,531,816,771,546,546,289,274,288,258,
        -253,-317,-381,-446,-478,-509,1279,1279,-811,-1179,-1451,-1756,-1900,-2028,-2189,-2253,-2333,-2414,-2445,-2511,-2526,1313,1298,-2559,1041,1041,1040,1040,1025,1025,1024,1024,1022,1007,1021,991,1020,975,1019,959,687,687,1018,1017,671,671,655,655,1016,1015,639,639,758,758,623,623,757,607,756,591,755,575,754,559,543,543,1009,783,-575,-621,-685,-749,496,-590,750,749,734,748,974,989,1003,958,988,973,1002,942,987,957,972,1001,926,986,941,971,956,1000,910,985,925,999,894,970,-1071,-1087,-1102,1390,-1135,1436,1509,1451,1374,-1151,1405,1358,1480,1420,-1167,1507,1494,1389,1342,1465,1435,1450,1326,1505,1310,1493,1373,1479,1404,1492,1464,1419,428,443,472,397,736,526,464,464,486,457,442,471,484,482,1357,1449,1434,1478,1388,1491,1341,1490,1325,1489,1463,1403,1309,1477,1372,1448,1418,1433,1476,1356,1462,1387,-1439,1475,1340,1447,1402,1474,1324,1461,1371,1473,269,448,1432,1417,1308,1460,-1711,1459,-1727,1441,1099,1099,1446,1386,1431,1401,-1743,1289,1083,1083,1160,1160,1458,1445,1067,1067,1370,1457,1307,1430,1129,1129,1098,1098,268,432,267,416,266,400,-1887,1144,1187,1082,1173,1113,1186,1066,1050,1158,1128,1143,1172,1097,1171,1081,420,391,1157,1112,1170,1142,1127,1065,1169,1049,1156,1096,1141,1111,1155,1080,1126,1154,1064,1153,1140,1095,1048,-2159,1125,1110,1137,-2175,823,823,1139,1138,807,807,384,264,368,263,868,838,853,791,867,822,852,837,866,806,865,790,-2319,851,821,836,352,262,850,805,849,-2399,533,533,835,820,336,261,578,548,563,577,532,532,832,772,562,562,547,547,305,275,560,515,290,290,288,258 };
    static const uint8_t tab32[] = { 130,162,193,209,44,28,76,140,9,9,9,9,9,9,9,9,190,254,222,238,126,94,157,157,109,61,173,205 };
    static const uint8_t tab33[] = { 252,236,220,204,188,172,156,140,124,108,92,76,60,44,28,12 };
    static const int16_t tabindex[2*16] = { 0,32,64,98,0,132,180,218,292,364,426,538,648,746,0,1126,1460,1460,1460,1460,1460,1460,1460,1460,1842,1842,1842,1842,1842,1842,1842,1842 };
    static const uint8_t g_linbits[] =  { 0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1,2,3,4,6,8,10,13,4,5,6,7,8,9,11,13 };

#define PEEK_BITS(n)  (bs_cache >> (32 - n))
#define FLUSH_BITS(n) { bs_cache <<= (n); bs_sh += (n); }
#define CHECK_BITS    while (bs_sh >= 0) { bs_cache |= (uint32_t)*bs_next_ptr++ << bs_sh; bs_sh -= 8; }
#define BSPOS         ((bs_next_ptr - bs->buf)*8 - 24 + bs_sh)

    int exponent = 0;
    int ireg = 0, big_val_cnt = gr_info->big_values;
    const uint8_t *sfb = gr_info->sfbtab;
    const uint8_t *bs_next_ptr = bs->buf + bs->pos/8;
    uint32_t bs_cache = (((bs_next_ptr[0]*256u + bs_next_ptr[1])*256u + bs_next_ptr[2])*256u + bs_next_ptr[3]) << (bs->pos & 7);
    int pairs_to_decode, np, bs_sh = (bs->pos & 7) - 8;
    bs_next_ptr += 4;

    while (big_val_cnt > 0)
    {
        int tab_num = gr_info->table_select[ireg];
        int sfb_cnt = gr_info->region_count[ireg++];
        const int16_t *codebook = tabs + tabindex[tab_num];
        int linbits = g_linbits[tab_num];
        if (linbits)
        {
            do
            {
                np = *sfb++ / 2;
                pairs_to_decode = MINIMP3_MIN(big_val_cnt, np);
                exponent = *scf++;
                do
                {
                    int j, w = 5;
                    int leaf = codebook[PEEK_BITS(w)];
                    while (leaf < 0)
                    {
                        FLUSH_BITS(w);
                        w = leaf & 7;
                        leaf = codebook[PEEK_BITS(w) - (leaf >> 3)];
                    }
                    FLUSH_BITS(leaf >> 8);

                    for (j = 0; j < 2; j++, dst++, leaf >>= 4)
                    {
                        int lsb = leaf & 0x0F;
                        if (lsb == 15)
                        {
                            lsb += PEEK_BITS(linbits);
                            FLUSH_BITS(linbits);
                            CHECK_BITS;
                        }
                        *dst = L3_signed(L3_dequantize((unsigned)lsb, exponent), bs_cache >> 31);
                        FLUSH_BITS(lsb ? 1 : 0);
                    }
                    CHECK_BITS;
                } while (--pairs_to_decode);
            } while ((big_val_cnt -= np) > 0 && --sfb_cnt >= 0);
        } else
        {
            do
            {
                np = *sfb++ / 2;
                pairs_to_decode = MINIMP3_MIN(big_val_cnt, np);
                exponent = *scf++;
                do
                {
                    int j, w = 5;
                    int leaf = codebook[PEEK_BITS(w)];
                    while (leaf < 0)
                    {
                        FLUSH_BITS(w);
                        w = leaf & 7;
                        leaf = codebook[PEEK_BITS(w) - (leaf >> 3)];
                    }
                    FLUSH_BITS(leaf >> 8);

                    for (j = 0; j < 2; j++, dst++, leaf >>= 4)
                    {
                        int lsb = leaf & 0x0F;
                        *dst = L3_signed(L3_dequantize((unsigned)lsb, exponent), bs_cache >> 31);
                        FLUSH_BITS(lsb ? 1 : 0);
                    }
                    CHECK_BITS;
                } while (--pairs_to_decode);
            } while ((big_val_cnt -= np) > 0 && --sfb_cnt >= 0);
        }
    }

    uint32_t one = L3_dequantize(1, exponent);
    for (np = 1 - big_val_cnt;; dst += 4)
    {
        const uint8_t *codebook_count1 = (gr_info->count1_table) ? tab33 : tab32;
        int leaf = codebook_count1[PEEK_BITS(4)];
        if (!(leaf & 8))
        {
            leaf = codebook_count1[(leaf >> 3) + (bs_cache << 4 >> (32 - (leaf & 3)))];
        }
        FLUSH_BITS(leaf & 7);
        if (BSPOS > layer3gr_limit)
        {
            break;
        }
#define RELOAD_SCALEFACTOR  if (!--np) { np = *sfb++/2; if (!np) break; one = L3_dequantize(1, *scf++); }
#define DEQ_COUNT1(s) if (leaf & (128 >> s)) { dst[s] = L3_signed(one, bs_cache >> 31); FLUSH_BITS(1) }
        RELOAD_SCALEFACTOR;
        DEQ_COUNT1(0);
        DEQ_COUNT1(1);
        RELOAD_SCALEFACTOR;
        DEQ_COUNT1(2);
        DEQ_COUNT1(3);
        CHECK_BITS;
    }

    bs->pos = layer3gr_limit;
}

static void L3_midside_stereo(int32_t *left, int n)
{
    int i = 0;
    int32_t *right = left + 576;
    for (; i < n; i++)
    {
        int32_t a = left[i];
        int32_t b = right[i];
        left[i] = a + b;
        right[i] = a - b;
    }
}

static void L3_intensity_stereo_band(int32_t *left, int n, int32_t kl, int32_t kr)
{
    int i;
    for (i = 0; i < n; i++)
    {
        left[i + 576] = mp3d_mul_q16(left[i], kr);
        left[i] = mp3d_mul_q16(left[i], kl);
    }
}

static void L3_stereo_top_band(const int32_t *right, const uint8_t *sfb, int nbands, int max_band[3])
{
    int i, k;

    max_band[0] = max_band[1] = max_band[2] = -1;

    for (i = 0; i < nbands; i++)
    {
        for (k = 0; k < sfb[i]; k += 2)
        {
            if (right[k] != 0 || right[k + 1] != 0)
            {
                max_band[i % 3] = i;
                break;
            }
        }
        right += sfb[i];
    }
}

static void L3_stereo_process(int32_t *left, const uint8_t *ist_pos, const uint8_t *sfb, const uint8_t *hdr, int max_band[3], int mpeg2_sh)
{
    static const int32_t g_pan[7*2] = { 0,65536,13849,51687,23988,41548,32768,32768,41548,23988,51687,13849,65536,0 };
    const uint8_t mpeg1 = HDR_TEST_MPEG1(hdr);
    unsigned i, max_pos = mpeg1 ? 7 : 64;

    for (i = 0; sfb[i]; i++)
    {
        unsigned ipos = ist_pos[i];
        if ((int)i > max_band[i % 3] && ipos < max_pos)
        {
            int32_t kl, kr, s = HDR_TEST_MS_STEREO(hdr) ? 92682 : 65536;
            if (mpeg1)
            {
                kl = g_pan[2*ipos];
                kr = g_pan[2*ipos + 1];
            } else
            {
                kl = 65536;
                kr = L3_stereo_gain((int)((ipos + 1) >> 1 << mpeg2_sh));
                if (ipos & 1)
                {
                    kl = kr;
                    kr = 65536;
                }
            }
            L3_intensity_stereo_band(left, sfb[i], mp3d_mul_q16(kl, s), mp3d_mul_q16(kr, s));
        } else if (HDR_TEST_MS_STEREO(hdr))
        {
            L3_midside_stereo(left, sfb[i]);
        }
        left += sfb[i];
    }
}

static void L3_intensity_stereo(int32_t *left, uint8_t *ist_pos, const L3_gr_info_t *gr, const uint8_t *hdr)
{
    int max_band[3], n_sfb = gr->n_long_sfb + gr->n_short_sfb;
    int i, max_blocks = gr->n_short_sfb ? 3 : 1;

    L3_stereo_top_band(left + 576, gr->sfbtab, n_sfb, max_band);
    if (gr->n_long_sfb)
    {
        max_band[0] = max_band[1] = max_band[2] = MINIMP3_MAX(MINIMP3_MAX(max_band[0], max_band[1]), max_band[2]);
    }
    for (i = 0; i < max_blocks; i++)
    {
        int default_pos = HDR_TEST_MPEG1(hdr) ? 3 : 0;
        int itop = n_sfb - max_blocks + i;
        int prev = itop - max_blocks;
        ist_pos[itop] = max_band[i] >= prev ? default_pos : ist_pos[prev];
    }
    L3_stereo_process(left, ist_pos, gr->sfbtab, hdr, max_band, gr[1].scalefac_compress & 1);
}

static void L3_reorder(int32_t *grbuf, int32_t *scratch, const uint8_t *sfb)
{
    int i, len;
    int32_t *src = grbuf, *dst = scratch;

    for (;0 != (len = *sfb); sfb += 3, src += 2*len)
    {
        for (i = 0; i < len; i++, src++)
        {
            *dst++ = src[0*len];
            *dst++ = src[1*len];
            *dst++ = src[2*len];
        }
    }
    memcpy(grbuf, scratch, (dst - scratch)*sizeof(int32_t));
}

static void L3_antialias(int32_t *grbuf, int nbands)
{
    static const int32_t g_aa[2][8] = {
        {899147,924573,995758,1031080,1043876,1047696,1048470,1048569},
        {539488,494647,328600,190750,99168,42956,14888,3880}
    };

    for (; nbands > 0; nbands--, grbuf += 18)
    {
        int i = 0;
        for(; i < 8; i++)
        {
            int32_t u = grbuf[18 + i];
            int32_t d = grbuf[17 - i];
            grbuf[18 + i] = mp3d_mul_q20(u, g_aa[0][i]) - mp3d_mul_q20(d, g_aa[1][i]);
            grbuf[17 - i] = mp3d_mul_q20(u, g_aa[1][i]) + mp3d_mul_q20(d, g_aa[0][i]);
        }
    }
}

static void L3_dct3_9(int32_t *y)
{
    int32_t s0, s1, s2, s3, s4, s5, s6, s7, s8, t0, t2, t4;

    s0 = y[0]; s2 = y[2]; s4 = y[4]; s6 = y[6]; s8 = y[8];
    t0 = s0 + ((s6) >> 1);
    s0 -= s6;
    t4 = mp3d_mul_q20(s4 + s2, 985339);
    t2 = mp3d_mul_q20(s8 + s2, 803256);
    s6 = mp3d_mul_q20(s4 - s8, 182083);
    s4 += s8 - s2;

    s2 = s0 - ((s4) >> 1);
    y[4] = s4 + s0;
    s8 = t0 - t2 + s6;
    s0 = t0 - t4 + t2;
    s4 = t0 + t4 - s6;

    s1 = y[1]; s3 = y[3]; s5 = y[5]; s7 = y[7];

    s3 = mp3d_mul_q20(s3, 908093);
    t0 = mp3d_mul_q20(s5 + s1, 1032646);
    t4 = mp3d_mul_q20(s5 - s7, 358634);
    t2 = mp3d_mul_q20(s1 + s7, 674012);
    s1 = mp3d_mul_q20(s1 - s5 - s7, 908093);

    s5 = t0 - s3 - t2;
    s7 = t4 - s3 - t0;
    s3 = t4 + s3 - t2;

    y[0] = s4 - s7;
    y[1] = s2 + s1;
    y[2] = s0 - s3;
    y[3] = s8 + s5;
    y[5] = s8 - s5;
    y[6] = s0 + s3;
    y[7] = s2 - s1;
    y[8] = s4 + s7;
}

static void L3_imdct36(int32_t *grbuf, int32_t *overlap, const int32_t *window, int nbands)
{
    int i, j;
    static const int32_t g_twid9[18] = {
        773091,831891,884360,930098,968758,1000045,1023721,1039605,1047578,708408,638333,563399,484179,401273,315313,226953,136867,45738
    };

    for (j = 0; j < nbands; j++, grbuf += 18, overlap += 9)
    {
        int32_t co[9], si[9];
        co[0] = -grbuf[0];
        si[0] = grbuf[17];
        for (i = 0; i < 4; i++)
        {
            si[8 - 2*i] =   grbuf[4*i + 1] - grbuf[4*i + 2];
            co[1 + 2*i] =   grbuf[4*i + 1] + grbuf[4*i + 2];
            si[7 - 2*i] =   grbuf[4*i + 4] - grbuf[4*i + 3];
            co[2 + 2*i] = -(grbuf[4*i + 3] + grbuf[4*i + 4]);
        }
        L3_dct3_9(co);
        L3_dct3_9(si);

        si[1] = -si[1];
        si[3] = -si[3];
        si[5] = -si[5];
        si[7] = -si[7];

        i = 0;

        for (; i < 9; i++)
        {
            int32_t ovl  = overlap[i];
            int32_t sum  = mp3d_mul_q20(co[i], g_twid9[9 + i]) + mp3d_mul_q20(si[i], g_twid9[0 + i]);
            overlap[i] = mp3d_mul_q20(co[i], g_twid9[0 + i]) - mp3d_mul_q20(si[i], g_twid9[9 + i]);
            grbuf[i]      = mp3d_mul_q20(ovl, window[0 + i]) - mp3d_mul_q20(sum, window[9 + i]);
            grbuf[17 - i] = mp3d_mul_q20(ovl, window[9 + i]) + mp3d_mul_q20(sum, window[0 + i]);
        }
    }
}

static void L3_idct3(int32_t x0, int32_t x1, int32_t x2, int32_t *dst)
{
    int32_t m1 = mp3d_mul_q20(x1, 908093);
    int32_t a1 = x0 - ((x2) >> 1);
    dst[1] = x0 + x2;
    dst[0] = a1 + m1;
    dst[2] = a1 - m1;
}

static void L3_imdct12(int32_t *x, int32_t *dst, int32_t *overlap)
{
    static const int32_t g_twid3[6] = { 831891,968758,1039605, 638333,401273,136867 };
    int32_t co[3], si[3];
    int i;

    L3_idct3(-x[0], x[6] + x[3], x[12] + x[9], co);
    L3_idct3(x[15], x[12] - x[9], x[6] - x[3], si);
    si[1] = -si[1];

    for (i = 0; i < 3; i++)
    {
        int32_t ovl  = overlap[i];
        int32_t sum  = mp3d_mul_q20(co[i], g_twid3[3 + i]) + mp3d_mul_q20(si[i], g_twid3[0 + i]);
        overlap[i] = mp3d_mul_q20(co[i], g_twid3[0 + i]) - mp3d_mul_q20(si[i], g_twid3[3 + i]);
        dst[i]     = mp3d_mul_q20(ovl, g_twid3[2 - i]) - mp3d_mul_q20(sum, g_twid3[5 - i]);
        dst[5 - i] = mp3d_mul_q20(ovl, g_twid3[5 - i]) + mp3d_mul_q20(sum, g_twid3[2 - i]);
    }
}

static void L3_imdct_short(int32_t *grbuf, int32_t *overlap, int nbands)
{
    for (;nbands > 0; nbands--, overlap += 9, grbuf += 18)
    {
        int32_t tmp[18];
        memcpy(tmp, grbuf, sizeof(tmp));
        memcpy(grbuf, overlap, 6*sizeof(int32_t));
        L3_imdct12(tmp, grbuf + 6, overlap + 6);
        L3_imdct12(tmp + 1, grbuf + 12, overlap + 6);
        L3_imdct12(tmp + 2, overlap, overlap + 6);
    }
}

static void L3_change_sign(int32_t *grbuf)
{
    int b, i;
    for (b = 0, grbuf += 18; b < 32; b += 2, grbuf += 36)
        for (i = 1; i < 18; i += 2)
            grbuf[i] = -grbuf[i];
}

static void L3_imdct_gr(int32_t *grbuf, int32_t *overlap, unsigned block_type, unsigned n_long_bands)
{
    static const int32_t g_mdct_window[2][18] = {
        { 1047578,1039605,1023721,1000045,968758,930098,884360,831891,773091,45738,136867,226953,315313,401273,484179,563399,638333,708408 },
        { 1048576,1048576,1048576,1048576,1048576,1048576,1039605,968758,831891,0,0,0,0,0,0,136867,401273,638333 }
    };
    if (n_long_bands)
    {
        L3_imdct36(grbuf, overlap, g_mdct_window[0], n_long_bands);
        grbuf += 18*n_long_bands;
        overlap += 9*n_long_bands;
    }
    if (block_type == SHORT_BLOCK_TYPE)
        L3_imdct_short(grbuf, overlap, 32 - n_long_bands);
    else
        L3_imdct36(grbuf, overlap, g_mdct_window[block_type == STOP_BLOCK_TYPE], 32 - n_long_bands);
}

static void L3_save_reservoir(mp3dec_t *h, mp3dec_workspace_t *s)
{
    int pos = (s->bs.pos + 7)/8u;
    int remains = s->bs.limit/8u - pos;
    if (remains > MAX_BITRESERVOIR_BYTES)
    {
        pos += remains - MAX_BITRESERVOIR_BYTES;
        remains = MAX_BITRESERVOIR_BYTES;
    }
    if (remains > 0)
    {
        memmove(h->reserv_buf, s->maindata + pos, remains);
    }
    h->reserv = remains;
}

static int L3_restore_reservoir(mp3dec_t *h, bs_t *bs, mp3dec_workspace_t *s, int main_data_begin)
{
    int frame_bytes = (bs->limit - bs->pos)/8;
    int bytes_have = MINIMP3_MIN(h->reserv, main_data_begin);
    memcpy(s->maindata, h->reserv_buf + MINIMP3_MAX(0, h->reserv - main_data_begin), MINIMP3_MIN(h->reserv, main_data_begin));
    memcpy(s->maindata + bytes_have, bs->buf + bs->pos/8, frame_bytes);
    memset(s->maindata + bytes_have + frame_bytes, 0, 4);
    bs_init(&s->bs, s->maindata, bytes_have + frame_bytes);
    return h->reserv >= main_data_begin;
}

static void L3_decode(mp3dec_t *h, mp3dec_workspace_t *s, L3_gr_info_t *gr_info, int nch)
{
    int ch;

    for (ch = 0; ch < nch; ch++)
    {
        int layer3gr_limit = s->bs.pos + gr_info[ch].part_23_length;
        L3_decode_scalefactors(h->header, s->ist_pos[ch], &s->bs, gr_info + ch, s->scf, ch);
        L3_huffman(s->grbuf + 576*ch, &s->bs, gr_info + ch, s->scf, layer3gr_limit);
    }

    if (HDR_TEST_I_STEREO(h->header))
    {
        L3_intensity_stereo(s->grbuf, s->ist_pos[1], gr_info, h->header);
    } else if (HDR_IS_MS_STEREO(h->header))
    {
        L3_midside_stereo(s->grbuf, 576);
    }

    for (ch = 0; ch < nch; ch++, gr_info++)
    {
        int32_t *grbuf = s->grbuf + 576*ch;
        int aa_bands = 31;
        int n_long_bands = (gr_info->mixed_block_flag ? 2 : 0) << (int)(HDR_GET_MY_SAMPLE_RATE(h->header) == 2);

        if (gr_info->n_short_sfb)
        {
            aa_bands = n_long_bands - 1;
            L3_reorder(grbuf + n_long_bands*18, s->syn, gr_info->sfbtab + gr_info->n_long_sfb);
        }

        L3_antialias(grbuf, aa_bands);
        L3_imdct_gr(grbuf, h->mdct_overlap[ch], gr_info->block_type, n_long_bands);
        L3_change_sign(grbuf);
    }
}

static inline int32_t mp3d_bound(int32_t x, int32_t limit)
{
    return MINIMP3_MAX(-limit, MINIMP3_MIN(limit, x));
}

static void mp3d_DCT_II(int32_t *grbuf, int n)
{
    static const int32_t g_sec[24] = {
        10684998,524920,526825,3573137,530025,547880,2157740,540486,594484,1556259,556839,678242,1226247,579971,826440,1019812,611252,1112201,880122,652743,1806117,780703,707588,5348942
    };
    int i, k = 0;
    for (; k < n; k++)
    {
        int32_t t[4][8], *y = grbuf + k;

        for (i = 0; i < 8; i++)
        {
            int32_t x0 = mp3d_bound(y[i*18], 4 << 22);
            int32_t x1 = mp3d_bound(y[(15 - i)*18], 4 << 22);
            int32_t x2 = mp3d_bound(y[(16 + i)*18], 4 << 22);
            int32_t x3 = mp3d_bound(y[(31 - i)*18], 4 << 22);
            int32_t t0 = x0 + x3;
            int32_t t1 = x1 + x2;
            int32_t t2 = mp3d_mul_q20(x1 - x2, g_sec[3*i + 0]);
            int32_t t3 = mp3d_mul_q20(x0 - x3, g_sec[3*i + 1]);
            t[0][i] = t0 + t1;
            t[1][i] = mp3d_mul_q20(t0 - t1, g_sec[3*i + 2]);
            t[2][i] = t3 + t2;
            t[3][i] = mp3d_mul_q20(t3 - t2, g_sec[3*i + 2]);
        }
        for (i = 0; i < 4; i++)
        {
            int32_t *x = t[i];
            int32_t x0 = x[0], x1 = x[1], x2 = x[2], x3 = x[3], x4 = x[4], x5 = x[5], x6 = x[6], x7 = x[7], xt;
            xt = x0 - x7; x0 += x7;
            x7 = x1 - x6; x1 += x6;
            x6 = x2 - x5; x2 += x5;
            x5 = x3 - x4; x3 += x4;
            x4 = x0 - x3; x0 += x3;
            x3 = x1 - x2; x1 += x2;
            x[0] = x0 + x1;
            x[4] = mp3d_mul_q20(x0 - x1, 741455);
            x5 =  x5 + x6;
            x6 = mp3d_mul_q20(x6 + x7, 741455);
            x7 =  x7 + xt;
            x3 = mp3d_mul_q20(x3 + x4, 741455);
            x5 -= mp3d_mul_q20(x7, 208575);  /* rotate by PI/8 */
            x7 += mp3d_mul_q20(x5, 401273);
            x5 -= mp3d_mul_q20(x7, 208575);
            x0 = xt - x6; xt += x6;
            x[1] = mp3d_mul_q20(xt + x7, 534559);
            x[2] = mp3d_mul_q20(x4 + x3, 567485);
            x[3] = mp3d_mul_q20(x0 - x5, 630556);
            x[5] = mp3d_mul_q20(x0 + x5, 943693);
            x[6] = mp3d_mul_q20(x4 - x3, 1370031);
            x[7] = mp3d_mul_q20(xt - x7, 2687412);

        }
        for (i = 0; i < 7; i++, y += 4*18)
        {
            y[0*18] = t[0][i];
            y[1*18] = t[2][i] + t[3][i] + t[3][i + 1];
            y[2*18] = t[1][i] + t[1][i + 1];
            y[3*18] = t[2][i + 1] + t[3][i] + t[3][i + 1];
        }
        y[0*18] = t[0][7];
        y[1*18] = t[2][7] + t[3][7];
        y[2*18] = t[1][7];
        y[3*18] = t[3][7];
    }
}

/* Store the QMF history in Q20 and accumulate the window in Q7 PCM.
   With history bounded to +/-48, the high and low products both fit
   in 32 bits even for the paired sums and largest window coefficient. */
static inline int32_t mp3d_qmf_sample(int32_t sample)
{
    return (mp3d_bound(sample, 48 << 22) + 2) >> 2;
}

static inline int32_t mp3d_window_product(int32_t sample, int32_t window)
{
    return (sample >> 13)*window +
           (((sample & 8191)*window + 4096) >> 13);
}

static inline int16_t mp3d_scale_pcm(int32_t sample)
{
    int32_t pcm = (sample + 64 - (sample < 0)) >> 7;
    return (int16_t)MINIMP3_MAX(-32768, MINIMP3_MIN(32767, pcm));
}

static void mp3d_synth_pair(mp3d_sample_t *pcm, int nch, const int32_t *z)
{
    int32_t a;
    a  = mp3d_window_product((z[14*64] - z[    0]), 29);
    a += mp3d_window_product((z[ 1*64] + z[13*64]), 213);
    a += mp3d_window_product((z[12*64] - z[ 2*64]), 459);
    a += mp3d_window_product((z[ 3*64] + z[11*64]), 2037);
    a += mp3d_window_product((z[10*64] - z[ 4*64]), 5153);
    a += mp3d_window_product((z[ 5*64] + z[ 9*64]), 6574);
    a += mp3d_window_product((z[ 8*64] - z[ 6*64]), 37489);
    a += mp3d_window_product(z[7*64], 75038);
    pcm[0] = mp3d_scale_pcm(a);

    z += 2;
    a  = mp3d_window_product(z[14*64], 104);
    a += mp3d_window_product(z[12*64], 1567);
    a += mp3d_window_product(z[10*64], 9727);
    a += mp3d_window_product(z[ 8*64], 64019);
    a += mp3d_window_product(z[ 6*64], -9975);
    a += mp3d_window_product(z[ 4*64], -45);
    a += mp3d_window_product(z[ 2*64], 146);
    a += mp3d_window_product(z[ 0*64], -5);
    pcm[16*nch] = mp3d_scale_pcm(a);
}

static void mp3d_synth_channel(const int32_t *x, mp3d_sample_t *pcm, int nch, int32_t *lins)
{
    int i;

    static const int32_t g_win[] = {
        -1,26,-31,208,218,401,-519,2063,2000,4788,-5517,7134,5959,35640,-39336,74992,
        -1,24,-35,202,222,347,-581,2080,1952,4425,-5879,7640,5288,33791,-41176,74856,
        -1,21,-38,196,225,294,-645,2087,1893,4063,-6237,8092,4561,31947,-43006,74630,
        -1,19,-41,190,227,244,-711,2085,1822,3705,-6589,8492,3776,30112,-44821,74313,
        -1,17,-45,183,228,197,-779,2075,1739,3351,-6935,8840,2935,28289,-46617,73908,
        -1,16,-49,176,228,153,-848,2057,1644,3004,-7271,9139,2037,26482,-48390,73415,
        -2,14,-53,169,227,111,-919,2032,1535,2663,-7597,9389,1082,24694,-50137,72835,
        -2,13,-58,161,224,72,-991,2001,1414,2330,-7910,9592,70,22929,-51853,72169,
        -2,11,-63,154,221,36,-1064,1962,1280,2006,-8209,9750,-998,21189,-53534,71420,
        -2,10,-68,147,215,2,-1137,1919,1131,1692,-8491,9863,-2122,19478,-55178,70590,
        -3,9,-73,139,208,-29,-1210,1870,970,1388,-8755,9935,-3300,17799,-56778,69679,
        -3,8,-79,132,200,-57,-1283,1817,794,1095,-8998,9966,-4533,16155,-58333,68692,
        -4,7,-85,125,189,-83,-1356,1759,605,814,-9219,9959,-5818,14548,-59838,67629,
        -4,7,-91,117,177,-106,-1428,1698,402,545,-9416,9916,-7154,12980,-61289,66494,
        -5,6,-97,111,163,-127,-1498,1634,185,288,-9585,9838,-8540,11455,-62684,65290
    };
    int32_t *zlin = lins + 15*64;
    const int32_t *w = g_win;

    zlin[4*15]     = mp3d_qmf_sample(x[18*16]);
    zlin[4*15 + 2] = mp3d_qmf_sample(x[0]);
    zlin[4*31]     = mp3d_qmf_sample(x[1 + 18*16]);
    zlin[4*31 + 2] = mp3d_qmf_sample(x[1]);

    mp3d_synth_pair(pcm, nch, lins + 4*15);
    mp3d_synth_pair(pcm + 32*nch, nch, lins + 4*15 + 64);

    for (i = 14; i >= 0; i--)
    {
        int32_t a[2] = { 0, 0 }, b[2] = { 0, 0 };
        const int32_t *forward = zlin + 4*i;
        const int32_t *backward = forward - 15*64;
        zlin[4*i] = mp3d_qmf_sample(x[18*(31 - i)]);
        zlin[4*i + 2] = mp3d_qmf_sample(x[1 + 18*(31 - i)]);
        zlin[4*(i + 16)] = mp3d_qmf_sample(x[1 + 18*(1 + i)]);
        zlin[4*(i - 16) + 2] = mp3d_qmf_sample(x[18*(1 + i)]);

        for (int k = 0; k < 8; k += 2)
        {
            for (int phase = 0; phase < 2; phase++)
            {
                int j = phase*2;
                int32_t f0 = forward[j - k*64];
                int32_t b0 = backward[j + k*64];
                int32_t f1 = forward[j - (k + 1)*64];
                int32_t b1 = backward[j + (k + 1)*64];
                a[phase] += mp3d_window_product(f0, w[0]) - mp3d_window_product(b0, w[1]) +
                            mp3d_window_product(b1, w[3]) - mp3d_window_product(f1, w[2]);
                b[phase] += mp3d_window_product(f0, w[1]) + mp3d_window_product(b0, w[0]) +
                            mp3d_window_product(f1, w[3]) + mp3d_window_product(b1, w[2]);
            }
            w += 4;
        }

        pcm[(15 - i)*nch] = mp3d_scale_pcm(a[0]);
        pcm[(17 + i)*nch] = mp3d_scale_pcm(b[0]);
        pcm[(47 - i)*nch] = mp3d_scale_pcm(a[1]);
        pcm[(49 + i)*nch] = mp3d_scale_pcm(b[1]);
    }
}

static void mp3d_synth_granule(int32_t *qmf_state, int32_t *grbuf, int nbands, int nch, mp3d_sample_t *pcm, int32_t *lins)
{
    int i;
    for (i = 0; i < nch; i++)
    {
        mp3d_DCT_II(grbuf + 576*i, nbands);
    }

    memcpy(lins, qmf_state, sizeof(int32_t)*15*64);
    memset(lins + 15*64, 0, sizeof(int32_t)*64*nbands); /* zero workspace so no uninitialized samples reach qmf_state */

    for (i = 0; i < nbands; i += 2)
    {
        mp3d_synth_channel(grbuf + i, pcm + 32*nch*i, nch, lins + i*64);
        if (nch == 2)
            mp3d_synth_channel(grbuf + 576 + i, pcm + 32*nch*i + 1, nch, lins + i*64 + 1);
    }
    if (nch == 1)
    {
        for (i = 0; i < 15*64; i += 2)
        {
            qmf_state[i] = lins[nbands*64 + i];
        }
    } else
    {
        memcpy(qmf_state, lins + nbands*64, sizeof(int32_t)*15*64);
    }
}

static int hdr_is_null(const uint8_t *hdr)
{
    return !hdr[0] && !hdr[1] && !hdr[2] && !hdr[3];
}

static int hdr_is_id3v1(const uint8_t *hdr, int bytes_left)
{
    /* same signature mp3dec_skip_id3v1() uses; pinning the size to a whole 128-byte tag
       keeps a random "TAG" in audio data from being mistaken for end-of-stream */
    return 128 == bytes_left && !memcmp(hdr, "TAG", 3);
}

static int hdr_is_null_or_tag(const uint8_t *hdr, int bytes_left)
{
    return hdr_is_null(hdr) || hdr_is_id3v1(hdr, bytes_left);
}

/**
 * Verifies that a run of consecutive frame headers all match, so that a sync
 * that only looks like a header can be rejected. The scan ends early (with
 * success) once at least one header matched, either at the end of the buffer
 * or at a trailing null/ID3v1 region.
 * @param hdr pointer to the first 4-byte frame header
 * @param mp3_bytes bytes remaining in the buffer starting at hdr
 * @param frame_bytes free-format frame length to pass through to
 *                    hdr_frame_bytes (see its free_format_size parameter); only
 *                    consulted if a later frame has bitrate index 0
 * @return 1 if the headers match, 0 if a following header differs
 */
static int mp3d_match_frame(const uint8_t *hdr, int mp3_bytes, int frame_bytes)
{
    int i, nmatch;
    for (i = 0, nmatch = 0; nmatch < MAX_FRAME_SYNC_MATCHES; nmatch++)
    {
        /* advance to the start of the next frame */
        i += hdr_frame_bytes(hdr + i, frame_bytes) + hdr_padding(hdr + i);
        /* end of buffer, or trailing null/ID3v1 data: succeed if we already
           matched at least one header */
        if (i + HDR_SIZE > mp3_bytes)
            return nmatch > 0;
        if (hdr_is_null_or_tag(hdr + i, mp3_bytes - i))
            return nmatch > 0;
        /* a following header differs: the first header was not a real sync */
        if (!hdr_compare(hdr, hdr + i))
            return 0;
    }
    return 1;
}

/**
 * Searches a buffer for the first valid MPEG frame and returns its offset. A
 * candidate header is accepted when its computed length walks across up to
 * MAX_FRAME_SYNC_MATCHES matching headers (or, at offset 0, exactly fills the
 * buffer).
 * @param mp3 pointer to the start of the buffer
 * @param mp3_bytes number of bytes available from mp3
 * @param free_format_bytes in/out free-format frame length used while scanning;
 *                           reset to 0 when a candidate is rejected
 * @param ptr_frame_bytes out: length in bytes (including the padding slot) of
 *                           the found frame, or 0 if none was found
 * @return byte offset of the found frame relative to mp3, or mp3_bytes if no
 *         frame was found
 */
static int mp3d_find_frame(const uint8_t *mp3, int mp3_bytes, int *free_format_bytes, int *ptr_frame_bytes)
{
    int i, k;
    for (i = 0; i < mp3_bytes - HDR_SIZE; i++, mp3++)
    {
        if (hdr_valid(mp3))
        {
            int frame_bytes = hdr_frame_bytes(mp3, *free_format_bytes);
            int frame_and_padding = frame_bytes + hdr_padding(mp3);

            /* free-format frame: the header carries no length, so look ahead
               for two more matching headers to derive the frame size */
            for (k = HDR_SIZE; !frame_bytes && k < MAX_FREE_FORMAT_FRAME_SIZE && i + 2*k < mp3_bytes - HDR_SIZE; k++)
            {
                if (hdr_compare(mp3, mp3 + k))
                {
                    int fb = k - hdr_padding(mp3);
                    int nextfb = fb + hdr_padding(mp3 + k);
                    if (i + k + nextfb + HDR_SIZE > mp3_bytes || !hdr_compare(mp3, mp3 + k + nextfb))
                        continue;
                    frame_and_padding = k;
                    frame_bytes = fb;
                    *free_format_bytes = fb;
                }
            }
            if ((frame_bytes && i + frame_and_padding <= mp3_bytes &&
                mp3d_match_frame(mp3, mp3_bytes - i, frame_bytes)) ||
                (!i && frame_and_padding == mp3_bytes))
            {
                *ptr_frame_bytes = frame_and_padding;
                return i;
            }
            *free_format_bytes = 0;
        }
    }
    *ptr_frame_bytes = 0;
    return mp3_bytes;
}

void mp3dec_init(mp3dec_t *dec)
{
    dec->header[0] = 0;
}

/**
 * Decodes one MPEG frame, first locating the next frame and skipping any
 * leading garbage or ID3v2 tag.
 * @param dec decoder state, initialized with mp3dec_init
 * @param mp3 buffer of compressed MPEG data
 * @param mp3_bytes number of bytes available in mp3
 * @param pcm output buffer for PCM samples, or NULL to only inspect the header
 * @param info receives frame metadata; info->frame_bytes is always set to the
 *             number of consumed (or skippable) bytes, even when 0 is returned
 * @param workspace writable scratch for this call, required when pcm is non-NULL
 * @return number of PCM samples per channel, or 0 on error/EOF
 */
int mp3dec_decode_frame_with_workspace(mp3dec_t *dec, const uint8_t *mp3, int mp3_bytes,
                                       mp3d_sample_t *pcm, mp3dec_frame_info_t *info,
                                       mp3dec_workspace_t *workspace)
{
    int i = 0, frame_size = 0;
    const uint8_t *hdr;
    bs_t bs_frame[1];

    if (mp3_bytes > 4 && dec->header[0] == 0xff && hdr_compare(dec->header, mp3))
    {
        frame_size = hdr_frame_bytes(mp3, dec->free_format_bytes) + hdr_padding(mp3);
        if (frame_size != mp3_bytes && (frame_size + HDR_SIZE > mp3_bytes || !hdr_compare(mp3, mp3 + frame_size)))
        {
            frame_size = 0;
        }
    }
    if (!frame_size)
    {
        memset(dec, 0, sizeof(mp3dec_t));
        i = mp3d_find_frame(mp3, mp3_bytes, &dec->free_format_bytes, &frame_size);
        if (!frame_size || i + frame_size > mp3_bytes)
        {
            info->frame_bytes = i;
            return 0;
        }
    }

    hdr = mp3 + i;
    memcpy(dec->header, hdr, HDR_SIZE);
    info->frame_bytes = i + frame_size;
    info->frame_offset = i;
    info->channels = HDR_IS_MONO(hdr) ? 1 : 2;
    info->hz = hdr_sample_rate_hz(hdr);
    info->layer = 4 - HDR_GET_LAYER(hdr);
    info->bitrate_kbps = hdr_bitrate_kbps(hdr);

    if (info->layer != 3)
        return 0;

    if (!pcm)
    {
        return hdr_frame_samples(hdr);
    }

    memset(workspace->ist_pos, 0, sizeof(workspace->ist_pos));
    bs_init(bs_frame, hdr + HDR_SIZE, frame_size - HDR_SIZE);
    if (HDR_IS_CRC(hdr))
    {
        get_bits(bs_frame, 16);
    }

    int main_data_begin = L3_read_side_info(bs_frame, workspace->gr_info, hdr);
    if (main_data_begin < 0 || bs_frame->pos > bs_frame->limit)
    {
        mp3dec_init(dec);
        return 0;
    }
    int success = L3_restore_reservoir(dec, bs_frame, workspace, main_data_begin);
    if (success)
    {
        for (int igr = 0; igr < (HDR_TEST_MPEG1(hdr) ? 2 : 1); igr++, pcm += 576*info->channels)
        {
            memset(workspace->grbuf, 0, sizeof(workspace->grbuf));
            L3_decode(dec, workspace, workspace->gr_info + igr*info->channels, info->channels);
            mp3d_synth_granule(dec->qmf_state, workspace->grbuf, 18, info->channels, pcm, workspace->syn);
        }
    }
    L3_save_reservoir(dec, workspace);
    return success*hdr_frame_samples(dec->header);
}

int mp3dec_decode_frame(mp3dec_t *dec, const uint8_t *mp3, int mp3_bytes, mp3d_sample_t *pcm, mp3dec_frame_info_t *info)
{
    mp3dec_workspace_t workspace;
    return mp3dec_decode_frame_with_workspace(dec, mp3, mp3_bytes, pcm, info, &workspace);
}

#endif /* MINIMP3_IMPLEMENTATION && !_MINIMP3_IMPLEMENTATION_GUARD */
