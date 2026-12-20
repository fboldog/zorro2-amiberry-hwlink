// ElenaRTG: the codec link and a model of the USB host module (elenartg_codec.h).
// SPDX-License-Identifier: GPL-3.0-or-later
#include "elenartg_codec.h"

#include <algorithm>
#include <cstring>

#include "elenartg_regs.h"

// the module's decoder, its public names its own so nothing else linked in can clash
#define mp3dec_init z2mp3_init
#define mp3dec_decode_frame z2mp3_decode_frame
#define mp3dec_decode_frame_with_workspace z2mp3_decode_frame_ws
#define MINIMP3_IMPLEMENTATION
#include "minimp3_rp2.h"

static constexpr size_t FX_BUF = 8192;                // the firmware's input window (codec_fx.c)
static constexpr size_t MAXPAY = 4096;                // the link's largest packet

struct ElenartgCodec::Dec {
    mp3dec_t dec;
    mp3dec_workspace_t ws;
    int16_t pcm[MINIMP3_MAX_SAMPLES_PER_FRAME];
    std::vector<uint8_t> in;                          // the job's file, as the module reads it over the link
    size_t in_pos = 0, left = 0, off = 0;
    bool eof = false, first = true;
    bool stream = false, filling = false;             // a stream job; the window is being refilled
    uint32_t s_src = 0, s_len = 0;                    // its input ring
    uint8_t buf[FX_BUF];
};

static uint16_t bw(uint16_t old, uint16_t v, unsigned be)
{
    uint16_t m = (be & 2 ? 0xFF00 : 0) | (be & 1 ? 0x00FF : 0);
    return static_cast<uint16_t>((old & ~m) | (v & m));
}

ElenartgCodec::ElenartgCodec() : d(new Dec) { reset(); }
ElenartgCodec::~ElenartgCodec() = default;

void ElenartgCodec::reset()
{
    ctrl = 0, fmt = 1;
    busy = done = err = refused = starved = false;
    stream = s_end = false;
    in = ird = 0;
    in_hi = ird_lo_copy = 0;
    pend_stream = false;
    src = len = dst = dlen = rd = wr = 0;
    src_hi = len_hi = dst_hi = dlen_hi = rd_hi = wr_lo_copy = 0;
    rate = chans = 0;
    pending.clear();
    budget = 0;
    mod_active = unaware = pend = false;
    pend_in.clear();
}

uint16_t ElenartgCodec::read(uint32_t o)
{
    switch (o) {
    case Z2R_REG_CDC_CTRL:   return ctrl;
    case Z2R_REG_CDC_STATUS:
        return static_cast<uint16_t>((busy ? Z2R_CDC_STATUS_BUSY : 0) | (done ? Z2R_CDC_STATUS_DONE : 0) |
                                     (err ? Z2R_CDC_STATUS_ERR : 0) | (refused ? Z2R_CDC_STATUS_REFUSED : 0) |
                                     (starved ? Z2R_CDC_STATUS_STARVED : 0) |
                                     (enabled ? Z2R_CDC_STATUS_LINK_UP : 0));
    case Z2R_REG_CDC_SRC_HI:  return static_cast<uint16_t>(src >> 16);
    case Z2R_REG_CDC_SRC_LO:  return static_cast<uint16_t>(src);
    case Z2R_REG_CDC_LEN_HI:  return static_cast<uint16_t>(len >> 16);
    case Z2R_REG_CDC_LEN_LO:  return static_cast<uint16_t>(len);
    case Z2R_REG_CDC_DST_HI:  return static_cast<uint16_t>(dst >> 16);
    case Z2R_REG_CDC_DST_LO:  return static_cast<uint16_t>(dst);
    case Z2R_REG_CDC_DLEN_HI: return static_cast<uint16_t>(dlen >> 16);
    case Z2R_REG_CDC_DLEN_LO: return static_cast<uint16_t>(dlen);
    case Z2R_REG_CDC_RD_HI:   return static_cast<uint16_t>(rd >> 16);
    case Z2R_REG_CDC_RD_LO:   return static_cast<uint16_t>(rd);
    case Z2R_REG_CDC_WR_HI:   wr_lo_copy = static_cast<uint16_t>(wr); return static_cast<uint16_t>(wr >> 16);
    case Z2R_REG_CDC_WR_LO:   return wr_lo_copy;
    case Z2R_REG_CDC_RATE:    return rate;
    case Z2R_REG_CDC_CHANS:   return chans;
    case Z2R_REG_CDC_FWVER:   return enabled ? K_FWVER : 0;
    case Z2R_REG_CDC_FMT:     return fmt;
    case Z2R_REG_CDC_IN_HI:   return static_cast<uint16_t>(in >> 16);
    case Z2R_REG_CDC_IN_LO:   return static_cast<uint16_t>(in);
    case Z2R_REG_CDC_IRD_HI:  ird_lo_copy = static_cast<uint16_t>(ird); return static_cast<uint16_t>(ird >> 16);
    case Z2R_REG_CDC_IRD_LO:  return ird_lo_copy;
    default:                  return 0;            // OP, W, H
    }
}

uint16_t ElenartgCodec::write_base(uint32_t o) const
{
    switch (o) {
    case Z2R_REG_CDC_SRC_HI:  return src_hi;
    case Z2R_REG_CDC_LEN_HI:  return len_hi;
    case Z2R_REG_CDC_DST_HI:  return dst_hi;
    case Z2R_REG_CDC_DLEN_HI: return dlen_hi;
    case Z2R_REG_CDC_RD_HI:   return rd_hi;
    case Z2R_REG_CDC_IN_HI:   return in_hi;
    case Z2R_REG_CDC_STATUS: case Z2R_REG_CDC_OP: return 0;
    default: return const_cast<ElenartgCodec *>(this)->read(o);
    }
}

void ElenartgCodec::write(uint32_t o, uint16_t v, unsigned be, std::vector<uint8_t> &vram)
{
    auto lo = [&](uint32_t &r, uint16_t hi) { r = (static_cast<uint32_t>(hi & 0x7F) << 16) | bw(static_cast<uint16_t>(r), v, be); };
    switch (o) {
    case Z2R_REG_CDC_CTRL: ctrl = bw(ctrl, v, be) & Z2R_CDC_CTRL_FIELDS; break;
    case Z2R_REG_CDC_STATUS:                                    // W1C, low byte lane
        if (be & 1) {
            if (v & Z2R_CDC_STATUS_DONE) done = false;
            if (v & Z2R_CDC_STATUS_ERR) err = false;
            if (v & Z2R_CDC_STATUS_REFUSED) refused = false;
            if (v & Z2R_CDC_STATUS_STARVED) starved = false;
        }
        break;
    case Z2R_REG_CDC_OP:
        if (!enabled) break;
        if ((be & 1) && (v & Z2R_CDC_OP_ABORT) && busy) {
            busy = false, done = true, err = true;
            if (mod_active && !unaware) unaware = true, unaware_in = in_at();
            aborts++;
        }
        if ((be & 1) && (v & Z2R_CDC_OP_END) && busy && stream) s_end = true;
        if ((be & 1) && (v & Z2R_CDC_OP_START))
            start((v & Z2R_CDC_OP_TYPE_MASK) >> Z2R_CDC_OP_TYPE_SHIFT, (v & Z2R_CDC_OP_STREAM) != 0, vram);
        break;
    case Z2R_REG_CDC_SRC_HI: src_hi = bw(src_hi, v, be); break;
    case Z2R_REG_CDC_SRC_LO: lo(src, src_hi); break;
    case Z2R_REG_CDC_LEN_HI: len_hi = bw(len_hi, v, be); break;
    case Z2R_REG_CDC_LEN_LO: lo(len, len_hi); break;
    case Z2R_REG_CDC_DST_HI: dst_hi = bw(dst_hi, v, be); break;
    case Z2R_REG_CDC_DST_LO: lo(dst, dst_hi); dst &= ~31u; break;
    case Z2R_REG_CDC_DLEN_HI: dlen_hi = bw(dlen_hi, v, be); break;
    case Z2R_REG_CDC_DLEN_LO: lo(dlen, dlen_hi); break;
    case Z2R_REG_CDC_RD_HI: rd_hi = bw(rd_hi, v, be); break;
    case Z2R_REG_CDC_RD_LO: lo(rd, rd_hi); break;
    case Z2R_REG_CDC_FMT: fmt = bw(fmt, v, be) & 7; break;
    case Z2R_REG_CDC_IN_HI: in_hi = bw(in_hi, v, be); break;
    case Z2R_REG_CDC_IN_LO:
        lo(in, in_hi);
        if (busy && stream && ((in - ird) & MASK) > len) {         // the host overran the ring: ERR
            busy = false, done = true, err = true;
            if (mod_active && !unaware) unaware = true, unaware_in = in_at();
        }
        break;
    default: break;
    }
}

void ElenartgCodec::start(unsigned type, bool str, std::vector<uint8_t> &vram)
{
    bool pow2 = dlen >= 4096 && dlen <= 0x400000 && !(dlen & (dlen - 1));
    bool in_ok = str ? len >= 4096 && len <= 0x200000 && !(len & (len - 1)) && !(src & (len - 1)) : len != 0;
    if (busy || type != Z2R_CODEC_TYPE_MP3 || !pow2 || !in_ok) {  // no JPEG decoder here
        refused = true;
        return;
    }
    ram = &vram;
    std::vector<uint8_t> file;
    if (!str) {
        file.resize(len);
        for (uint32_t i = 0; i < len; i++) file[i] = vram[(src + i) & MASK];
    }
    rd = wr = 0;                                      // the host has written RD 0 before
    rate = chans = 0;
    stream = str, s_end = false, in = ird = 0;        // a start resets CDC_IN and CDC_IRD
    busy = true, done = err = false;
    jobs++;
    if (mod_active) {                                 // the module is still on the old job: the 'J' waits
        pend = true;
        pend_in = std::move(file);
        pend_stream = str;
    } else {
        module_take(std::move(file), str);
    }
}

size_t ElenartgCodec::in_at() const { return d->stream ? ird : d->in_pos; }

void ElenartgCodec::module_take(std::vector<uint8_t> &&file, bool str)
{
    d->in = std::move(file);
    d->in_pos = d->left = d->off = 0;
    d->eof = false, d->first = true;
    d->stream = str, d->filling = false, d->s_src = src, d->s_len = len;
    mp3dec_init(&d->dec);
    pending.clear();
    budget = 0;
    mod_active = true, unaware = false;
}

void ElenartgCodec::module_end(bool ok)
{
    if (busy) {                                       // 'Z' 1 at the end of its input, 'Z' 0 after an 'X'
        busy = false, done = true, err = !ok;
        if (unaware) killed++;
    }
    mod_active = unaware = false;
    pending.clear();
    if (pend) {                                       // the 'J' it now takes is for a job its 'Z' has ended
        pend = false;
        pend_in.clear();
    }
}

// one frame of samples into pending, as minimp3fx_decode_io's loop takes it: FR_END when the input is done. A stream
// job reads the input ring as the firmware does (clink.c io_read): what the host has written, never across the ring's
// end, at most a packet at a time; nothing there: 'W', ask again later (FR_WAIT, the window stays half filled); after
// END the read at CDC_IN is the end of the file
int ElenartgCodec::decode_frame()
{
    Dec &x = *d;
    for (;;) {
        if (x.filling || (!x.eof && x.left < 4096)) {
            if (!x.filling) {
                memmove(x.buf, x.buf + x.off, x.left);
                x.off = 0;
                x.filling = true;
            }
            while (!x.eof && x.left < FX_BUF) {
                size_t r;
                if (x.stream) {
                    if (!busy) return FR_END;         // the card's job has ended (ABORT, overrun): no more 'D'
                    uint32_t avail = (in - ird) & MASK, at = ird & (x.s_len - 1);
                    if (!avail && !s_end) { starved = true; return FR_WAIT; }
                    r = std::min<size_t>({FX_BUF - x.left, avail, MAXPAY, x.s_len - at});
                    for (size_t i = 0; i < r; i++) x.buf[x.left + i] = (*ram)[(x.s_src + at + i) & MASK];
                    ird = (ird + static_cast<uint32_t>(r)) & MASK;
                } else {
                    r = std::min(FX_BUF - x.left, x.in.size() - x.in_pos);
                    memcpy(x.buf + x.left, x.in.data() + x.in_pos, r);
                    x.in_pos += r;
                }
                if (r == 0) x.eof = true;
                x.left += r;
            }
            x.filling = false;
        }
        if (x.left == 0) return FR_END;
        mp3dec_frame_info_t fi;
        int n = mp3dec_decode_frame_with_workspace(&x.dec, x.buf + x.off, static_cast<int>(x.left), x.pcm, &fi, &x.ws);
        if (fi.frame_bytes == 0) {
            if (x.eof) return FR_END;
            x.off += x.left, x.left = 0;
            continue;
        }
        x.off += static_cast<size_t>(fi.frame_bytes);
        x.left -= static_cast<size_t>(fi.frame_bytes);
        if (n == 0) continue;
        if (x.first) {
            x.first = false;
            if (busy) rate = static_cast<uint16_t>(fi.hz), chans = static_cast<uint16_t>(fi.channels);
        }
        size_t bytes = static_cast<size_t>(n) * static_cast<size_t>(fi.channels) * 2;
        for (size_t p = 0; p < bytes; p += MAXPAY) {             // io_pcm: packets of up to 4 KB
            size_t k = std::min(MAXPAY, bytes - p);
            std::vector<uint8_t> pkt(k);
            for (size_t i = 0; i < k; i += 2) {
                uint16_t s = static_cast<uint16_t>(x.pcm[(p + i) / 2]);
                pkt[i] = static_cast<uint8_t>(s >> 8), pkt[i + 1] = static_cast<uint8_t>(s);
            }
            pending.push_back(std::move(pkt));
        }
        return FR_OK;
    }
}

void ElenartgCodec::step(uint64_t ns, std::vector<uint8_t> &vram)
{
    if (!mod_active) return;
    double rate_bytes = (rate ? rate : 44100) * (chans ? chans : 2) * 2.0;
    budget += static_cast<double>(ns) * 1e-9 * rate_bytes * speed;
    if (budget > 4.0 * MAXPAY) budget = 4.0 * MAXPAY;
    while (mod_active) {
        if (pending.empty()) {
            int r = decode_frame();
            if (r == FR_END) {                        // the input is done and every sample sent: 'Z' 1
                module_end(true);
                return;
            }
            if (r == FR_WAIT) {                       // 'W': it waits for input, and sees an 'X' now
                if (unaware) module_end(false);
                return;
            }
            continue;
        }
        std::vector<uint8_t> &pkt = pending.front();
        uint32_t used = (wr - rd) & MASK, room = used > dlen ? 0 : dlen - used;     // RD ahead of WR: no credit
        // (the module's credit is what the card's 'K' said, from these registers; after an ABORT they stay)
        if (unaware && (room < pkt.size() || in_at() >= unaware_in + 4096)) {      // it waits: sees 'X'
            module_end(false);
            return;
        }
        if (pkt.size() > room || pkt.size() > budget) return;  // waits for credit, or for its own speed
        if (busy) {                                   // the card takes 'P' only while a job runs
            for (size_t i = 0; i < pkt.size(); i++)
                vram[(dst + ((wr + i) & (dlen - 1))) & MASK] = pkt[i];
            wr = (wr + static_cast<uint32_t>(pkt.size())) & MASK;
            if (unaware) stray++;                     // the old job's samples in the new job's ring
        }
        budget -= static_cast<double>(pkt.size());
        pending.pop_front();
    }
}
