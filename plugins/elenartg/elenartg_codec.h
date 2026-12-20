// ElenaRTG: the codec link (registers CDC_*, docs/registers.md section 6e of the Elena RTG repository) with a
// model of the USB host module behind it, for the emulated board. MP3 jobs only: the module's own decoder
// (minimp3_rp2.h, the fixed-point minimp3 port it runs) decodes the file the job names in SDRAM, through the same
// 8 KB input window as the firmware (fw/rp2_codec_bench/src/codec_fx.c), so the samples are those the card gives.
// They go into the ring at CDC_DST in pieces of up to 4 KB, each only when the ring has room for it (the module's
// credits), at `speed` times the playing rate (the Pico 2 at 270 MHz decodes several times faster than real time;
// ELENARTG_CODEC_SPEED). A JPEG start sets REFUSED, so the JPEG datatype falls back to the system's decoder.
// As the real module (fw/rp2040_usbhost/src/clink.c), it sees an ABORT only when it next waits (for ring room, or
// for input every 4 KB), goes on with the old job until then, its packets landing in whatever job the card runs,
// and its 'Z' then ends whatever job the card runs; a START that came meanwhile is lost with it.
// Stream jobs (gateware 1.5 CAPS.CODEC_STREAM, firmware 0103; docs/registers.md section 6g): CDC_SRC/CDC_LEN are an
// input ring the host fills while the job runs (CDC_IN), the module reads it in order through its 8 KB window
// (CDC_IRD), asks again ('W', STARVED) when the host is behind, and reads the end of the file only after CDC_OP.END.
// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef ELENARTG_CODEC_H
#define ELENARTG_CODEC_H

#include <cstdint>
#include <deque>
#include <memory>
#include <vector>

struct ElenartgCodec {
    static constexpr uint16_t K_FWVER = 0x0103;       // the module firmware it stands for (stream jobs)
    static constexpr uint32_t MASK = 0x7FFFFF;        // 23-bit SDRAM addresses and ring counters

    bool enabled = true;                              // CAPS.CODEC, LINK_UP (ELENARTG_CODEC=0 turns it off)
    double speed = 4.0;                               // the module's output, times the playing rate

    // registers
    uint16_t ctrl = 0, fmt = 1;
    bool busy = false, done = false, err = false, refused = false, starved = false;
    uint32_t src = 0, len = 0, dst = 0, dlen = 0, rd = 0, wr = 0;
    uint16_t src_hi = 0, len_hi = 0, dst_hi = 0, dlen_hi = 0, rd_hi = 0, wr_lo_copy = 0;
    uint16_t rate = 0, chans = 0;
    bool stream = false, s_end = false;               // stream mode (section 6g): the card's job, END seen
    uint32_t in = 0, ird = 0;                         // CDC_IN, CDC_IRD
    uint16_t in_hi = 0, ird_lo_copy = 0;
    uint32_t jobs = 0, aborts = 0, killed = 0, stray = 0;     // statistics; killed, stray: the abort race

    ElenartgCodec();
    ~ElenartgCodec();
    void reset();
    // offsets $00B0-$00DE; vram is the board's 8 MB SDRAM
    bool owns(uint32_t o) const { return (o >= 0x00B0 && o <= 0x00DE) || (o >= 0x00F0 && o <= 0x00F6); }
    uint16_t read(uint32_t o);
    uint16_t write_base(uint32_t o) const;            // as ElenartgCore::write_base
    void write(uint32_t o, uint16_t v, unsigned be, std::vector<uint8_t> &vram);
    // the module's work for ns of board time
    void step(uint64_t ns, std::vector<uint8_t> &vram);
    bool irq() const { return done && (ctrl & 1); }

private:
    struct Dec;
    std::unique_ptr<Dec> d;
    std::deque<std::vector<uint8_t>> pending;         // packets decoded, waiting for ring room
    double budget = 0;                                // bytes the module may send now
    // the module: a job in hand, an ABORT it has not seen yet, a 'J' waiting until it is free
    bool mod_active = false, unaware = false, pend = false;
    size_t unaware_in = 0;                            // its input position when the ABORT came
    std::vector<uint8_t> pend_in;
    bool pend_stream = false;
    std::vector<uint8_t> *ram = nullptr;              // the board's SDRAM, for a stream job's input
    void start(unsigned type, bool stream, std::vector<uint8_t> &vram);
    void module_take(std::vector<uint8_t> &&file, bool stream);   // the module takes a 'J'
    void module_end(bool ok);                         // its 'Z': ends the card's running job, whichever
    enum { FR_OK, FR_END, FR_WAIT };
    int decode_frame();                               // one frame into pending; FR_END at the end of the input,
                                                      // FR_WAIT: a stream job waits for the host ('W')
    size_t in_at() const;                             // the module's input position
};

#endif
