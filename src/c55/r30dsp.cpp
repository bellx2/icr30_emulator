// r30dsp - board model of the IC-R30 DSP (TMS320C5517). Runs the DSP image (the C5517 boot image,
// run/dsp/R30E1NN_dsp.bin) on top of c55sim (which comes from djx100_emulator).
// Peripherals are added as they are observed. Unknown I/O reads back the value written, and the first access is logged.
#include "r30dsp.h"
#include "c55sim.h"
#include "../../third_party/ambe2-c/decoder/include/blip25.h"

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <mutex>
#include <pthread.h>
#ifdef __APPLE__
#include <pthread/qos.h>
#endif
#include <string>
#include <thread>
#include <vector>

namespace {

// SYSCLK derived from the DSP's divider calculation (0x2C30 = 12.288MHz x 16)
const double SYSCLK = 196.608e6;

void amb_set_ec(int ec);   // the AMBE+2 replacement below (DCR scrambler code)
void amb_set_clear(bool clear);

struct Board : c55::Bus {
    c55::Cpu cpu;
    uint16_t io[0x10000] = {};
    std::map<uint16_t, unsigned> rd_seen, wr_seen;
    FILE *log = nullptr;
    unsigned iolog_lo = 1, iolog_hi = 0;
    int sar_busy = 0;                 // SAR A/D: remaining number of times BUSY is returned after a conversion starts
    uint16_t sar_value[8] = {0x200, 0x200, 0x200, 0x200, 0x200, 0x200, 0x200, 0x200};
    // McSPI (slave, connected to the CPU's SCI1). 32-bit registers: low half = A, high half = A+1
    uint16_t spi_tx = 0xFF, spi_rx = 0, spi_irq = 0;
    bool spi_tx_full = false, spi_rx_full = false;
    FILE *spi_log = nullptr;
    static const int VEC_MCSPI = 9;   // vectors 9 and 11 in the vector table point to the McSPI interrupt handler (0x01D15B)
    static const int VEC_MCBSP_RX = 7;   // 0x01A6E5: reads DRR (0x4000/0x4001)
    static const int VEC_I2S3_TX = 16, VEC_I2S3_RX = 17;
    static const int VEC_I2S2_TX = 14, VEC_I2S2_RX = 15;   // 0x01A4C3 / 0x01A5F2 (RX reads 0x2A29 / 0x2A2D)

    // McBSP: 1 frame = 32 bits. 0x4000 is the 12-bit IF sample of receive chain 0 and 0x4001 that of chain 1 (offset binary)
    uint64_t next_mcbsp = 0, next_i2s = 0;
    r30dsp_if_fn if_fn = nullptr;
    void *if_user = nullptr;
    FILE *if_file = nullptr;
    uint64_t mcbsp_frames = 0;
    // I2S3: audio sent by the DSP (left channel, 48kHz)
    std::vector<int16_t> audio;
    FILE *wav = nullptr;
    uint32_t wav_n = 0;

    uint64_t mcbsp_period() const
    {
        uint32_t clkgdv = io[0x4014] & 0xFF, fper = io[0x4015] & 0xFFF;
        return (uint64_t)(clkgdv + 1) * (fper + 1);
    }
    uint64_t i2s3_period() const
    {
        uint32_t clkdiv = io[0x2B04] & 7, fsdiv = (io[0x2B04] >> 3) & 7;
        return (uint64_t)1 << (clkdiv + 1 + fsdiv + 3);
    }
    void mcbsp_frame()
    {
        uint16_t pair[2] = {2048, 2048};
        if (if_fn) if_fn(if_user, pair);
        else if (if_file) {
            uint8_t b[4];
            if (fread(b, 1, 4, if_file) != 4) { fseek(if_file, 0, SEEK_SET); if (fread(b, 1, 4, if_file) != 4) b[0] = b[1] = b[2] = b[3] = 0; }
            pair[0] = (uint16_t)(b[0] | (b[1] << 8));
            pair[1] = (uint16_t)(b[2] | (b[3] << 8));
        }
        io[0x4000] = pair[0] & 0x0FFF;
        io[0x4001] = pair[1] & 0x0FFF;
        mcbsp_frames++;
        cpu.raise(VEC_MCBSP_RX);
    }
    r30dsp_rx_fn rx_src = nullptr;
    FILE *rx_file = nullptr;
    void *rx_user = nullptr;
    void i2s3_frame()
    {
        int16_t p[2];
        bool have = false;
        if (rx_src) { rx_src(rx_user, p); have = true; }
        else if (rx_file) {   // DSP_RXFILE: a sequence of int16 LE (left, right). 0 after the end
            if (fread(p, 2, 2, rx_file) != 2) p[0] = p[1] = 0;
            have = true;
        }
        if (have) {
            io[0x2B29] = (uint16_t)p[0];   // I2S3 receive, left (upper 16 bits)
            io[0x2B2D] = (uint16_t)p[1];   // right
        }
        cpu.raise(VEC_I2S3_TX);
        cpu.raise(VEC_I2S3_RX);
    }
    short (*mix)(short) = nullptr;
    std::mutex audio_m;
    void push_audio(int16_t s)
    {
        if (mix) s = (int16_t)mix(s);
        std::lock_guard<std::mutex> lk(audio_m);
        if (audio.size() < 48000 * 4) audio.push_back(s);
        if (wav) { fwrite(&s, 2, 1, wav); wav_n++; }
    }

    // repeat: advance to the next event
    void run_until(uint64_t until)
    {
        while (cpu.cycles < until && !cpu.halted) {
            bool mcbsp_on = (io[0x4008] & 1) != 0, i2s_on = (io[0x2B00] & 0x8000) != 0;
            if (mcbsp_on && next_mcbsp <= cpu.cycles) next_mcbsp = cpu.cycles + mcbsp_period();
            if (i2s_on && next_i2s <= cpu.cycles) next_i2s = cpu.cycles + i2s3_period();
            uint64_t t = until;
            if (mcbsp_on && next_mcbsp < t) t = next_mcbsp;
            if (i2s_on && next_i2s < t) t = next_i2s;
            cpu.run(t);
            if (cpu.idle && cpu.cycles < t) cpu.cycles = t;   // during IDLE only time advances
            if (cpu.poll_yield) {                              // the wait loop is spinning idle: skip to the next event
                cpu.poll_yield = false;
                // The DSP state does not change while the loop spins, so it may go past the CPU sync point (until), up to the next frame.
                // An SPI exchange only checks whether the DSP has caught up with the target, so it still holds with the DSP slightly ahead.
                // Stopping at the sync point would make the loop run another pass from there (it ended up at about 6 passes per frame)
                uint64_t nx = UINT64_MAX;
                if (mcbsp_on) nx = std::min(nx, next_mcbsp);
                if (i2s_on) nx = std::min(nx, next_i2s);
                if (nx == UINT64_MAX) nx = t;
                if (cpu.cycles < nx) cpu.cycles = nx;
            }
            if (mcbsp_on && cpu.cycles >= next_mcbsp) { mcbsp_frame(); next_mcbsp += mcbsp_period(); }
            if (i2s_on && cpu.cycles >= next_i2s) {
                i2s3_frame();
                // I2S2 (enabled by bit0 of the 4th byte of 0x0801 for D-STAR) runs at the same 48kHz. The received value is 0
                if (io[0x2A00] & 0x8000) { cpu.raise(VEC_I2S2_TX); cpu.raise(VEC_I2S2_RX); }
                next_i2s += i2s3_period();
            }
        }
    }

    void spi_check_irq()
    {
        if (spi_irq & io[0x351C]) cpu.raise(VEC_MCSPI);
    }

    // Follow the CPU->DSP packets (first byte = length; 0xFF / 0 mean idle) and remember the value of 0x0473 (the DCR scrambler code EC)
    uint8_t pkt[64];
    int pkt_len = 0, pkt_pos = 0;
    void spi_packet(int b)
    {
        if (pkt_pos == 0) {
            if (b == 0xFF || b == 0) return;
            pkt_len = b;
        }
        if (pkt_pos < (int)sizeof pkt) pkt[pkt_pos] = (uint8_t)b;
        if (++pkt_pos < pkt_len) return;
        if (pkt_len == 4 && pkt[1] == 0x73) amb_set_ec((pkt[2] << 8) | pkt[3]);
        pkt_pos = 0;
    }

    // Follow the DSP->CPU DCR status 0E 63 nn 01 UC flag: scrambled calls had 0x20, 0x60 or 0x80 and a clear call 0x40, so a call without 0x20 / 0x80 is taken as clear
    uint8_t rep[6];
    int rep_n = 0;
    void spi_reply(int b)
    {
        if (rep_n == 0 && b != 0x0E) return;
        if (rep_n == 1 && b != 0x63) { rep_n = b == 0x0E; return; }
        rep[rep_n++] = (uint8_t)b;
        if (rep_n < 6) return;
        if (rep[3] == 0x01) amb_set_clear(!(rep[5] & 0xA0));
        rep_n = 0;
    }

    int spi_xfer(int b)
    {
        spi_packet(b & 0xFF);
        int out = spi_tx;
        spi_reply(out & 0xFF);
        spi_tx_full = false;
        spi_rx = (uint16_t)b;
        spi_rx_full = true;
        spi_irq |= 0x0001 | 0x0004;   // TX0_EMPTY | RX0_FULL
        if (spi_log) fprintf(spi_log, "%.6f CPU->DSP %02X DSP->CPU %02X\n", cpu.cycles / SYSCLK, b & 0xFF, out & 0xFF);
        spi_check_irq();
        return out & 0xFF;
    }

    void note(char rw, uint32_t a, uint16_t v)
    {
        auto &m = rw == 'R' ? rd_seen : wr_seen;
        bool first = m[(uint16_t)a]++ == 0;
        if (log && (first || (a >= iolog_lo && a <= iolog_hi)))
            fprintf(log, "%.6f %c %04X %s %04X pc %06X\n", cpu.cycles / SYSCLK, rw, a, rw == 'R' ? "->" : "<-", v, cpu.pc);
    }

    uint16_t io_rd(uint32_t a) override
    {
        a &= 0xFFFF;
        uint16_t v;
        switch (a) {
        case 0x1C22: v = io[a] | 0x0001; break;                               // PLL: locked
        case 0x1C3A: v = io[a] | ((io[a] & 0x0555) << 1); break;             // CLKSTOP1: request -> acknowledge
        case 0x1C3B: v = io[a] | ((io[a] & 0x0049) << 1); break;             // CLKSTOP2
        case 0x1C05: v = 0; break;                                             // PRCR: a peripheral reset completes immediately
        case 0x3514: v = io[a] | 1; break;                                     // McSPI SYSSTATUS: RESETDONE
        case 0x3518: v = spi_irq; break;                                       // McSPI IRQSTATUS
        case 0x3530: v = (spi_rx_full ? 1 : 0) | (spi_tx_full ? 0 : 2) | 4; break;   // CH0STAT: RXS/TXS/EOT
        case 0x353C: v = spi_rx; spi_rx_full = false; break;                  // RX0
        case 0x7014: {                                                         // SARDATA
            int ch = (io[0x7012] >> 12) & 7;
            if (sar_busy) { sar_busy--; v = 0x8000; }
            else v = (uint16_t)((ch << 12) | (sar_value[ch] & 0x3FF));
            break;
        }
        default: v = io[a]; break;
        }
        note('R', a, v);
        return v;
    }

    void io_wr(uint32_t a, uint16_t v) override
    {
        a &= 0xFFFF;
        note('W', a, v);
        if (a == 0x7012 && (v & 0x8000)) sar_busy = 1;                         // SARCTRL ADCSTRT
        if (a == 0x3518) { spi_irq &= (uint16_t)~v; return; }                 // IRQSTATUS: cleared by writing 1
        if (a == 0x3538) { spi_tx = v; spi_tx_full = true; }                   // TX0
        if (a == 0x2B09) push_audio((int16_t)v);                               // I2S3 transmit, left (upper 16 bits)
        io[a] = v;
    }
};

Board *B;
char errbuf[512];

// DSP_BREAK=addr,addr..: print the DSP time and T0/T1/AR1/AC0 each time one of the addresses is reached
void brk_hook(void *, c55::Cpu &cpu, uint32_t addr)
{
    // DSP_BRKT0=seconds: print nothing before that time (to show only the interval of interest for a place that is hit on every sample)
    static const double t0 = getenv("DSP_BRKT0") ? atof(getenv("DSP_BRKT0")) : 0;
    if (cpu.cycles / SYSCLK < t0) return;
    fprintf(stderr, "DSP break %06X: t=%.5f T0=%04X T1=%04X AR1=%04X AC0=%010llX XAR0=%06X XAR5=%06X\n", addr, cpu.cycles / SYSCLK,
            cpu.treg(0), cpu.treg(1),
            (unsigned)(cpu.xar(1) & 0xFFFF), (unsigned long long)(cpu.reg_rd_pub(0) & 0xFFFFFFFFFFull),
            (unsigned)(cpu.xar(0) & 0x7FFFFF), (unsigned)(cpu.xar(5) & 0x7FFFFF));
    // DSP_BRKALL=1: also print the remaining registers and the words AR2 to AR4 point to (for following instruction by instruction)
    static const bool all = getenv("DSP_BRKALL") != nullptr;
    if (all) {
        auto ac = [&](int n) { return (unsigned long long)(cpu.reg_rd_pub(n) & 0xFFFFFFFFFFull); };
        auto xar = [&](int n) { return (unsigned)(cpu.xar(n) & 0x7FFFFF); };
        fprintf(stderr, "    AR2=%06X AR3=%06X AR4=%06X AR6=%06X AR7=%06X *AR2=%04X *AR3=%04X *AR4=%04X\n", xar(2), xar(3), xar(4),
                xar(6), xar(7), cpu.mem[xar(2)], cpu.mem[xar(3)], cpu.mem[xar(4)]);
        fprintf(stderr, "    AC1=%010llX AC2=%010llX AC3=%010llX T2=%04X T3=%04X SP=%04X ST0=%04X ST1=%04X ST2=%04X ST3=%04X\n",
                ac(1), ac(2), ac(3), cpu.treg(2), cpu.treg(3), cpu.r.sp, cpu.r.st0, cpu.r.st1, cpu.r.st2, cpu.r.st3);
    }
    // DSP_BRKMEM=n: print n words from XAR0 (to look into a buffer). DSP_BRKAR=k changes the base to XARk, DSP_BRKBASE=hex to a fixed address
    static int nmem = getenv("DSP_BRKMEM") ? atoi(getenv("DSP_BRKMEM")) : 0;
    static int nar = getenv("DSP_BRKAR") ? atoi(getenv("DSP_BRKAR")) & 7 : 0;
    static long fixed = getenv("DSP_BRKBASE") ? strtol(getenv("DSP_BRKBASE"), nullptr, 16) : -1;
    if (nmem > 0) {
        uint32_t base = fixed >= 0 ? (uint32_t)fixed : cpu.xar(nar) & 0x7FFFFF;
        fprintf(stderr, "  mem:");
        for (int i = 0; i < nmem; i++) fprintf(stderr, " %02X", cpu.mem[(base + i) & 0x7FFFFF] & 0xFFFF);
        fprintf(stderr, "\n");
    }
}

// Replacement of the D-STAR voice synthesis. In c55sim the output of the DSP's synthesis stage (0x01CA54) is off in frequency, so
// at the decoder entry 0x01B843 the 72-bit frame is decoded by ambe2-c into 160 samples (20ms, 8kHz), and
// at 0x01C9B8, on return from the synthesis stage, the output 0x20094 (80 words) is overwritten with the first / second half (*(0x20002) = 0 / 1).
// With the environment variable DSP_VOCODER=1 the DSP's own synthesis is kept (for investigating c55sim)
const uint32_t VOC_ENTRY = 0x01B843, VOC_SYNTH_RET = 0x01C9B8;
blip25_decoder *voc = nullptr;
int16_t voc_pcm[160];
std::set<uint32_t> brk_addrs;

// D-STAR voice frame (AMBE 2400 + FEC 1200), as in the DJ-X100 emulator (c55/djxboard.cpp). The FEC is the 3600x2450 one
// (Golay(24,12) c0, PN-modulated Golay(23,12) c1, c2 11 bits, c3 14 bits) with D-STAR's own interleave: on-air bit j -> bit
// DSTAR_X[j] of codeword DSTAR_W[j] (the table of DSD, dstar_const.h, ISC). Of the 49 bits after the FEC (ambe_d order) bit 24
// is unused; the other 48 are the AMBE+ 2400 bps speech bits in the order ambe2-c takes them.
const uint8_t DSTAR_W[72] = {0, 0, 3, 2, 1, 1, 0, 0, 1, 1, 0, 0, 3, 2, 1, 1, 3, 2, 1, 1, 0, 0, 3, 2,
                             0, 0, 3, 2, 1, 1, 0, 0, 1, 1, 0, 0, 3, 2, 1, 1, 3, 2, 1, 1, 0, 0, 3, 2,
                             0, 0, 3, 2, 1, 1, 0, 0, 1, 1, 0, 0, 3, 2, 1, 1, 3, 3, 2, 1, 0, 0, 3, 3};
const uint8_t DSTAR_X[72] = {10, 22, 11, 9, 10, 22, 11, 23, 8, 20, 9, 21, 10, 8, 9, 21, 8, 6, 7, 19, 8, 20, 9, 7,
                             6, 18, 7, 5, 6, 18, 7, 19, 4, 16, 5, 17, 6, 4, 5, 17, 4, 2, 3, 15, 4, 16, 5, 3,
                             2, 14, 3, 1, 2, 14, 3, 15, 0, 12, 1, 13, 2, 0, 1, 13, 0, 12, 10, 11, 0, 12, 1, 13};

// air: the 9 on-air bytes (each byte is sent LSB first). A frame with an uncorrectable c0 is decoded as a lost frame
void dstar_decode(blip25_decoder *dec, const uint8_t air[9], int16_t pcm[160])
{
    uint32_t c[4] = {0, 0, 0, 0};
    for (int j = 0; j < 72; j++) c[DSTAR_W[j]] |= (uint32_t)((air[j >> 3] >> (j & 7)) & 1) << DSTAR_X[j];
    uint8_t d[49], serial[48];
    int e = blip25_fec_codewords(c, d, nullptr);
    if (e < 0) {
        blip25_decode_lost(dec, pcm);
        return;
    }
    for (int i = 0, n = 0; i < 49; i++)
        if (i != 24) serial[n++] = d[i];
    blip25_decode_ambeplus2400(dec, serial, e, pcm);
}

void voc_hook(c55::Cpu &cpu, uint32_t addr)
{
    if (addr == VOC_ENTRY) {
        // The default silence frame 0x11034 if T0 = 1, the received frame 0x11E46 if 0. 72 words of soft decisions (8 or more = 1)
        // in on-air order, with the LSB of each on-air byte first (word 8k+i is bit 7-i of byte k)
        uint32_t src = cpu.treg(0) ? 0x11034 : 0x11E46;
        uint8_t air[9] = {0};
        for (int j = 0; j < 72; j++)
            if ((cpu.mem[src + j] & 0xFFFF) >= 8) air[j >> 3] |= (uint8_t)(0x80 >> (j & 7));
        dstar_decode(voc, air, voc_pcm);
    } else {
        int half = cpu.mem[0x20002] & 1;
        for (int i = 0; i < 80; i++) cpu.mem[0x20094 + i] = (uint16_t)voc_pcm[half * 80 + i];
    }
}

// Replacement of the voice synthesis for DCR / NXDN etc. (AMBE+2 3600x2450). The reason is the same as for D-STAR.
// At the entry of the per-frame (20ms) routine 0x01B408, the 72 words of soft decisions from 0x10FF (8 or more = 1, in the same order as rate 33 of the AMBE-3000R) are
// error-corrected by ambe2-c into 49 bits, descrambled if there is a scrambler code EC, and decoded into 160 samples. At 0x01B4E6 / 0x01B50B, on return from
// the synthesis of the first / second half (0x037432), the synthesis result 0x10AE (80 words) is overwritten.
// Scrambling: the sequence of a 15-bit LFSR (initial value = EC; output = bit 0, shift right, bit 14 <- bit 0 XOR bit 1) restarts for every 80ms group, and the 49 bits of the k-th frame of
// a group are XORed with the sequence from bit 49k on (confirmed with recordings of real signals with EC 27144 and 23121). EC is the value the CPU sends to the DSP in 0x0473 (overridden by the environment variable DCR_EC)
const uint32_t AMB_ENTRY = 0x01B408, AMB_SYNTH_RET0 = 0x01B4E6, AMB_SYNTH_RET1 = 0x01B50B, AMB_IN = 0x10FF, AMB_OUT = 0x10AE;
blip25_decoder *amb = nullptr;
int16_t amb_pcm[160];
int amb_ec = 0, amb_k = 0;
bool amb_clear = false;   // the DSP reported the current call as not scrambled: play it as is even if an EC is set (as a radio with EC set still hears clear calls)
double amb_last_t = -1;

void amb_set_ec(int ec)
{
    if (!getenv("DCR_EC")) amb_ec = ec & 0x7FFF;
}

void amb_set_clear(bool clear)
{
    amb_clear = clear;
}

void amb_hook(c55::Cpu &cpu, uint32_t addr)
{
    if (addr == AMB_ENTRY) {
        double t = cpu.cycles / SYSCLK;
        amb_k = (amb_last_t >= 0 && t - amb_last_t < 0.025) ? amb_k + 1 : 0;   // back to 0 at a group boundary (a gap of about 35ms)
        amb_last_t = t;
        uint8_t fr[9] = {0}, bits[49];
        for (int j = 0; j < 72; j++)
            if ((cpu.mem[AMB_IN + j] & 0xFFFF) >= 8) fr[j >> 3] |= (uint8_t)(0x80 >> (j & 7));
        if (blip25_fec_3600(fr, bits, nullptr) < 0) {
            blip25_decode_lost(amb, amb_pcm);
            return;
        }
        if (amb_ec && !amb_clear) {
            unsigned st = (unsigned)amb_ec;
            for (int i = 0; i < 49 * (amb_k + 1); i++) {
                int o = st & 1;
                st = (st >> 1) | (((st ^ (st >> 1)) & 1) << 14);
                if (i >= 49 * amb_k) bits[i - 49 * amb_k] ^= (uint8_t)o;
            }
        }
        uint8_t d[7] = {0};
        for (int i = 0; i < 49; i++)
            if (bits[i]) d[i >> 3] |= (uint8_t)(0x80 >> (i & 7));
        blip25_decode_2450(amb, d, amb_pcm);
    } else {
        int half = addr == AMB_SYNTH_RET1;
        for (int i = 0; i < 80; i++) cpu.mem[AMB_OUT + i] = (uint16_t)amb_pcm[half * 80 + i];
    }
}

void dsp_hook(void *u, c55::Cpu &cpu, uint32_t addr)
{
    if (voc && (addr == VOC_ENTRY || addr == VOC_SYNTH_RET)) voc_hook(cpu, addr);
    if (amb && (addr == AMB_ENTRY || addr == AMB_SYNTH_RET0 || addr == AMB_SYNTH_RET1)) amb_hook(cpu, addr);
    if (brk_addrs.count(addr)) brk_hook(u, cpu, addr);
}

std::string read_file(const char *p, bool &ok)
{
    std::ifstream f(p, std::ios::binary);
    ok = (bool)f;
    std::stringstream s;
    s << f.rdbuf();
    return s.str();
}

}  // namespace

extern "C" const char *r30dsp_init(const char *bin, const char *dis, const char *iolog)
{
    delete B;
    B = new Board();
    Board &b = *B;
    b.cpu.bus = &b;
    if (iolog && *iolog) b.log = fopen(iolog, "w");
    if (const char *s = getenv("DSP_IOLOG")) sscanf(s, "%x,%x", &b.iolog_lo, &b.iolog_hi);
    bool ok;
    std::string img = read_file(bin, ok);
    if (!ok) { snprintf(errbuf, sizeof errbuf, "cannot read %s", bin); return errbuf; }
    std::vector<uint8_t> v(img.begin(), img.end());
    if (!b.cpu.load_boot_image(v)) { snprintf(errbuf, sizeof errbuf, "%s: %s", bin, b.cpu.error.c_str()); return errbuf; }
    b.cpu.tolerant = true;
    std::string d = read_file(dis, ok);
    if (!ok) { snprintf(errbuf, sizeof errbuf, "cannot read %s", dis); return errbuf; }
    if (!b.cpu.load_disassembly(d)) {
        snprintf(errbuf, sizeof errbuf, "%s: %s %s", dis, b.cpu.error.c_str(),
                 b.cpu.warnings.empty() ? "" : b.cpu.warnings[0].c_str());
        return errbuf;
    }
    if (getenv("DSP_RING")) b.cpu.ring = new uint32_t[65536]();
    if (const char *s = getenv("DSP_SPILOG")) b.spi_log = fopen(s, "w");
    if (const char *s = getenv("DSP_IFFILE")) b.if_file = fopen(s, "rb");
    if (const char *s = getenv("DSP_RXFILE")) b.rx_file = fopen(s, "rb");
    // DSP_PROF=1: count the executions of each instruction address and print them at exit, most frequent first (for analysis)
    if (getenv("DSP_PROF")) b.cpu.profile = (uint32_t *)calloc(0x1000000, sizeof(uint32_t));
    // The head of the super loop of main (0x01C8D7). After one pass without an interrupt and with none pending, time skips to the next event
    // (the same mechanism as set_poll_point in the DJ-X100 emulator. Disabled with the environment variable DSP_NOPOLL=1)
    if (!getenv("DSP_NOPOLL")) {
        c55::Insn *q = b.cpu.insn_at(0x01C975);
        if (q && q->text.find("CALL #0x012dc6") != std::string::npos) b.cpu.set_poll_point(0x01C975, nullptr, 0);
    }   // 48kHz left / right fed to the I2S3 receive      // sequence of uint16 LE (chain 0, chain 1) pairs
    if (const char *s = getenv("DSP_WAV")) {
        b.wav = fopen(s, "wb");
        if (b.wav) { static const uint8_t hdr[44] = {0}; fwrite(hdr, 1, 44, b.wav); }
    }
    if (const char *s = getenv("DSP_BREAK")) {
        for (const char *q = s; *q;) {
            unsigned a; int n = 0;
            if (sscanf(q, "%x%n", &a, &n) != 1) break;
            b.cpu.set_hook(a, dsp_hook, &b);
            brk_addrs.insert(a);
            q += n;
            if (*q == ',') q++;
        }
    }
    if (!getenv("DSP_VOCODER") || !atoi(getenv("DSP_VOCODER"))) {
        c55::Insn *e = b.cpu.insn_at(VOC_ENTRY), *r = b.cpu.insn_at(VOC_SYNTH_RET);
        if (e && r && e->text.find("PSH T2") != std::string::npos && r->text.find("*(#020000h)") != std::string::npos) {
            static blip25_decoder dec;
            blip25_init(&dec);
            voc = &dec;
            b.cpu.set_hook(VOC_ENTRY, dsp_hook, &b);
            b.cpu.set_hook(VOC_SYNTH_RET, dsp_hook, &b);
        } else {
            fprintf(stderr, "DSP: voice synthesis patch points not found (different DSP image version)\n");
        }
        c55::Insn *a = b.cpu.insn_at(AMB_ENTRY), *a0 = b.cpu.insn_at(AMB_SYNTH_RET0), *a1 = b.cpu.insn_at(AMB_SYNTH_RET1);
        if (a && a0 && a1 && a->text.find("PSH T2") != std::string::npos && a0->text.find("MOV T0,AR6") != std::string::npos
            && a1->text.find("MOV #0,T1") != std::string::npos) {
            static blip25_decoder dec;
            blip25_init(&dec);
            amb = &dec;
            if (getenv("DCR_EC")) amb_ec = atoi(getenv("DCR_EC")) & 0x7FFF;
            b.cpu.set_hook(AMB_ENTRY, dsp_hook, &b);
            b.cpu.set_hook(AMB_SYNTH_RET0, dsp_hook, &b);
            b.cpu.set_hook(AMB_SYNTH_RET1, dsp_hook, &b);
        } else {
            fprintf(stderr, "DSP: AMBE+2 synthesis patch points not found (different DSP image version)\n");
        }
    }
    b.cpu.reset();
    return nullptr;
}

// ---- Parallel execution: the DSP runs in a separate thread and follows the CPU time (modeled on the DJ-X100 emulator) ----
// The DSP never advances past the target cycle published by the CPU. For an SPI exchange the CPU waits until the DSP is within 256 cycles of the target and
// exchanges with execution stopped (the same sync condition as dsp_sync in sequential execution).
std::thread dsp_th;
std::atomic<unsigned long long> dsp_target{0}, dsp_done{0};
std::atomic<bool> dsp_stop{false}, dsp_threaded{false};
std::mutex dsp_run_m;

void dsp_loop()
{
#ifdef __APPLE__
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);   // put it on a performance core
#endif
    while (!dsp_stop.load()) {
        unsigned long long t = dsp_target.load(), d = dsp_done.load();
        if (t > d + 256 && !B->cpu.halted) {
            std::lock_guard<std::mutex> lk(dsp_run_m);
            // advance to the absolute time (idle-loop skipping can leave the DSP ahead of the target)
            if (B->cpu.cycles < t) B->run_until(t);
            dsp_done = t;
        } else {
            std::this_thread::yield();
        }
    }
}

void dsp_catch_up()
{
    while (dsp_threaded.load() && dsp_done.load() + 256 < dsp_target.load() && !B->cpu.halted)
        std::this_thread::yield();
}

extern "C" int r30dsp_spi_xfer(int b)
{
    if (!B) return 0xFF;
    if (!dsp_threaded.load()) return B->spi_xfer(b);
    dsp_catch_up();
    std::lock_guard<std::mutex> lk(dsp_run_m);
    int r = B->spi_xfer(b);
    // If idle-loop skipping has left the DSP ahead of the target, the receive interrupt is not handled until the target catches up, which breaks the SPI exchange
    // (in sequential execution it is handled within 256 cycles). Advance the DSP a little right after the exchange so that it handles the interrupt
    unsigned long long t = std::max<unsigned long long>(B->cpu.cycles, dsp_target.load());
    if (!B->cpu.halted) B->run_until(t + 256);
    return r;
}

extern "C" void r30dsp_run(unsigned long long cycles)
{
    if (B && !B->cpu.halted) B->run_until(B->cpu.cycles + cycles);
}

// Advance to the absolute time t in DSP cycles (does nothing if already ahead)
extern "C" void r30dsp_run_to(unsigned long long t)
{
    if (B && !B->cpu.halted && B->cpu.cycles < t) B->run_until(t);
}

extern "C" void r30dsp_start_thread(void)
{
    if (!B || dsp_threaded.load()) return;
    dsp_threaded = true;
    dsp_th = std::thread(dsp_loop);
}

extern "C" void r30dsp_set_target(unsigned long long cycles)
{
    if (cycles > dsp_target.load()) dsp_target = cycles;
}

static void stop_thread()
{
    if (!dsp_threaded.load()) return;
    dsp_stop = true;
    if (dsp_th.joinable()) dsp_th.join();
    dsp_threaded = false;
}

extern "C" void r30dsp_set_if_source(r30dsp_if_fn fn, void *user)
{
    if (B) { B->if_fn = fn; B->if_user = user; }
}

extern "C" void r30dsp_set_rx_source(r30dsp_rx_fn fn, void *user)
{
    if (B) { B->rx_src = fn; B->rx_user = user; }
}

extern "C" void r30dsp_set_audio_mix(short (*fn)(short))
{
    if (B) B->mix = fn;
}

extern "C" int r30dsp_audio(int16_t *out, int max)
{
    if (!B) return 0;
    std::lock_guard<std::mutex> lk(B->audio_m);
    int n = (int)std::min<size_t>((size_t)max, B->audio.size());
    std::copy(B->audio.begin(), B->audio.begin() + n, out);
    B->audio.erase(B->audio.begin(), B->audio.begin() + n);
    return n;
}

extern "C" void r30dsp_close(void)
{
    stop_thread();
    if (B && B->wav) {
        // WAV header (48kHz, mono, 16-bit)
        uint32_t n = B->wav_n * 2, sr = 48000, br = 96000, x;
        fseek(B->wav, 0, SEEK_SET);
        fwrite("RIFF", 1, 4, B->wav); x = 36 + n; fwrite(&x, 4, 1, B->wav); fwrite("WAVEfmt ", 1, 8, B->wav);
        x = 16; fwrite(&x, 4, 1, B->wav); uint16_t h[2] = {1, 1}; fwrite(h, 2, 2, B->wav);
        fwrite(&sr, 4, 1, B->wav); fwrite(&br, 4, 1, B->wav);
        uint16_t h2[2] = {2, 16}; fwrite(h2, 2, 2, B->wav); fwrite("data", 1, 4, B->wav); fwrite(&n, 4, 1, B->wav);
        fclose(B->wav);
        B->wav = nullptr;
    }
}

extern "C" void r30dsp_status(r30dsp_stat *s)
{
    memset(s, 0, sizeof *s);
    if (!B) return;
    std::lock_guard<std::mutex> lk(dsp_run_m);
    s->dsp_pc = B->cpu.pc;
    s->cycles = B->cpu.cycles;
    s->insns = B->cpu.insns;
    s->halted = B->cpu.halted;
    s->idle = B->cpu.idle;
    s->mcbsp_frames = B->mcbsp_frames;
    s->audio_samples = B->wav_n;
    snprintf(s->error, sizeof s->error, "%s", B->cpu.error.c_str());
}

extern "C" void r30dsp_report(FILE *f)
{
    if (!B) return;
    stop_thread();
    fprintf(f, "idle-loop skips: %llu\n", (unsigned long long)B->cpu.poll_yields);
    if (B->cpu.profile) {
        std::vector<std::pair<uint32_t, uint32_t>> v;
        for (uint32_t a = 0; a < 0x1000000; a++) if (B->cpu.profile[a]) v.push_back({B->cpu.profile[a], a});
        std::sort(v.rbegin(), v.rend());
        // DSP_PROF=1 prints the top 40; any other value is taken as a file name and everything is written there (used to list the instructions executed)
        const char *pf = getenv("DSP_PROF");
        FILE *out = strcmp(pf, "1") ? fopen(pf, "w") : nullptr;
        for (size_t i = 0; i < v.size() && (out || i < 40); i++) {
            c55::Insn *q = B->cpu.insn_at(v[i].second);
            fprintf(out ? out : f, "  %06X %10u %s\n", v[i].second, v[i].first, q ? q->text.c_str() : "");
        }
        if (out) fclose(out);
    }
    fprintf(f, "I/O read :");
    for (auto &e : B->rd_seen) fprintf(f, " %04X(%u)", e.first, e.second);
    fprintf(f, "\nI/O write:");
    for (auto &e : B->wr_seen) fprintf(f, " %04X(%u)", e.first, e.second);
    fprintf(f, "\n");
    if (B->cpu.ring && getenv("DSP_CALLPATH")) {
        // print only the CALL/RET/branch instructions of the execution history, oldest first
        std::vector<std::string> path;
        for (uint32_t i = B->cpu.ring_i - 1; i != B->cpu.ring_i - 65535 && path.size() < 80; i--) {
            uint32_t pa = B->cpu.ring[i & 65535];
            c55::Insn *q = B->cpu.insn_at(pa);
            if (q && (q->text.find("CALL") != std::string::npos || q->text.find("RET") != std::string::npos ||
                      q->text.find("BCC") != std::string::npos)) {
                char b[200];
                snprintf(b, sizeof b, "  %06X %s", pa, q->text.c_str());
                path.push_back(b);
            }
        }
        for (auto it = path.rbegin(); it != path.rend(); ++it) fprintf(f, "%s\n", it->c_str());
    }
    if (B->cpu.ring) {
        fprintf(f, "last pcs:");
        for (int i = 32; i > 0; i--) fprintf(f, " %06X", B->cpu.ring[(B->cpu.ring_i - i) & 65535]);
        fprintf(f, "\n");
    }
    fprintf(f, "IER0 %04X IER1 %04X IFR0 %04X IFR1 %04X ST1 %04X IVPD %04X\n", B->cpu.r.ier0, B->cpu.r.ier1,
            B->cpu.r.ifr0, B->cpu.r.ifr1, B->cpu.r.st1, B->cpu.r.ivpd);
    if (B->log) fflush(B->log);
    if (const char *path = getenv("DSP_MEMDUMP")) {
        // write out the DSP internal memory (256K words) as BE 16-bit values
        FILE *m = fopen(path, "wb");
        for (uint32_t i = 0; m && i < 0x40000; i++) { uint16_t w = B->cpu.mem[i]; fputc(w >> 8, m); fputc(w & 0xFF, m); }
        // followed by the external memory 0x600000-0x60FFFF (words)
        for (uint32_t i = 0x600000; m && i < 0x610000; i++) { uint16_t w = B->cpu.mem[i]; fputc(w >> 8, m); fputc(w & 0xFF, m); }
        if (m) fclose(m);
    }
}
