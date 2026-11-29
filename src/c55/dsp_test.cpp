// dsp_test: runs the IC-R30 DSP image standalone
//   dsp_test image.bin listing.dis [Mcycles=100] [iolog] [packet ...]
// packet is a string of hex bytes (e.g. "080100000080 0001" is given without the space, as "0801000000800001").
// One packet is sent to McSPI per 1 Mcycle, followed by 0xFF bytes to read the DSP's reply.
// With the environment variable POLL=1, replies keep being read every 1 Mcycle after all the packets have been sent.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "r30dsp.h"

static void send_packet(const char *hex)
{
    printf("CPU->DSP %s :", hex);
    for (size_t i = 0; i + 1 < strlen(hex); i += 2) {
        char b[3] = {hex[i], hex[i + 1], 0};
        int r = r30dsp_spi_xfer((int)strtoul(b, 0, 16));
        printf(" %02X", r);
        r30dsp_run(1500);   // about the transfer time of one byte
    }
    printf(" | reply:");
    for (int i = 0; i < 32; i++) {
        int r = r30dsp_spi_xfer(0xFF);
        printf(" %02X", r);
        r30dsp_run(1500);
        if (r == 0xFF && i > 0) break;
    }
    printf("\n");
}

int main(int argc, char **argv)
{
    if (argc < 3) { fprintf(stderr, "usage: dsp_test image.bin listing.dis [Mcycles] [iolog] [packet...]\n"); return 2; }
    const char *e = r30dsp_init(argv[1], argv[2], argc > 4 ? argv[4] : "dsp_io.log");
    if (e) { fprintf(stderr, "init: %s\n", e); return 1; }
    double mc = argc > 3 ? atof(argv[3]) : 100;
    int next = 5;
    r30dsp_stat st;
    for (int i = 0; i < (int)(mc * 10); i++) {
        r30dsp_run(100000);
        if (i >= 10 && i % 10 == 0 && next < argc) send_packet(argv[next++]);
        else if (i >= 10 && i % 10 == 0 && getenv("POLL")) {
            // keep reading the DSP's replies after the packets have been sent (prints anything other than 0xFF)
            int r = r30dsp_spi_xfer(0xFF);
            if (r != 0xFF) {
                printf("%.3f s reply: %02X", i * 100000 / 196.608e6, r);
                for (int k = 0; k < 64; k++) {
                    r30dsp_run(1500);
                    r = r30dsp_spi_xfer(0xFF);
                    if (r == 0xFF) break;
                    printf(" %02X", r);
                }
                printf("\n");
            }
        }
        r30dsp_status(&st);
        if (st.halted) break;
    }
    r30dsp_status(&st);
    printf("pc %06X cycles %llu insns %llu halted %d idle %d %s\n", st.dsp_pc, st.cycles, st.insns, st.halted, st.idle, st.error);
    printf("mcbsp frames %llu audio samples %llu\n", st.mcbsp_frames, st.audio_samples);
    r30dsp_report(stdout);
    r30dsp_close();
    return 0;
}
