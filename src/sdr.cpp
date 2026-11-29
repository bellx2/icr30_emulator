// sdr - converts SDR IQ into the IF input of the IC-R30 DSP (McBSP: 76.8kHz, real IF in 12-bit offset binary).
// Sources: IQ recording WAV (SDR# / SDR++, uint8 / int16 / float32, RIFF / RF64), rtl_tcp, RTL-SDR (librtlsdr loaded with dlopen).
// The receive frequency follows the firmware's tuning (channel data in CPU RAM). The IF spectrum is not inverted, and
// the position of the displayed frequency (carrier) depends on the mode (standalone DSP tests: 9.6kHz for USB/CW, 12.8kHz for LSB/CW-R).
#include "sdr.h"

#include <arpa/inet.h>
#include <dlfcn.h>
#include <netdb.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <complex>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

typedef std::complex<double> cd;

namespace {

const double FS_IF = 76800.0;      // McBSP frame rate
const double LIVE_RATE = 2457600;  // RTL-SDR sample rate (76.8kHz x 32)
const double LIVE_OFFSET = 250e3;  // a real dongle is tuned slightly off the receive frequency to avoid the DC spike
const double NOISE_DBM = -127.0;   // receive level with noise only (within the channel; handled as in the DJ-X100 emulator)

std::atomic<double> band_floor_hz{0};   // noise density of the whole SDR band (power of a Hann-windowed FFT converted to per-Hz)

// Power of a windowed FFT (the length is a power of 2)
std::vector<double> power_spectrum(const std::vector<cd> &in)
{
    size_t n = in.size();
    std::vector<cd> a(n);
    for (size_t i = 0; i < n; i++) a[i] = in[i] * (0.5 - 0.5 * std::cos(2 * M_PI * (double)i / (double)n));
    for (size_t i = 1, j = 0; i < n; i++) {
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(a[i], a[j]);
    }
    for (size_t len = 2; len <= n; len <<= 1) {
        cd w(std::cos(-2 * M_PI / (double)len), std::sin(-2 * M_PI / (double)len));
        for (size_t i = 0; i < n; i += len) {
            cd u(1, 0);
            for (size_t k = 0; k < len / 2; k++) {
                cd t = a[i + k + len / 2] * u;
                a[i + k + len / 2] = a[i + k] - t;
                a[i + k] += t;
                u *= w;
            }
        }
    }
    std::vector<double> p(n);
    for (size_t i = 0; i < n; i++) p[i] = std::norm(a[i]);
    return p;
}

// ---- Sources ----
struct Source {
    double rate = 0, center = 0;
    bool live = false;
    virtual ~Source() {}
    virtual size_t read(std::vector<cd> &out, size_t n) = 0;   // 0 means the end
    virtual void tune(double) {}
};

struct WavSource : Source {
    FILE *f = nullptr;
    long data_off = 0, data_end = 0;
    int bits = 16, align = 4;
    bool open(const char *path)
    {
        f = fopen(path, "rb");
        if (!f) return false;
        uint8_t h[12];
        if (fread(h, 1, 12, f) != 12 || (memcmp(h, "RIFF", 4) && memcmp(h, "RF64", 4)) || memcmp(h + 8, "WAVE", 4)) return false;
        uint64_t rf64_data = 0;
        for (;;) {
            uint8_t c[8];
            if (fread(c, 1, 8, f) != 8) return false;
            uint32_t sz = c[4] | (c[5] << 8) | (c[6] << 16) | ((uint32_t)c[7] << 24);
            if (!memcmp(c, "ds64", 4)) {
                uint8_t d[28];
                if (fread(d, 1, 28, f) != 28) return false;
                memcpy(&rf64_data, d + 8, 8);
                fseek(f, (long)sz - 28, SEEK_CUR);
            } else if (!memcmp(c, "fmt ", 4)) {
                uint8_t d[16];
                if (fread(d, 1, 16, f) != 16) return false;
                int ch = d[2] | (d[3] << 8);
                rate = d[4] | (d[5] << 8) | (d[6] << 16) | ((uint32_t)d[7] << 24);
                align = d[12] | (d[13] << 8);
                bits = d[14] | (d[15] << 8);
                if (ch != 2) { fprintf(stderr, "SDR: an IQ WAV needs 2 channels\n"); return false; }
                fseek(f, (long)sz - 16, SEEK_CUR);
            } else if (!memcmp(c, "data", 4)) {
                data_off = ftell(f);
                uint64_t len = (sz == 0xFFFFFFFFu && rf64_data) ? rf64_data : sz;
                fseek(f, 0, SEEK_END);
                data_end = std::min<long>(ftell(f), data_off + (long)len);
                fseek(f, data_off, SEEK_SET);
                break;
            } else {
                fseek(f, (long)(sz + (sz & 1)), SEEK_CUR);
            }
        }
        // the center frequency comes from "..._145000000Hz.wav" in the file name
        const char *p = strstr(path, "Hz");
        while (p && p > path && isdigit((unsigned char)p[-1])) p--;
        if (p) center = atof(p);
        return rate > 0;
    }
    size_t read(std::vector<cd> &out, size_t n) override
    {
        std::vector<uint8_t> raw(n * align);
        size_t got = 0;
        while (got < n) {
            long left = data_end - ftell(f);
            if (left < align) fseek(f, data_off, SEEK_SET);   // loop playback
            size_t want = std::min<size_t>(n - got, (size_t)std::max<long>(left, align) / align);
            size_t k = fread(raw.data() + got * align, align, want, f);
            if (k == 0) break;
            got += k;
        }
        out.resize(got);
        for (size_t i = 0; i < got; i++) {
            const uint8_t *s = raw.data() + i * align;
            double re, im;
            if (bits == 8) { re = (s[0] - 127.5) / 128; im = (s[1] - 127.5) / 128; }
            else if (bits == 16) { re = (int16_t)(s[0] | (s[1] << 8)) / 32768.0; im = (int16_t)(s[2] | (s[3] << 8)) / 32768.0; }
            else { float a, b; memcpy(&a, s, 4); memcpy(&b, s + 4, 4); re = a; im = b; }
            out[i] = cd(re, im);
        }
        return got;
    }
};

// Common to live sources (rtl_tcp / USB): a receive thread stores 8-bit IQ in a ring. If there is not enough it waits a little; if too much piles up the oldest part is dropped
struct LiveSource : Source {
    std::mutex m;
    std::condition_variable cv;
    std::deque<uint8_t> ring;
    std::thread th;
    std::atomic<bool> run{true};
    unsigned long long dropped = 0;
    void push(const uint8_t *p, size_t n)
    {
        std::lock_guard<std::mutex> lk(m);
        ring.insert(ring.end(), p, p + n);
        size_t lim = (size_t)(rate * 2 * 1.0);   // up to 1 second
        if (ring.size() > lim) { dropped += ring.size() - lim; ring.erase(ring.begin(), ring.begin() + (long)(ring.size() - lim)); }
        cv.notify_all();
    }
    size_t read(std::vector<cd> &out, size_t n) override
    {
        std::unique_lock<std::mutex> lk(m);
        cv.wait_for(lk, std::chrono::milliseconds(200), [&] { return ring.size() >= 2 * n || !run; });
        size_t k = std::min(n, ring.size() / 2);
        out.resize(k);
        for (size_t i = 0; i < k; i++) {
            double re = (ring[2 * i] - 127.5) / 128, im = (ring[2 * i + 1] - 127.5) / 128;
            out[i] = cd(re, im);
        }
        ring.erase(ring.begin(), ring.begin() + (long)(2 * k));
        if (k == 0) { out.assign(n, cd(0, 0)); return n; }   // fill with no signal on a dropout
        return k;
    }
};

struct RtlTcpSource : LiveSource {
    int fd = -1;
    void cmd(int c, uint32_t v)
    {
        uint8_t b[5] = {(uint8_t)c, (uint8_t)(v >> 24), (uint8_t)(v >> 16), (uint8_t)(v >> 8), (uint8_t)v};
        if (send(fd, b, 5, 0) != 5) fprintf(stderr, "SDR: rtl_tcp send failed\n");
    }
    bool open(const char *hostport, double gain_db)
    {
        std::string hp(hostport);
        size_t c = hp.rfind(':');
        std::string host = c == std::string::npos ? hp : hp.substr(0, c), port = c == std::string::npos ? "1234" : hp.substr(c + 1);
        addrinfo hints{}, *res = nullptr;
        hints.ai_socktype = SOCK_STREAM;
        if (getaddrinfo(host.c_str(), port.c_str(), &hints, &res) || !res) return false;
        fd = socket(res->ai_family, res->ai_socktype, res->ai_protocol);
        bool ok = fd >= 0 && connect(fd, res->ai_addr, res->ai_addrlen) == 0;
        freeaddrinfo(res);
        if (!ok) return false;
        uint8_t hdr[12];
        if (recv(fd, hdr, 12, MSG_WAITALL) != 12 || memcmp(hdr, "RTL0", 4)) { fprintf(stderr, "SDR: not an rtl_tcp server\n"); return false; }
        live = true;
        rate = LIVE_RATE;
        cmd(2, (uint32_t)rate);
        if (std::isnan(gain_db)) { cmd(3, 0); cmd(8, 1); }
        else { cmd(3, 1); cmd(4, (uint32_t)std::lround(gain_db * 10)); }
        th = std::thread([this] {
            std::vector<uint8_t> b(65536);
            while (run) {
                ssize_t k = recv(fd, b.data(), b.size(), 0);
                if (k <= 0) { run = false; cv.notify_all(); break; }
                push(b.data(), (size_t)k);
            }
        });
        return true;
    }
    void tune(double hz) override { center = hz; cmd(1, (uint32_t)std::llround(hz)); }
    ~RtlTcpSource() override { run = false; if (fd >= 0) { shutdown(fd, SHUT_RDWR); close(fd); } if (th.joinable()) th.join(); }
};

struct RtlUsbSource : LiveSource {
    void *lib = nullptr, *dev = nullptr;
    int (*p_count)(void);
    int (*p_open)(void **, uint32_t);
    int (*p_close)(void *);
    int (*p_rate)(void *, uint32_t);
    int (*p_freq)(void *, uint32_t);
    int (*p_gain_mode)(void *, int);
    int (*p_gain)(void *, int);
    int (*p_agc)(void *, int);
    int (*p_reset)(void *);
    int (*p_read)(void *, void *, int, int *);
    std::mutex dev_m;
    bool open(int index, double gain_db)
    {
        const char *names[] = {getenv("RTLSDR_LIB"), "librtlsdr.dylib", "/opt/homebrew/lib/librtlsdr.dylib",
                               "/usr/local/lib/librtlsdr.dylib", "librtlsdr.so.0", "librtlsdr.so"};
        for (const char *n : names) if (n && (lib = dlopen(n, RTLD_NOW))) break;
        if (!lib) { fprintf(stderr, "SDR: librtlsdr not found (brew install librtlsdr, or set RTLSDR_LIB)\n"); return false; }
#define SYM(v, n) v = (decltype(v))dlsym(lib, n); if (!v) return false
        SYM(p_count, "rtlsdr_get_device_count"); SYM(p_open, "rtlsdr_open"); SYM(p_close, "rtlsdr_close");
        SYM(p_rate, "rtlsdr_set_sample_rate"); SYM(p_freq, "rtlsdr_set_center_freq");
        SYM(p_gain_mode, "rtlsdr_set_tuner_gain_mode"); SYM(p_gain, "rtlsdr_set_tuner_gain"); SYM(p_agc, "rtlsdr_set_agc_mode");
        SYM(p_reset, "rtlsdr_reset_buffer"); SYM(p_read, "rtlsdr_read_sync");
#undef SYM
        if (p_count() <= index) { fprintf(stderr, "SDR: RTL-SDR #%d not found\n", index); return false; }
        if (p_open(&dev, (uint32_t)index)) { fprintf(stderr, "SDR: rtlsdr_open failed (in use by other software?)\n"); return false; }
        live = true;
        rate = LIVE_RATE;
        p_rate(dev, (uint32_t)rate);
        if (std::isnan(gain_db)) { p_gain_mode(dev, 0); p_agc(dev, 1); }
        else { p_gain_mode(dev, 1); p_gain(dev, (int)std::lround(gain_db * 10)); }
        p_reset(dev);
        th = std::thread([this] {
            std::vector<uint8_t> b(262144);
            while (run) {
                int k = 0;
                if (p_read(dev, b.data(), (int)b.size(), &k) || k <= 0) { run = false; cv.notify_all(); break; }
                push(b.data(), (size_t)k);
            }
        });
        return true;
    }
    void tune(double hz) override { std::lock_guard<std::mutex> lk(dev_m); center = hz; p_freq(dev, (uint32_t)std::llround(hz)); }
    ~RtlUsbSource() override { run = false; if (th.joinable()) th.join(); if (dev) p_close(dev); }
};

// ---- Converter for one chain: NCO -> FIR decimation -> cubic interpolation to 76.8kHz -> real IF (non-inverted) -> AGC -> 12 bits. Also does the level measurement and the analog demodulation ----
// Ring that keeps the latest samples for the GUI spectrum display
struct Ring {
    std::vector<cd> v;
    size_t pos = 0;
    explicit Ring(size_t n) : v(n) {}
    void push(cd x) { v[pos] = x; pos = (pos + 1) % v.size(); }
    // the newest n samples into out, oldest first (float re, im order)
    void copy(float *out, size_t n) const
    {
        n = std::min(n, v.size());
        for (size_t i = 0; i < n; i++) {
            const cd &x = v[(pos + v.size() - n + i) % v.size()];
            out[2 * i] = (float)x.real();
            out[2 * i + 1] = (float)x.imag();
        }
    }
};

struct Chan {
    double rx_hz = 0;           // receive frequency
    double offset = 0;          // receive frequency - center frequency
    double nco_ph = 0;
    int D = 1;                  // integer decimation
    double fs1 = 0;
    std::vector<double> h;
    std::vector<cd> hist;
    int hpos = 0, phase = 0;
    cd y[4];                    // cubic interpolation history (fs1)
    double t = 0, step = 0;     // position on fs1 and the advance per 76.8kHz sample
    double if_ph = 0, f_if = 11200;   // IF frequency where the carrier is placed
    double agc = 1, pow_acc = 0;
    int pow_n = 0;
    std::deque<uint16_t> out;
    unsigned long long clip = 0;
    int mode = 0;               // firmware mode number (0 FM, 1 FM-N, 2 WFM, 3 AM, 4 AM-N, 5 and up DSP)

    // level measurement (stands in for the RSSI / noise detection of the real radio)
    std::vector<cd> fbuf;
    double dbm = -140, snr_db = 0;
    bool level_ok = false;
    // copies that the CPU thread reads without locking (so that it does not wait while the SDR thread is processing)
    std::atomic<double> pub_dbm{-140}, pub_snr{0};
    std::atomic<bool> pub_ok{false};

    // analog demodulation (the FM / AM detection that analog circuits do in the real radio)
    int amode = -1;
    std::vector<double> ch_h;
    std::vector<cd> ch_hist;
    int ch_pos = 0;
    cd prev = cd(1, 0);
    Ring spec_pre{2048}, spec_post{2048};   // for the GUI spectrum display: the 76.8kHz channel (before / after the filter)
    double deem = 0, alp = 0, dc = 0, env_avg = 0, last_v = 0, last_det = 0, res_t = 0;
    // for tone (CTCSS) detection: the FM detector output (deviation in Hz) low-passed at 300Hz by four first-order stages. The CPU reads it through the A/D (AN000)
    double tone_lp[4] = {0, 0, 0, 0};
    std::atomic<double> tone_hz{0};
    double det_scale = 14.0;    // scale of the FM detector output (Hz -> I2S3 value. Estimated as +/-1200Hz of deviation = about +/-16000, from the reference waveform
                                // of the DSP's D-STAR sync (+/-8 to 16 at 1/1024 of the input). The value on the real radio is unconfirmed. Environment variable DET_SCALE)
    std::deque<float> aout;
    std::deque<int16_t> dout;

    void design(double fs_in)
    {
        D = std::max(1, (int)std::floor(fs_in / FS_IF));
        fs1 = fs_in / D;
        int taps = D == 1 ? 1 : 8 * D + 1;
        h.assign((size_t)taps, 0.0);
        double fc = 30000.0 / fs_in, sum = 0;   // cutoff 30kHz (within the 76.8kHz band)
        for (int i = 0; i < taps; i++) {
            double m = i - (taps - 1) / 2.0;
            double s = m == 0 ? 2 * fc : std::sin(2 * M_PI * fc * m) / (M_PI * m);
            double w = taps == 1 ? 1 : 0.42 - 0.5 * std::cos(2 * M_PI * i / (taps - 1)) + 0.08 * std::cos(4 * M_PI * i / (taps - 1));
            h[(size_t)i] = s * w;
            sum += h[(size_t)i];
        }
        for (double &v : h) v /= sum;
        hist.assign((size_t)(2 * taps), cd(0, 0));
        hpos = phase = 0;
        step = fs1 / FS_IF;
        t = 0;
    }

    // Measure the level and SNR of the channel from the 76.8kHz complex baseband (once per 1024-point FFT)
    void measure(cd bb)
    {
        fbuf.push_back(bb);
        if (fbuf.size() < 1024) return;
        std::vector<double> p = power_spectrum(fbuf);
        fbuf.clear();
        const double bw = FS_IF / 1024;
        // half width of the channel: +/-3 kHz for the 6.25 kHz modes (dPMR, NXDN-VN, DCR; about 4 kHz wide), +/-6 kHz otherwise.
        // Measuring a 4 kHz signal over +/-6 kHz diluted it with noise by about 4 dB, so weak digital signals did not move the S-meter
        const double half = (mode == 11 || mode == 12 || mode == 14) ? 3000 : 6000;
        double in = 0, n_in = 0;
        std::vector<double> nz;
        for (int k = 0; k < 1024; k++) {
            double f = (k < 512 ? k : k - 1024) * bw;
            if (std::fabs(f) < half) { in += p[(size_t)k]; n_in++; }
            else if (std::fabs(f) > 9000 && std::fabs(f) < 30000) nz.push_back(p[(size_t)k]);
        }
        std::nth_element(nz.begin(), nz.begin() + nz.size() / 2, nz.end());
        // the power of noise bins is exponentially distributed, so the median is ln2 = about 0.693 times the mean. Convert it to the mean
        double den = std::max(1e-30, nz[nz.size() / 2] / 0.693);
        // use the noise floor of the whole SDR band (per Hz) if it is lower (a WFM station spreads beyond the channel)
        double fl = band_floor_hz.load() * 1024 * 0.375 * FS_IF;
        if (fl > 0 && fl < den) den = fl;
        double ratio = std::max(1.0, in / (den * n_in));
        double d = NOISE_DBM + 10 * std::log10(ratio);
        double sn = 10 * std::log10(std::max(1e-3, ratio - 1));
        if (!level_ok) { dbm = d; snr_db = sn; level_ok = true; }
        dbm += 0.3 * (d - dbm);
        snr_db += 0.3 * (sn - snr_db);
        pub_dbm = dbm;
        pub_snr = snr_db;
        pub_ok = true;
    }

    // FM / AM detection (76.8kHz) -> 48kHz audio and the FM detector output
    // The detector output (frequency deviation, Hz x DET_SCALE) is produced in every mode and fed to the DSP's I2S3 receive (D-STAR etc. use it)
    void demod(cd bb)
    {
        int fm = mode <= 4 ? mode : 0;   // detection in the DSP modes uses the same filter as analog FM
        if (amode != fm) {
            amode = fm;
            // one-sided bandwidth of the channel filter (Hz): FM 7.5k, FM-N 4k, WFM 30k (the full input band), AM 5k, AM-N 3k
            static const double bwt[5] = {7500, 4000, 30000, 5000, 3000};
            const int taps = 63;
            double fc = bwt[fm] / FS_IF, sum = 0;
            ch_h.assign(taps, 0.0);
            for (int i = 0; i < taps; i++) {
                double m = i - (taps - 1) / 2.0;
                double v = m == 0 ? 2 * fc : std::sin(2 * M_PI * fc * m) / (M_PI * m);
                v *= 0.54 - 0.46 * std::cos(2 * M_PI * i / (taps - 1));
                ch_h[(size_t)i] = v;
                sum += v;
            }
            for (double &v : ch_h) v /= sum;
            ch_hist.assign(2 * taps, cd(0, 0));
            ch_pos = 0;
        }
        int L = (int)ch_h.size();
        ch_hist[(size_t)ch_pos] = ch_hist[(size_t)(ch_pos + L)] = bb;
        ch_pos = (ch_pos + 1) % L;
        cd x(0, 0);
        for (int j = 0; j < L; j++) x += ch_hist[(size_t)(ch_pos + j)] * ch_h[(size_t)j];
        spec_post.push(x);

        // FM detection: phase difference -> frequency deviation (Hz)
        double f = std::arg(x * std::conj(prev)) * FS_IF / (2 * M_PI);
        prev = x;
        double det = f * det_scale;
        {
            double k = 1 - std::exp(-2 * M_PI * 300 / FS_IF), u = f;
            for (double &t : tone_lp) u = t += (u - t) * k;
            tone_hz = u;
        }
        double v = 0;
        if (mode <= 2) {
            double dev = mode == 2 ? 75000 : mode == 1 ? 2500 : 5000;   // +/-1 at the maximum deviation
            v = f / dev;
            // de-emphasis (FM: first order at 300Hz, WFM: 50us). Compensated so that the gain is about unity around 1kHz
            double fcut = mode == 2 ? 3183 : 300;
            deem += (v - deem) * (1 - std::exp(-2 * M_PI * fcut / FS_IF));
            v = deem * (mode == 2 ? 1.0 : 1000.0 / fcut);
        } else if (mode <= 4) {
            // AM: envelope / mean (modulation depth)
            double e = std::abs(x);
            env_avg += (e - env_avg) * 0.0005;
            v = env_avg > 1e-12 ? (e - env_avg) / env_avg : 0;
        }
        // low-pass (FM/AM 3.5kHz, WFM 15kHz) and DC removal
        double acut = mode == 2 ? 15000 : 3500;
        alp += (v - alp) * (1 - std::exp(-2 * M_PI * acut / FS_IF));
        dc += (alp - dc) * 0.0005;
        double a = mode <= 4 ? alp - dc : 0;
        // 76.8kHz -> 48kHz (linear interpolation)
        res_t += 48000.0 / FS_IF;
        while (res_t >= 1.0) {
            res_t -= 1.0;
            double u = 1.0 - res_t / (48000.0 / FS_IF);
            double o = last_v + (a - last_v) * u;
            if (mode <= 4 && mode != 2) aout.push_back((float)std::max(-1.0, std::min(1.0, o * 0.5)));
            double dd = last_det + (det - last_det) * u;
            dout.push_back((int16_t)std::max(-32768.0, std::min(32767.0, dd)));
        }
        last_v = a;
        last_det = det;
        while (aout.size() > 96000) aout.pop_front();
        while (dout.size() > 96000) dout.pop_front();
    }

    void emit(cd bb)
    {
        spec_pre.push(bb);
        measure(bb);
        demod(bb);
        // real IF: place the receive frequency at f_if (non-inverted)
        double r = (bb * cd(std::cos(if_ph), std::sin(if_ph))).real();
        if_ph += 2 * M_PI * f_if / FS_IF;
        if (if_ph > M_PI) if_ph -= 2 * M_PI;
        double v = r * agc * 2048.0;
        pow_acc += v * v;
        if (++pow_n >= 7680) {   // AGC every 100ms (target 300 LSB RMS)
            double rms = std::sqrt(pow_acc / pow_n);
            if (rms > 1e-9) agc *= std::pow(std::min(4.0, std::max(0.25, 300.0 / rms)), 0.3);
            agc = std::min(1e7, std::max(1e-3, agc));
            pow_acc = 0;
            pow_n = 0;
        }
        long q = std::lround(v) + 2048;
        if (q < 0 || q > 4095) { clip++; q = q < 0 ? 0 : 4095; }
        out.push_back((uint16_t)q);
    }

    void push_fs1(cd x)
    {
        y[0] = y[1]; y[1] = y[2]; y[2] = y[3]; y[3] = x;
        while (t < 1.0) {
            // interpolate between y[1] and y[2] (Catmull-Rom)
            double u = t;
            cd a = -0.5 * y[0] + 1.5 * y[1] - 1.5 * y[2] + 0.5 * y[3];
            cd b = y[0] - 2.5 * y[1] + 2.0 * y[2] - 0.5 * y[3];
            cd c = -0.5 * y[0] + 0.5 * y[2];
            emit(((a * u + b) * u + c) * u + y[1]);
            t += step;
        }
        t -= 1.0;
    }

    void process(const std::vector<cd> &iq, double fs_in)
    {
        double st = -2 * M_PI * offset / fs_in;
        int L = (int)h.size();
        for (const cd &s : iq) {
            cd x = s * cd(std::cos(nco_ph), std::sin(nco_ph));
            nco_ph += st;
            if (nco_ph > M_PI) nco_ph -= 2 * M_PI;
            if (nco_ph < -M_PI) nco_ph += 2 * M_PI;
            hist[(size_t)hpos] = hist[(size_t)(hpos + L)] = x;
            hpos = (hpos + 1) % L;
            if (++phase >= D) {
                phase = 0;
                cd acc(0, 0);
                const cd *w = &hist[(size_t)hpos];
                for (int j = 0; j < L; j++) acc += w[j] * h[(size_t)j];
                push_fs1(acc);
            }
            if (mode == 2) wfm_in(x, fs_in);
        }
    }

    // ---- WFM: the 76.8kHz path is not wide enough, so FM detection is done on a separate path decimated to about 240kS/s ----
    int D2 = 0, w_phase = 0, w_pos = 0;
    double fs2 = 0;
    std::vector<double> h2;
    std::vector<cd> w_hist;
    cd w_prev = cd(1, 0);
    double w_deem = 0, w_lp = 0, w_dc = 0, w_last = 0, w_t = 0;

    void wfm_in(cd x, double fs_in)
    {
        if (D2 == 0) {
            D2 = std::max(1, (int)std::floor(fs_in / 240000.0));
            fs2 = fs_in / D2;
            int taps = D2 == 1 ? 1 : 8 * D2 + 1;
            h2.assign((size_t)taps, 0.0);
            double fc = 100000.0 / fs_in, sum = 0;   // cutoff 100kHz (the occupied bandwidth of WFM)
            for (int i = 0; i < taps; i++) {
                double m = i - (taps - 1) / 2.0;
                double v = taps == 1 ? 1 : (m == 0 ? 2 * fc : std::sin(2 * M_PI * fc * m) / (M_PI * m)) *
                                           (0.54 - 0.46 * std::cos(2 * M_PI * i / (taps - 1)));
                h2[(size_t)i] = v;
                sum += v;
            }
            for (double &v : h2) v /= sum;
            w_hist.assign((size_t)(2 * taps), cd(0, 0));
        }
        int L = (int)h2.size();
        w_hist[(size_t)w_pos] = w_hist[(size_t)(w_pos + L)] = x;
        w_pos = (w_pos + 1) % L;
        if (++w_phase < D2) return;
        w_phase = 0;
        cd y(0, 0);
        for (int j = 0; j < L; j++) y += w_hist[(size_t)(w_pos + j)] * h2[(size_t)j];
        double f = std::arg(y * std::conj(w_prev)) * fs2 / (2 * M_PI);
        w_prev = y;
        double v = f / 75000.0;
        w_deem += (v - w_deem) * (1 - std::exp(-1.0 / (fs2 * 50e-6)));   // de-emphasis 50us
        w_lp += (w_deem - w_lp) * (1 - std::exp(-2 * M_PI * 15000 / fs2));
        w_dc += (w_lp - w_dc) * 0.0002;
        double a = w_lp - w_dc;
        w_t += 48000.0 / fs2;
        while (w_t >= 1.0) {
            w_t -= 1.0;
            double u = 1.0 - w_t / (48000.0 / fs2);
            aout.push_back((float)std::max(-1.0, std::min(1.0, (w_last + (a - w_last) * u) * 2.0)));
        }
        w_last = a;
    }
};

Source *src;
Chan chan[2];
std::mutex sdr_m;   // mutual exclusion between the CPU thread (pump, levels) and the DSP thread (IF, audio, detector output)
std::atomic<double> want_hz[2];
std::vector<cd> buf;
unsigned long long frames;

// ---- IQ recording: write the IQ read from the source to an int16 2ch WAV (center frequency in the file name; it can be played back as is with -R) ----
FILE *iqrec_f;
unsigned long long iqrec_n;
std::string iqrec_path;

void iqrec_finish()
{
    if (!iqrec_f) return;
    uint32_t data = (uint32_t)std::min<unsigned long long>(iqrec_n * 4, 0xFFFFFFF0ull), riff = data + 36;
    fseek(iqrec_f, 4, SEEK_SET); fwrite(&riff, 4, 1, iqrec_f);
    fseek(iqrec_f, 40, SEEK_SET); fwrite(&data, 4, 1, iqrec_f);
    fclose(iqrec_f);
    iqrec_f = nullptr;
    fprintf(stderr, "SDR: IQ recording stopped %s (%.1f s)\n", iqrec_path.c_str(), src ? iqrec_n / src->rate : 0.0);
}

void iqrec_write(const std::vector<cd> &b, size_t n)
{
    if (!iqrec_f) return;
    std::vector<int16_t> o(2 * n);
    for (size_t i = 0; i < n; i++) {
        o[2 * i] = (int16_t)std::max(-32768.0, std::min(32767.0, std::round(b[i].real() * 32767)));
        o[2 * i + 1] = (int16_t)std::max(-32768.0, std::min(32767.0, std::round(b[i].imag() * 32767)));
    }
    fwrite(o.data(), 2, o.size(), iqrec_f);
    iqrec_n += n;
}

// The latest samples of the whole band (raw IQ from the source)
Ring spec_band(4096);

void snap_band(const std::vector<cd> &b, size_t n)
{
    for (size_t i = n > spec_band.v.size() ? n - spec_band.v.size() : 0; i < n; i++) spec_band.push(b[i]);
}

// Every 0.25 s, the 20th percentile of the spectrum of the first 4096 points of the IQ read is taken as the noise floor (same as the DJ-X100 emulator)
void update_floor(const std::vector<cd> &b, size_t n, double fs)
{
    static double acc = 0;
    acc += (double)n / fs;
    if (acc < 0.25 || n < 4096) return;
    acc = 0;
    std::vector<cd> v(b.begin(), b.begin() + 4096);
    std::vector<double> p = power_spectrum(v);
    std::nth_element(p.begin(), p.begin() + p.size() / 5, p.end());
    // the 20th percentile is -ln(0.8) = about 0.223 times the mean (exponential distribution). Convert it to the mean noise density
    band_floor_hz = p[p.size() / 5] / 0.223 / (4096 * 0.375 * fs);
}

// Whether the receive frequency of a chain is inside the SDR band (out-of-band chains are not processed: this avoids measuring aliased noise and wasting CPU)
bool in_band(int ch)
{
    return chan[ch].rx_hz > 0 && std::fabs(chan[ch].offset) < src->rate * 0.45;
}

void retune(int ch)
{
    double hz = want_hz[ch].load();
    if (hz <= 0 || hz == chan[ch].rx_hz) return;
    chan[ch].rx_hz = hz;
    if (src->live && ch == 0) {
        src->tune(hz + LIVE_OFFSET);   // the dongle follows chain 0
        iqrec_finish();                // the center frequency changes, so stop the recording
    }
    chan[ch].offset = hz - src->center;
    if (!in_band(ch)) chan[ch].level_ok = chan[ch].pub_ok = false;   // out of band: no level (the squelch closes)
    // It changes often with the band scope, so log at most once per second per chain
    static std::chrono::steady_clock::time_point last[2];
    auto now = std::chrono::steady_clock::now();
    if (now - last[ch] >= std::chrono::seconds(1)) {
        last[ch] = now;
        fprintf(stderr, "SDR: chain %d rx %.6f MHz (center %.6f MHz, offset %+.1f kHz)\n", ch, hz / 1e6, src->center / 1e6,
                chan[ch].offset / 1e3);
    }
}

}  // namespace

extern "C" int sdr_open(const char *spec, double gain_db)
{
    std::string s(spec);
    if (s.rfind("tcp:", 0) == 0) {
        auto *r = new RtlTcpSource();
        if (!r->open(s.c_str() + 4, gain_db)) { fprintf(stderr, "SDR: cannot connect to rtl_tcp %s\n", s.c_str() + 4); return -1; }
        src = r;
    } else if (s.rfind("usb", 0) == 0) {
        auto *r = new RtlUsbSource();
        if (!r->open(s.size() > 4 ? atoi(s.c_str() + 4) : 0, gain_db)) return -1;
        src = r;
    } else {
        auto *w = new WavSource();
        const char *path = s.rfind("wav:", 0) == 0 ? s.c_str() + 4 : s.c_str();
        if (!w->open(path)) { fprintf(stderr, "SDR: cannot open IQ WAV %s\n", path); return -1; }
        src = w;
    }
    for (Chan &c : chan) {
        c.design(src->rate);
        if (getenv("DET_SCALE")) c.det_scale = atof(getenv("DET_SCALE"));
    }
    fprintf(stderr, "SDR: %s  %.0f S/s  center %.6f MHz\n", spec, src->rate, src->center / 1e6);
    return 0;
}

extern "C" void sdr_set_freq(int ch, double hz)
{
    std::lock_guard<std::mutex> lk(sdr_m);
    if (ch >= 0 && ch < 2) want_hz[ch] = hz;
}

extern "C" void sdr_set_mode(int ch, int mode)
{
    std::lock_guard<std::mutex> lk(sdr_m);
    // Firmware mode numbers: 5=LSB 6=USB 7=CW 8=CW-R. The others are unconfirmed, so the carrier goes in the middle of the passband
    if (ch >= 0 && ch < 2) {
        chan[ch].f_if = (mode == 6 || mode == 7) ? 9600 : (mode == 5 || mode == 8) ? 12800 : 11200;
        chan[ch].mode = mode;
    }
}

extern "C" void sdr_if_pair(void *, uint16_t pair[2])
{
    std::lock_guard<std::mutex> lk(sdr_m);
    if (!src) { pair[0] = pair[1] = 2048; return; }
    retune(0);
    retune(1);
    // when the output of chain 0 runs out, read more IQ (chain 1 is made from the same IQ)
    while (chan[0].out.empty()) {
        size_t n = (size_t)(src->rate / 100);   // 10ms worth
        size_t got = src->read(buf, n);
        if (got == 0) break;
        iqrec_write(buf, got);
        snap_band(buf, got);
        update_floor(buf, got, src->rate);
        chan[0].process(buf, src->rate);
        if (in_band(1)) chan[1].process(buf, src->rate);
    }
    pair[0] = chan[0].out.empty() ? 2048 : chan[0].out.front();
    if (!chan[0].out.empty()) chan[0].out.pop_front();
    if (!chan[1].out.empty()) { pair[1] = chan[1].out.front(); chan[1].out.pop_front(); }
    else pair[1] = 2048;
    while (chan[1].out.size() > 76800) chan[1].out.pop_front();
    frames++;
}

// When McBSP does not fetch the IF (in the analog modes the DSP stops McBSP), advance the IQ according to the time
// ---- Time-driven IQ processing (for the analog modes, where McBSP does not fetch the IF) in a separate thread ----
// The CPU thread only passes the target time, and the 2.4MS/s IQ processing runs in parallel with the CPU interpreter (the same idea as in the DJ-X100 emulator).
// The lock is taken for 1ms of data at a time, so that the DSP thread's audio fetches are not blocked for long.
std::thread pump_th;
std::atomic<double> pump_target{-1};
std::atomic<bool> pump_stop{false};

// Process the IQ up to time t_sec (one batch). Returns true if anything was processed
double pump_last_t = -1;
unsigned long long pump_last_frames = 0;

bool pump_once(double t_sec)
{
    size_t n = 0;
    {
        std::lock_guard<std::mutex> lk(sdr_m);
        if (pump_last_t < 0 || frames != pump_last_frames || t_sec <= pump_last_t) {
            if (pump_last_t < 0 || frames != pump_last_frames) { pump_last_t = t_sec; pump_last_frames = frames; }
            return false;
        }
        retune(0);
        retune(1);
        double dt = std::min(0.2, t_sec - pump_last_t);
        n = (size_t)(dt * src->rate);
        pump_last_t = t_sec;
    }
    static std::vector<cd> pbuf;   // for the pump only (separate from buf of the McBSP path)
    while (n > 0 && !pump_stop.load()) {
        // a live source blocks until data arrives, so read outside the lock (to keep the DSP thread's audio fetches from waiting)
        size_t k = std::min(n, (size_t)(src->rate / 1000));
        size_t got = src->read(pbuf, k);
        if (got == 0) break;
        std::lock_guard<std::mutex> lk(sdr_m);
        iqrec_write(pbuf, got);
        snap_band(pbuf, got);
        update_floor(pbuf, got, src->rate);
        chan[0].process(pbuf, src->rate);
        if (in_band(1)) chan[1].process(pbuf, src->rate);
        n -= std::min(n, got);
        for (Chan &c : chan)
            while (c.out.size() > 4096) c.out.pop_front();   // discard IF that nobody uses
    }
    return true;
}

void pump_loop()
{
    while (!pump_stop.load())
        if (!pump_once(pump_target.load())) std::this_thread::sleep_for(std::chrono::microseconds(200));
}

extern "C" void sdr_pump(double t_sec)
{
    if (!src) return;
    if (!src->live) {
        // recordings (WAV) are processed synchronously in the calling thread (in parallel, depending on the load, the DSP would read times not yet processed and the results would change)
        pump_once(t_sec);
        return;
    }
    // live sources (rtl_tcp / USB) advance in real time, so process them in a separate thread, in parallel with the CPU interpreter
    if (!pump_th.joinable()) pump_th = std::thread(pump_loop);
    pump_target = t_sec;
}

extern "C" int sdr_level(int ch, double *dbm, double *snr_db)
{
    if (!src || ch < 0 || ch > 1 || !chan[ch].pub_ok.load()) return 0;
    *dbm = chan[ch].pub_dbm.load();
    *snr_db = chan[ch].pub_snr.load();
    return 1;
}

extern "C" float sdr_audio(int ch)
{
    std::lock_guard<std::mutex> lk(sdr_m);
    if (!src || ch < 0 || ch > 1 || chan[ch].aout.empty()) return 0;
    float v = chan[ch].aout.front();
    chan[ch].aout.pop_front();
    return v;
}

// A/D value for tone detection (12 bits, centered on 0x800). The low band of the FM detector output (1Hz of deviation = 1 LSB; the scale of the real circuit is unconfirmed).
// The sign is inverted (the value drops for positive deviation). With this sense the firmware receives, with normal polarity (1B 02 00),
// a DCS signal of the same sense as in the DJ-X100 emulator (data 1 = positive deviation)
extern "C" unsigned int sdr_tone_adc(int ch)
{
    if (!src || ch < 0 || ch > 1) return 0x800;
    double v = 0x800 - chan[ch].tone_hz.load();
    return (unsigned int)std::max(0.0, std::min(4095.0, v));
}

// FM detector output fed to the DSP's I2S3 receive (48kHz, left = chain 0, right = chain 1)
extern "C" void sdr_det_pair(void *, int16_t pair[2])
{
    std::lock_guard<std::mutex> lk(sdr_m);
    for (int ch = 0; ch < 2; ch++) {
        if (!src || chan[ch].dout.empty()) { pair[ch] = 0; continue; }
        pair[ch] = chan[ch].dout.front();
        chan[ch].dout.pop_front();
    }
}

// Hand over the latest samples for the spectrum display. which 0 = whole band (source rate), 1 / 2 = channel of chain 0
// (76.8kHz, before / after the filter). out receives n pairs of float re, im. Returns rate and center (band: the center; channel: the receive frequency)
extern "C" int sdr_spec(int which, float *out, int n, double *rate, double *center)
{
    std::lock_guard<std::mutex> lk(sdr_m);
    if (!src) return 0;
    const Ring &r = which == 0 ? spec_band : which == 1 ? chan[0].spec_pre : chan[0].spec_post;
    n = std::min(n, (int)r.v.size());
    r.copy(out, (size_t)n);
    *rate = which == 0 ? src->rate : FS_IF;
    *center = which == 0 ? src->center : chan[0].rx_hz;
    return n;
}

// Start an IQ recording (creates iq_<datetime>_<centerHz>Hz.wav in dir). Stops if dir is NULL. Returns the path created ("" if none)
extern "C" const char *sdr_iqrec(const char *dir)
{
    std::lock_guard<std::mutex> lk(sdr_m);
    iqrec_finish();
    if (!dir || !src) return "";
    char ts[32];
    time_t now = time(nullptr);
    strftime(ts, sizeof ts, "%Y%m%d_%H%M%S", localtime(&now));
    char name[1024];
    snprintf(name, sizeof name, "%s/iq_%s_%lldHz.wav", dir, ts, (long long)std::llround(src->center));
    iqrec_f = fopen(name, "wb");
    if (!iqrec_f) return "";
    iqrec_path = name;
    iqrec_n = 0;
    // WAV header (PCM 16-bit 2ch; the lengths are written at the end)
    uint32_t sr = (uint32_t)std::llround(src->rate), br = sr * 4, z = 0, fmt = 16;
    uint16_t pcm = 1, chn = 2, ba = 4, bits = 16;
    fwrite("RIFF", 1, 4, iqrec_f); fwrite(&z, 4, 1, iqrec_f); fwrite("WAVEfmt ", 1, 8, iqrec_f);
    fwrite(&fmt, 4, 1, iqrec_f); fwrite(&pcm, 2, 1, iqrec_f); fwrite(&chn, 2, 1, iqrec_f);
    fwrite(&sr, 4, 1, iqrec_f); fwrite(&br, 4, 1, iqrec_f); fwrite(&ba, 2, 1, iqrec_f); fwrite(&bits, 2, 1, iqrec_f);
    fwrite("data", 1, 4, iqrec_f); fwrite(&z, 4, 1, iqrec_f);
    fprintf(stderr, "SDR: IQ recording started %s\n", name);
    return iqrec_path.c_str();
}

extern "C" void sdr_report(FILE *f)
{
    if (pump_th.joinable()) { pump_stop = true; pump_th.join(); }
    { std::lock_guard<std::mutex> lk(sdr_m); iqrec_finish(); }
    std::lock_guard<std::mutex> lk(sdr_m);
    if (!src) return;
    fprintf(f, "SDR: frames %llu  clip %llu/%llu  agc %.1f dB  rx0 %.6f MHz\n", frames, chan[0].clip, chan[1].clip,
            20 * std::log10(chan[0].agc), chan[0].rx_hz / 1e6);
    for (int ch = 0; ch < 2; ch++)
        if (chan[ch].level_ok) fprintf(f, "SDR: chain %d level %.1f dBm  SNR %.1f dB  mode %d  audio queued %zu\n", ch, chan[ch].dbm, chan[ch].snr_db,
                                     chan[ch].mode, chan[ch].aout.size());
    if (src->live) fprintf(f, "SDR: dropped %llu bytes\n", ((LiveSource *)src)->dropped);
}
