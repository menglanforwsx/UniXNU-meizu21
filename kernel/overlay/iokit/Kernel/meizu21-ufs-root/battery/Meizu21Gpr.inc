// SPDX-License-Identifier: BSD-2-Clause-Patent
// D303: first graph on the audio DSP. The ADSP's GLINK channel "adsp_apps" carries GPR packets (D301: the APM answers GET_SPF_STATE; domains ADSP 2, APPS 3).
// The sequence (formats from Linux sound/soc/qcom/qdsp6/audioreach.c and q6prm.c): PRM hardware-core and secondary-MI2S bit-clock requests, the MI2S pins muxed in,
// then a back-end graph of one I2S sink module (open, configure, prepare, start), a look at the amplifier's PLL lock, stop, close. Every answer is logged
// ("MEIZU GPR"); a few variants of the unknown parameters are tried until a graph starts. No audio data flows (no shared memory yet).
#include <kern/thread.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <sys/errno.h>
#include <sys/conf.h>
#include <sys/uio.h>
#include <sys/ioccom.h>
#include <miscfs/devfs/devfs.h>
extern "C" {int meizu21_mi2s_pins(int);void meizu21_mi2s_sample(const char *);unsigned meizu21_pad_toggles(unsigned);void meizu21_mi2s_cfg(const char *);int meizu21_mi2s0_pins(int);void meizu21_scan_pads(const char *);unsigned meizu21_scan_mask(unsigned);void meizu21_adsp_strings(void);void meizu21_adsp_ranges(void);void meizu21_rawdump_scan(void);int meizu21_au_clear_gfie(void);int meizu21_amp_pll_probe(unsigned,unsigned,uint32_t *);extern uint32_t meizu21_amp_pup;void meizu21_amp_diag(unsigned,unsigned,const char *);int meizu21_amp_play(unsigned);int meizu21_amp_fw_boot(void);extern int meizu21_amp_dsp_ok;extern int meizu21_amp_var;void meizu21_amp_cmd(unsigned);extern int meizu21_amp_bits;int meizu21_audio_buffer(uint64_t *,uint8_t **,uint32_t *);void meizu21_audio_smmu_poll(const char *);int meizu21_dmic_hw(int);}
volatile int meizu21_audio_shm_test = 0;   // D329: off - D328's shared-memory test crashed the kernel
namespace {
Meizu21AdspChannel *gGprChannel;
volatile int gGprUp;
IOBufferMemoryDescriptor *gShm;uint64_t gShmPhys;uint8_t *gShmVa;uint32_t gShmHandle;
uint64_t gShmDsp;   // D331: the address the DSP is given: the I/O address with the audio stream's low four bits (0x1001 -> 1) in bits 32-35
bool shmFromSmmu() {   // D311: the buffer the SMMU takeover mapped for the DSP; the DSP is given its I/O address
    uint64_t iova = 0;uint8_t *va = nullptr;uint32_t bytes = 0;
    if (meizu21_audio_buffer(&iova, &va, &bytes) || !va) return false;
    gShmVa = va;gShmPhys = iova;gShmDsp = iova | (1ull << 32);
    return true;
}
bool shmAlloc() {
    if (gShm) return true;
    gShm = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task, kIODirectionInOut | kIOMemoryPhysicallyContiguous | kIOMapInhibitCache, 8192, 0xfffff000ULL);
    if (!gShm) return false;
    gShm->prepare();
    gShmVa = static_cast<uint8_t *>(gShm->getBytesNoCopy());
    gShmPhys = gShm->getPhysicalSegment(0, nullptr);
    if (!gShmVa || !gShmPhys) return false;
    bzero(gShmVa, 8192);
    return true;
}
unsigned gModId = 0x0700100A, gMaxIp = 1, gMaxOp = 0;   // the module of the graph that is opened (the probe tries several)
unsigned gOpenN = 1;   // D320: ids of the graph that opened (sub-graph 0x4000+n, module instance 0x6000+n)
unsigned gSrc = 1;   // source port of the commands to the APM (the probe tries several)
struct GprRx {volatile uint32_t seq;uint32_t opc,tok,src,dst,w0,w1,len;};
GprRx gGprRing[16];
volatile uint32_t gGprN;
volatile uint32_t gShmDone;   // D347: buffers the DSP has consumed (DATA_CMD_RSP_WR_SH_MEM_EP_DATA_BUFFER_DONE_V2 0x05001004)
volatile uint32_t gMicDone;   // RD_SH_MEM_EP_DATA_BUFFER_DONE_V2 (0x05001005)
static void micOnReadDone(uint32_t tok, uint32_t status, uint32_t dataBytes);
volatile int gBootDone;
void gprState(void *, int up) {gGprUp = up;}
void gprReceive(void *, const uint8_t *d, uint32_t n) {
    if (n < 24) return;
    uint32_t w[12] = {};memcpy(w, d, n < 48 ? n : 48);
    const uint32_t k = __atomic_fetch_add(&gGprN, 1U, __ATOMIC_RELAXED);
    GprRx &r = gGprRing[k & 15];
    r.opc = w[5];r.tok = w[4];r.src = w[2];r.dst = w[3];r.w0 = n >= 28 ? w[6] : 0;r.w1 = n >= 32 ? w[7] : 0;r.len = n;
    __atomic_store_n(&r.seq, k + 1, __ATOMIC_RELEASE);
    if (r.opc == 0x05001004) __atomic_fetch_add(&gShmDone, 1U, __ATOMIC_RELAXED);
    else if (r.opc == 0x05001005 && n >= 44) {__atomic_fetch_add(&gMicDone, 1U, __ATOMIC_RELAXED);micOnReadDone(r.tok, w[6], w[10]);}
    if (k < 120) IOLog("MEIZU GPR rx op %08x tok %x src %x dst %x len %u w0 %08x w1 %08x\n", r.opc, r.tok, r.src, r.dst, n, r.w0, r.w1);
}
struct Pkt {uint8_t b[512];uint32_t n;};
void oobify(Pkt &p);
void put(Pkt &p, uint32_t v) {if (p.n + 4 <= sizeof p.b) {memcpy(p.b + p.n, &v, 4);p.n += 4;}}
void put16(Pkt &p, uint16_t a, uint16_t b) {put(p, (uint32_t)a | ((uint32_t)b << 16));}
void pad8(Pkt &p) {while (p.n & 7) put(p, 0);}
// header + command header; the payload bytes follow, then finish() patches the sizes
void begin(Pkt &p, uint32_t srcPort, uint32_t dstPort, uint32_t opcode, bool cmdHeader) {
    p.n = 0;put(p, 0);put(p, 2u | (3u << 8));put(p, srcPort);put(p, dstPort);put(p, 0x6d7a);put(p, opcode);
    if (cmdHeader) {put(p, 0);put(p, 0);put(p, 0);put(p, 0);}
}
void finish(Pkt &p, bool cmdHeader) {
    const uint32_t w0 = 0u | (6u << 4) | (p.n << 8);memcpy(p.b, &w0, 4);
    if (cmdHeader) {const uint32_t pl = p.n - 24 - 16;memcpy(p.b + 24 + 12, &pl, 4);}
}
void param(Pkt &p, uint32_t inst, uint32_t id, uint32_t size) {put(p, inst);put(p, id);put(p, size);put(p, 0);}
// wait for the answer to `cmd`: GPR_BASIC_RSP_RESULT {opcode, status} or the command's own response opcode; returns -1 on timeout, else the status
int waitFor(uint32_t from, uint32_t cmd, uint32_t rsp, unsigned ms, uint32_t *w0 = nullptr) {
    for (unsigned t = 0; t <= ms; t += 5) {
        const uint32_t n = __atomic_load_n(&gGprN, __ATOMIC_ACQUIRE);
        for (uint32_t k = from; k < n && k < from + 16; k++) {
            const GprRx &r = gGprRing[k & 15];
            if (r.seq != k + 1) continue;
            if (r.opc == 0x02001005 && r.w0 == cmd) return (int)r.w1;
            if (rsp && r.opc == rsp) {if (w0) *w0 = r.w0;return rsp == 0x02001007 ? (int)r.w0 : (int)r.w1;}
        }
        IOSleep(5);
    }
    return -1;
}
int send(Pkt &p, uint32_t cmd, uint32_t rsp, unsigned ms, const char *what) {
    oobify(p);
    const uint32_t from = __atomic_load_n(&gGprN, __ATOMIC_ACQUIRE);
    const int rc = meizu21_adsp_send(gGprChannel, p.b, p.n);
    int st = rc ? -2 : waitFor(from, cmd, rsp, ms);
    IOLog("MEIZU GPR: %s -> %s status %d (send %d, %u bytes)\n", what, st == -1 ? "TIMEOUT" : st == -2 ? "NOT SENT" : (st == 0 || cmd == 0x01001021) ? "ok" : "ERROR", st, rc, p.n);
    return st;
}
int apmSimple(uint32_t opcode, uint32_t sg, const char *what) {
    Pkt p;begin(p, gSrc, 1, opcode, true);
    param(p, 1, 0x08001005, 8);put(p, 1);put(p, sg);   // APM_PARAM_ID_SUB_GRAPH_LIST: one sub-graph
    finish(p, true);
    return send(p, opcode, 0, 3000, what);
}
// D322: a graph command without the per-command log line
int apmQuiet(uint32_t opcode, uint32_t sg) {
    Pkt p;begin(p, gSrc, 1, opcode, true);
    param(p, 1, 0x08001005, 8);put(p, 1);put(p, sg);
    finish(p, true);
    const uint32_t from = __atomic_load_n(&gGprN, __ATOMIC_ACQUIRE);
    if (meizu21_adsp_send(gGprChannel, p.b, p.n)) return -2;
    return waitFor(from, opcode, 0, 3000);
}
void quietClose() {
    Pkt p;begin(p, gSrc, 1, 0x01001004, true);param(p, 1, 0x08001005, 8);put(p, 1);put(p, 0x4001);finish(p, true);
    const uint32_t from = __atomic_load_n(&gGprN, __ATOMIC_ACQUIRE);
    if (!meizu21_adsp_send(gGprChannel, p.b, p.n)) (void)waitFor(from, 0x01001004, 0, 500);
}
void dump(const Pkt &p, const char *what) {
    for (uint32_t off = 0; off < p.n; off += 48) {
        char line[120];unsigned u = 0;
        for (uint32_t i = off; i < p.n && i < off + 48 && u + 3 < sizeof line; i++) u += (unsigned)snprintf(line + u, sizeof line - u, "%02x", p.b[i]);
        IOLog("MEIZU GPR tx %s +%u: %s\n", what, off, line);
    }
}
int closeAll() {
    Pkt p;begin(p, gSrc, 1, 0x01001013, true);finish(p, true);
    const uint32_t from = __atomic_load_n(&gGprN, __ATOMIC_ACQUIRE);
    if (meizu21_adsp_send(gGprChannel, p.b, p.n)) return -2;
    return waitFor(from, 0x01001013, 0, 2000);
}
bool gOob = false;
void oobify(Pkt &p) {
    if (!gOob || p.n < 40) return;
    const uint32_t plen = p.n - 40;
    if (plen > 4096) return;
    memcpy(gShmVa, p.b + 40, plen);
    __asm__ volatile("dsb sy" ::: "memory");
    const uint32_t lo = (uint32_t)gShmPhys, hi = (uint32_t)(gShmPhys >> 32);
    memcpy(p.b + 24, &lo, 4);memcpy(p.b + 28, &hi, 4);memcpy(p.b + 32, &gShmHandle, 4);   // payload address, mem map handle; payload_size stays
    p.n = 40;
    const uint32_t w0 = 0u | (6u << 4) | (p.n << 8);memcpy(p.b, &w0, 4);
}
// APM_CMD_SHARED_MEM_MAP_REGIONS (no command header): pool 3 (4K), one region of the buffer; the answer is APM_CMD_RSP_SHARED_MEM_MAP_REGIONS {handle}
int shmMap() {
    Pkt p;begin(p, gSrc, 1, 0x0100100C, false);
    put16(p, 3, 1);put(p, 0);put(p, (uint32_t)gShmDsp);put(p, (uint32_t)(gShmDsp >> 32));put(p, 98304);
    finish(p, false);
    const uint32_t from = __atomic_load_n(&gGprN, __ATOMIC_ACQUIRE);
    const int rc = meizu21_adsp_send(gGprChannel, p.b, p.n);
    uint32_t h = 0;const int st = rc ? -2 : waitFor(from, 0x0100100C, 0x02001001, 3000, &h);
    gShmHandle = h;
    IOLog("MEIZU GPR: SHARED_MEM_MAP_REGIONS DSP address %llx size 98304 -> status/word %d handle %x (send %d)\n", (unsigned long long)gShmDsp, st, h, rc);
    return st;
}
int prmCore(uint32_t block) {
    Pkt p;begin(p, 7, 2, 0x0100100F, true);param(p, 2, 0x08001032, 4);put(p, block);finish(p, true);
    return send(p, 0x0100100F, 0x02001002, 3000, "PRM request hw core");
}
int prmClock(uint32_t id, uint32_t freq) {
    Pkt p;begin(p, 7, 2, 0x0100100F, true);param(p, 2, 0x0800102C, 20);put(p, 1);put(p, id);put(p, freq);put(p, 1);put(p, 0);finish(p, true);
    return send(p, 0x0100100F, 0x02001002, 3000, "PRM request clock");
}
// graph of one sub-graph (0x4001), one container (0x5001) and one module: the I2S sink 0x0700100A as instance 0x6001
int graphOpen(unsigned cap, unsigned pos, unsigned perf, unsigned dir, unsigned stack, bool quiet) {
    Pkt p;begin(p, gSrc, 1, 0x01001000, true);
    // sub-graph config: 3 properties (performance mode low latency 2, direction RX 2, scenario playback 1)
    param(p, 1, 0x08001001, 64 - 16);put(p, 1);put(p, 0x4001);put(p, 3);
    put(p, 0x0800100E);put(p, 4);put(p, perf);put(p, 0x0800100F);put(p, 4);put(p, dir);put(p, 0x08001010);put(p, 4);put(p, 1);pad8(p);
    // container config: capability list, graph position, stack size, processor domain (ADSP)
    param(p, 1, 0x08001000, 80 - 16);put(p, 1);put(p, 0x5001);put(p, 4);
    put(p, 0x08001011);put(p, 8);put(p, 1);put(p, cap);   // legacy (unused since D315)
    put(p, 0x08001012);put(p, 4);put(p, pos);put(p, 0x08001013);put(p, 4);put(p, stack);put(p, 0x08001014);put(p, 4);put(p, 2);pad8(p);
    // module list
    param(p, 1, 0x08001002, 40 - 16);put(p, 1);put(p, 0x4001);put(p, 0x5001);put(p, 1);put(p, gModId);put(p, 0x6001);pad8(p);
    // module properties: ports
    param(p, 1, 0x08001003, 48 - 16);put(p, 1);put(p, 0x6001);put(p, 1);put(p, 0x08001015);put(p, 8);put(p, gMaxIp);put(p, gMaxOp);pad8(p);
    // connections: none
    param(p, 1, 0x08001004, 24 - 16);put(p, 0);pad8(p);
    finish(p, true);
    static bool dumped;if (!dumped) {dumped = true;dump(p, "GRAPH_OPEN");}
    if (!quiet) return send(p, 0x01001000, 0, 5000, "GRAPH_OPEN");
    oobify(p);
    const uint32_t from = __atomic_load_n(&gGprN, __ATOMIC_ACQUIRE);
    if (meizu21_adsp_send(gGprChannel, p.b, p.n)) return -2;
    return waitFor(from, 0x01001000, 0, 3000);
}
int graphConfig(unsigned type, unsigned idx, unsigned sd) {
    Pkt p;begin(p, gSrc, 1, 0x01001006, true);
    param(p, 0x6000 + gOpenN, 0x08001019, 32 - 16);put(p, type);put(p, idx);put16(p, (uint16_t)sd, 1);put(p, 0);pad8(p);      // I2S interface: type, index, data line, word select internal (we are master)
    param(p, 0x6000 + gOpenN, 0x08001017, 32 - 16);put(p, 48000);put16(p, (uint16_t)meizu21_amp_bits, 2);put(p, 1);pad8(p);              // 48 kHz, 16 or 32 bit (Android: bit_width 24 = 32-bit slot), 2 channels, fixed point
    param(p, 0x6000 + gOpenN, 0x08001018, 24 - 16);put(p, 1);pad8(p);                                                          // frame size factor
    finish(p, true);
    return send(p, 0x01001006, 0, 3000, "SET_CFG I2S sink");
}
void ampLook(const char *when) {
    // D343: register-level view of both amplifiers, bit clock 1.536 MHz (reference code 0x1B; D341 measured it) and 3.072 MHz (0x21)
    static const unsigned codes[2] = {0x1B, 0x21};
    for (unsigned a = 0x40; a <= 0x41; a++) for (unsigned c = 0; c < 2; c++) meizu21_amp_diag(a, codes[c], when);
}
// D316: layered GRAPH_OPEN (blocks as in upstream audioreach_alloc_graph_pkt). D315 showed the APM parses the payload (unknown param id -> 3) and a
// sub-graph alone opens (0); the full I2S graph fails (1). Every probe starts from CLOSE_ALL (D315's GRAPH_CLOSE answered 1 and left the sub-graph).
struct GSpec {unsigned blocks, cap, pos, ext, stack, dom, mod, ip, op;};
// D317: every probe has its own sub-graph / container / module instance ids (0x4000+n, 0x5000+n, 0x6000+n): a probe that leaves something the APM
// cannot close (D316: a sub-graph without containers) no longer makes the later ones fail as duplicates (status 24)
static unsigned gProbeN = 1, gLastClose = 0, gContVer = 1;   // blocks: 1 container, 2 module list, 4 module properties, 8 connections
static void sgBlock(Pkt &p, unsigned n) {
    param(p, 1, 0x08001001, 64 - 16);put(p, 1);put(p, 0x4000 + n);put(p, 3);
    put(p, 0x0800100E);put(p, 4);put(p, 2);put(p, 0x0800100F);put(p, 4);put(p, 2);put(p, 0x08001010);put(p, 4);put(p, 1);pad8(p);
}
// D319: SPF launches the container thread before it checks the other properties and does not destroy it when they fail (apm_gpr_cmd_parser.c,
// cu.c), so each failed container leaks a DSP thread; D318's eighth failure crashed the ADSP. Few probes, most likely first. Only the type is mandatory.
static unsigned gContMode = 2;
static void contBlock(Pkt &p, const GSpec &g, unsigned n) {
    const unsigned np = gContMode == 0 ? 1 : 4;
    const unsigned body = 4 + 8 + 16 + (np == 4 ? 36 : 0);
    param(p, 1, 0x08001000, (body + 7) & ~7u);put(p, 1);put(p, 0x5000 + n);put(p, np);
    put(p, 0x08001011);put(p, 8);put(p, 1);put(p, g.cap);   // container type: version 1, type id
    if (np == 4) {
        const bool dc = gContMode == 1;
        put(p, 0x08001012);put(p, 4);put(p, dc ? 2 : g.pos);
        put(p, 0x08001013);put(p, 4);put(p, dc ? 0xFFFFFFFFu : g.stack);
        put(p, 0x08001014);put(p, 4);put(p, dc ? 0xFFFFFFFFu : g.dom);
    }
    pad8(p);
}
static int openSpecN(const GSpec &g, unsigned n) {
    Pkt p;begin(p, 1, 1, 0x01001000, true);
    sgBlock(p, n);
    if (g.blocks & 1) contBlock(p, g, n);
    if (g.blocks & 2) {param(p, 1, 0x08001002, 40 - 16);put(p, 1);put(p, 0x4000 + n);put(p, 0x5000 + n);put(p, 1);put(p, g.mod);put(p, 0x6000 + n);pad8(p);}
    if (g.blocks & 4) {param(p, 1, 0x08001003, 48 - 16);put(p, 1);put(p, 0x6000 + n);put(p, 1);put(p, 0x08001015);put(p, 8);put(p, g.ip);put(p, g.op);pad8(p);}
    if (g.blocks & 8) {param(p, 1, 0x08001004, 24 - 16);put(p, 0);pad8(p);}
    finish(p, true);
    const uint32_t from = __atomic_load_n(&gGprN, __ATOMIC_ACQUIRE);
    if (meizu21_adsp_send(gGprChannel, p.b, p.n)) return -2;
    return waitFor(from, 0x01001000, 0, 3000);
}
// a probe: open with fresh ids, then CLOSE_ALL; its answer is kept in gLastClose (bit set = CLOSE_ALL failed after this probe)
static int freshOpen(const GSpec &g) {const int st = openSpecN(g, ++gProbeN);const int ca = closeAll();gLastClose = ca != 0;return st;}
static int graphCloseRaw() {
    Pkt p;begin(p, 1, 1, 0x01001004, true);param(p, 1, 0x08001005, 8);put(p, 1);put(p, 0x4001);finish(p, true);
    const uint32_t from = __atomic_load_n(&gGprN, __ATOMIC_ACQUIRE);
    if (meizu21_adsp_send(gGprChannel, p.b, p.n)) return -2;
    return waitFor(from, 0x01001004, 0, 3000);
}
// D328: a graph with a data source in front of the I2S sink: WR_SHARED_MEM_EP (0x07001000, instance 0x7000+n) in one generic container, I2S sink (0x0700100A, instance
// 0x6000+n) in another, one connection source output port 1 -> sink input port 2 (PORT_ID_I2S_INPUT). Blocks and sizes as upstream audioreach_alloc_graph_pkt would build them.
static int openTwoN(unsigned n) {
    Pkt p;begin(p, 1, 1, 0x01001000, true);
    sgBlock(p, n);
    param(p, 1, 0x08001000, 56);put(p, 2);                                                         // two containers, the type is the only property
    put(p, 0x5000 + n);put(p, 1);put(p, 0x08001011);put(p, 8);put(p, 1);put(p, 0x0B001001);
    put(p, 0x5100 + n);put(p, 1);put(p, 0x08001011);put(p, 8);put(p, 1);put(p, 0x0B001001);pad8(p);
    param(p, 1, 0x08001002, 48);put(p, 2);                                                         // module lists: {sub-graph, container, count, {module, instance}}
    put(p, 0x4000 + n);put(p, 0x5000 + n);put(p, 1);put(p, 0x07001000);put(p, 0x7000 + n);
    put(p, 0x4000 + n);put(p, 0x5100 + n);put(p, 1);put(p, 0x0700100A);put(p, 0x6000 + n);pad8(p);
    param(p, 1, 0x08001003, 56);put(p, 2);                                                         // module properties: port counts
    put(p, 0x7000 + n);put(p, 1);put(p, 0x08001015);put(p, 8);put(p, 0);put(p, 1);
    put(p, 0x6000 + n);put(p, 1);put(p, 0x08001015);put(p, 8);put(p, 1);put(p, 0);pad8(p);
    param(p, 1, 0x08001004, 24);put(p, 1);put(p, 0x7000 + n);put(p, 1);put(p, 0x6000 + n);put(p, 2);pad8(p);   // connection
    finish(p, true);
    const uint32_t from = __atomic_load_n(&gGprN, __ATOMIC_ACQUIRE);
    if (meizu21_adsp_send(gGprChannel, p.b, p.n)) return -2;
    return waitFor(from, 0x01001000, 0, 3000);
}
// media format of the source: SET_CFG with PARAM_ID_MEDIA_FORMAT {media_format header, PCM payload}, as upstream audioreach_shmem_set_media_format (48 kHz, 16 bit, stereo);
// upstream sends it to the module instance as destination port, the APM instance 1 is the fallback
static int shmFormat(unsigned n, unsigned dest) {
    Pkt p;begin(p, 1, dest, 0x01001006, true);
    param(p, 0x7000 + n, 0x0800100C, 32);
    put(p, 1);put(p, 0x09001000);put(p, 36);                                  // media_format: fixed point, PCM, payload_size (upstream: total - 12)
    put(p, 48000);put16(p, (uint16_t)meizu21_amp_bits, 1);put16(p, (uint16_t)meizu21_amp_bits, (uint16_t)(meizu21_amp_bits - 1));put16(p, 1, 2);put(p, 0x00000201);pad8(p);   // rate, bit width, LSB aligned, bits/sample, q15, little endian, 2 channels, FL FR
    finish(p, true);
    const uint32_t from = __atomic_load_n(&gGprN, __ATOMIC_ACQUIRE);
    if (meizu21_adsp_send(gGprChannel, p.b, p.n)) return -2;
    return waitFor(from, 0x01001006, 0, 3000);
}
// D328: DATA_CMD_WR_SH_MEM_EP_DATA_BUFFER_V2 (0x0400100A): destination the source module instance, source our port, token = buffer index | length << 16 (q6apm_write_async)
static int shmWrite(unsigned n, uint64_t iova, uint32_t len, unsigned idx) {
    Pkt p;begin(p, 1, 0x7000 + n, 0x0400100A, false);
    // buf_addr lsw/msw, mem_map_handle, buf_size, timestamp lsw/msw, flags, metadata address lsw/msw, metadata handle, metadata size
    put(p, (uint32_t)iova);put(p, (uint32_t)(iova >> 32));put(p, gShmHandle);put(p, len);put(p, 0);put(p, 0);put(p, 0);put(p, 0);put(p, 0);put(p, 0);put(p, 0);
    finish(p, false);
    {const uint32_t tok = idx | (len << 16);memcpy(p.b + 16, &tok, 4);}   // word 4 of the header is the token
    return meizu21_adsp_send(gGprChannel, p.b, p.n);
}
void gprThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "meizu21-gpr");
    for (unsigned i = 0; i < 600 && !gGprUp; i++) IOSleep(100);
    if (!gGprUp) {IOLog("MEIZU GPR: channel adsp_apps never came up\n");thread_terminate(current_thread());return;}
    IOSleep(3000);
    {Pkt p;begin(p, 1, 1, 0x01001021, false);finish(p, false);send(p, 0x01001021, 0x02001007, 2000, "GET_SPF_STATE");}
    prmCore(1);
    // D341: no PRM clock request for the secondary MI2S bit clock (0x102): the DSP requests it itself, and holding it makes START fail (as 0x100 did for the primary)
    // D325: the device tree says every MI2S needs the LPASS hardware vote (qcom,mi2s-tdm-is-hw-vote-needed, clock-names lpass_audio_hw_vote / lpass_core_hw_vote): also request
    // the other hardware blocks of the PRM (Linux q6prm: Q6PRM_HW_CORE_ID_LPASS 1, DCODEC 2); each answer is logged by send()
    prmCore(2);
    IOSleep(50);
    meizu21_mi2s_sample("D325 after audio hw vote");
    IOLog("MEIZU GPR: MI2S pins -> %d\n", meizu21_mi2s_pins(1));
    meizu21_mi2s_sample("pins on, clock requested, no graph");
    IOSleep(100);
    ampLook("clock requested, no graph");
    // D316: bisect the failing layer, every open from a clean APM (CLOSE_ALL first)
    bool open = false;unsigned fc = 3, fp = 4, ff = 2, fd = 2, fs = 8192;
    gSrc = 1;gOob = false;gModId = 0x0700100A;gMaxIp = 1;gMaxOp = 0;
    const GSpec base = {0, 0x0B001001, 4, 0, 8192, 2, 0x0700100A, 1, 0};   // GC
    unsigned closeFails = 0;
    // D320: a container is bound to its sub-graph only by the module list (apm_parse_modules_list); a container without modules fails its own
    // GRAPH_OPEN, so D316-D319's container-only probes could never work. The full I2S sink graph with a valid container type was never tried.
    // At most three tries (each failure leaks a container thread in the DSP), first success wins.
    static const struct {unsigned type, mode, pos;const char *name;} tries[3] = {
        {0x0B001001, 0, 4, "GC, type only"}, {0x0B001001, 2, 4, "GC, pos 4, stack 8192, domain 2"}, {0x0B001000, 2, 2, "SC, pos 2, stack 8192, domain 2"}};
    for (unsigned k = 0; k < 3 && !open; k++) {
        gContMode = tries[k].mode;GSpec g = base;g.blocks = 15;g.cap = tries[k].type;g.pos = tries[k].pos;
        const int st = openSpecN(g, k + 1);
        IOLog("MEIZU GPR D320: I2S sink graph, %s -> %d\n", tries[k].name, st);
        if (st == 0) {open = true;gOpenN = k + 1;fc = tries[k].type;fp = tries[k].pos;}
    }
    if (!open) IOLog("MEIZU GPR D320: no graph opened\n");
    // D328: with a data source in front of the I2S sink, does the interface generate frame sync (WS, GPIO123) and does the amplifier PLL lock? At most two graphs.
    (void)open;(void)closeAll();   // the graph D320's code opened goes away first
    meizu21_mi2s_cfg("before graph");
    for (unsigned sd = 1; sd <= 2; sd++) {
        const unsigned n = 200 + sd;gOpenN = n;
        const int op = openTwoN(n);
        IOLog("MEIZU GPR D328: source+sink graph open (sd %u) -> %d\n", sd, op);
        if (op != 0) {(void)closeAll();continue;}
        int fm = shmFormat(n, 0x7000 + n);
        IOLog("MEIZU GPR D328: source media format to module port -> %d\n", fm);
        if (fm != 0) {fm = shmFormat(n, 1);IOLog("MEIZU GPR D328: source media format to APM port -> %d\n", fm);}
        const int cfg = graphConfig(0, 1, sd);
        const int pr = apmQuiet(0x01001001, 0x4000 + n);
        IOLog("MEIZU GPR D328: I2S config %d, PREPARE %d\n", cfg, pr);
        int st = -9;
        if (pr == 0 && !meizu21_audio_shm_test) {st = apmQuiet(0x01001002, 0x4000 + n);IOLog("MEIZU GPR D329: START without data %d\n", st);}
        if (pr == 0 && meizu21_audio_shm_test) {
            // D328: the audio streams get an SMMU context (exact streams of D310), the buffer is mapped to the DSP, two periods of a 1 kHz tone are queued, then START
            meizu21_audio_smmu_poll("D328 before takeover");
            if (!shmFromSmmu()) IOLog("MEIZU GPR D328: no SMMU-mapped buffer\n");
            else {
                meizu21_audio_smmu_poll("D328 after takeover");
                const int mp = shmMap();
                meizu21_audio_smmu_poll("D328 after map");
                if (mp >= 0) {
                    int16_t *pcm = (int16_t *)gShmVa;
                    for (unsigned i = 0; i < 2048; i++) {const int ph = (int)(i % 48);const int v = ph < 24 ? (ph < 12 ? ph * 700 : (24 - ph) * 700) : (ph < 36 ? -(ph - 24) * 700 : -(48 - ph) * 700);pcm[2 * i] = (int16_t)v;pcm[2 * i + 1] = (int16_t)v;}
                    __asm__ volatile("dsb sy" ::: "memory");
                    IOLog("MEIZU GPR D328: writing the first buffer (4096 bytes at I/O address %llx)\n", (unsigned long long)gShmPhys);
                    IOSleep(20);
                    const int w0 = shmWrite(n, gShmDsp, 4096, 0);
                    IOSleep(100);meizu21_audio_smmu_poll("D328 after write 1");
                    IOLog("MEIZU GPR D328: write 1 sent %d\n", w0);
                    const int w1 = shmWrite(n, gShmDsp + 4096, 4096, 1);
                    IOSleep(100);meizu21_audio_smmu_poll("D328 after write 2");
                    IOLog("MEIZU GPR D328: write 2 sent %d\n", w1);
                    st = apmQuiet(0x01001002, 0x4000 + n);
                    IOLog("MEIZU GPR D328: START %d\n", st);
                    meizu21_audio_smmu_poll("D328 after start");
                }
            }
        }
        if (st == 0) {
            for (unsigned k = 0; k < 3; k++) {
                IOSleep(100);
                IOLog("MEIZU GPR D328: after %u ms: toggles SCK %u WS %u SD0 %u SD1 %u (of 20000 reads)\n", 100 * (k + 1),
                      meizu21_pad_toggles(0), meizu21_pad_toggles(2), meizu21_pad_toggles(1), meizu21_pad_toggles(3));
                meizu21_audio_smmu_poll("D328 running");
            }
            meizu21_mi2s_cfg("graph running");
            ampLook("D328 running");
        }
        (void)apmQuiet(0x01001003, 0x4000 + n);
        (void)apmQuiet(0x01001004, 0x4000 + n);
        (void)closeAll();
        if (st == 0) break;
    }
    meizu21_mi2s_pins(0);
    IOLog("MEIZU GPR: sequence finished, %u packets received\n", (unsigned)gGprN);
    // D330: no scan; the shared-memory test runs in single steps on demand: serial "tune audio N" (meizu21_audio_stage) late, so it does not share the modem_a volume cache with the Wi-Fi firmware reads
    {const int fw = meizu21_amp_fw_boot();IOLog("MEIZU AUDIO: amplifier firmware %d\n", fw);}   // D351
    gBootDone = 1;
    thread_terminate(current_thread());
}
}
// D330: the shared-memory test in single steps, each started from the serial console ("tune audio N") so the last line on the serial log pins a crash to its step.
// 1 graph (source + I2S sink) open, formats, PREPARE   2 SMMU takeover of the audio streams, buffer   3 switch off the SMMU global fault interrupt   4 map the buffer to the DSP
// 5 write buffer 1   6 write buffer 2   7 START and sample the pads   8 STOP, CLOSE   9 poll the SMMU fault registers only
static unsigned gCfgType = 0, gCfgIdx = 1;   // D341: secondary MI2S (device tree)
static unsigned gCfgSd = 1;   // D336: data line of the I2S interface (tune audio 11 -> 1, 12 -> 2)
static unsigned gN = 300;static bool gFast = false;
extern "C" int meizu21_amp_bypass;static volatile int meizu21_au_restart;
// D431: serial "tune audio 66" keeps the next 8192 frames (left channel) as written by the plug-in and as handed to the DSP and prints them;
static volatile int gAuDumpArm;
static int32_t gDumpIn[8192], gDumpOut[8192];static volatile uint32_t gDumpInN, gDumpOutN, gDumpAt;
static struct {uint32_t frames, peak, bits, zeros, jumps, differ, gap, under;int32_t last;uint64_t at;} gAuIn;
extern "C" void meizu21_audio_stage(unsigned st) {
    unsigned &n = gN;
    if (!gGprChannel) {IOLog("MEIZU AUDIO STAGE %u: no GPR channel\n", st);return;}
    if (!gFast) IOLog("MEIZU AUDIO STAGE %u: begin\n", st);
    if (!gFast) IOSleep(200);
    switch (st) {
    case 1: {
        if (!gFast) {(void)closeAll();gShmHandle = 0;}
        else if (gOpenN) {(void)apmQuiet(0x01001003, 0x4000 + gOpenN);(void)apmQuiet(0x01001004, 0x4000 + gOpenN);}
        gOpenN = ++n;
        gContMode = 0;
        // D332: pins, votes and clock (the boot sequence has given them back)
        IOLog("MEIZU AUDIO STAGE 1: MI2S pins -> %d, i2s0 pins -> %d\n", meizu21_mi2s_pins(1), meizu21_mi2s0_pins(1));
        (void)prmCore(1);(void)prmCore(2);   // D341: no bit-clock request at all, the DSP asks for its own clock
        IOSleep(50);meizu21_mi2s_sample("stage 1, clock on");
        const int op = openTwoN(n);IOLog("MEIZU AUDIO STAGE 1: graph open -> %d\n", op);
        if (op != 0) {(void)closeAll();break;}
        int fm = shmFormat(n, 0x7000 + n);if (fm != 0) fm = shmFormat(n, 1);
        const int cfg = graphConfig(gCfgType, gCfgIdx, gCfgSd);
        const int pr = apmQuiet(0x01001001, 0x4000 + n);
        IOLog("MEIZU AUDIO STAGE 1: source format %d, I2S config (type %u, interface %u, data line %u) %d, PREPARE %d\n", fm, gCfgType, gCfgIdx, gCfgSd, cfg, pr);
        break;
    }
    case 2: {
        const bool ok = shmFromSmmu();
        IOLog("MEIZU AUDIO STAGE 2: takeover %s, buffer I/O address %llx\n", ok ? "done" : "FAILED", (unsigned long long)gShmPhys);
        meizu21_audio_smmu_poll("stage 2");
        break;
    }
    case 3: {
        const int r = meizu21_au_clear_gfie();IOLog("MEIZU AUDIO STAGE 3: GFIE step %d\n", r);
        meizu21_audio_smmu_poll("stage 3");
        break;
    }
    case 4: {
        const int mp = shmMap();IOLog("MEIZU AUDIO STAGE 4: map -> %d handle %x\n", mp, gShmHandle);
        meizu21_audio_smmu_poll("stage 4");
        break;
    }
    case 5: case 6: {
        if (st == 5) {
            int16_t *pcm = (int16_t *)gShmVa;
            for (unsigned i = 0; i < 16384; i++) {const int ph = (int)(i % 48);const int v = ph < 24 ? (ph < 12 ? ph * 700 : (24 - ph) * 700) : (ph < 36 ? -(ph - 24) * 700 : -(48 - ph) * 700);pcm[2 * i] = (int16_t)v;pcm[2 * i + 1] = (int16_t)v;}
            __asm__ volatile("dsb sy" ::: "memory");
        }
        int bad = 0;
        for (unsigned k = 0; k < 8; k++) {const unsigned idx = (st - 5) * 8 + k;if (shmWrite(n, gShmDsp + (uint64_t)idx * 4096, 4096, idx)) bad++;}
        IOLog("MEIZU AUDIO STAGE %u: 8 buffers queued, %d failed to send\n", st, bad);
        IOSleep(100);meizu21_audio_smmu_poll("after write");
        break;
    }
    case 7: {
        const int s7 = apmQuiet(0x01001002, 0x4000 + n);IOLog("MEIZU AUDIO STAGE 7: START %d\n", s7);
        IOSleep(25);meizu21_scan_pads("25 ms");
        IOSleep(40);meizu21_scan_pads("70 ms");
        IOSleep(40);meizu21_scan_pads("120 ms");
        meizu21_audio_smmu_poll("running");
        meizu21_mi2s_cfg("stage 7");
        ampLook("stage 7 a");
        IOLog("MEIZU AUDIO STAGE 7: data pads mask %02x (bit 0 g121 sck, 1 g122 sd0, 2 g123 ws, 3 g124 sd1; bit 4 g126 sck, 5 g127, 6 g128, 7 g129 ws)\n", meizu21_scan_mask(20000));
        ampLook("stage 7 b");
        break;
    }
    case 8: {
        (void)apmQuiet(0x01001003, 0x4000 + n);(void)apmQuiet(0x01001004, 0x4000 + n);
        if (!gFast) {(void)closeAll();gShmHandle = 0;}
        break;
    }
    case 14: {
        // D346: tone through the amplifiers (run stages 1-7 first: graph, takeover, map, buffers, START)
        for (unsigned w = 0; w < 30; w++) {
            for (unsigned k = 0; k < 8; k++) {(void)shmWrite(n, gShmDsp + (uint64_t)k * 4096, 4096, k);IOSleep(2);}
            if (w == 1) {const int pr = meizu21_amp_play(1);IOLog("MEIZU AUDIO STAGE 14: amplifiers on -> %d\n", pr);}
            IOSleep(125);
        }
        IOLog("MEIZU AUDIO STAGE 14: amplifiers off -> %d\n", meizu21_amp_play(0));
        break;
    }
    case 62: case 63: meizu21_amp_var = st == 62 ? 54 : 22;IOLog("MEIZU AUDIO: amplifier variant %d\n", meizu21_amp_var);break;
    case 64: case 65: meizu21_amp_bypass = st == 64;meizu21_au_restart = 1;IOLog("MEIZU AUDIO: D429 amp bypass %d (the stream restarts with the next sound)\n", meizu21_amp_bypass);break;
    case 66: gDumpInN = gDumpOutN = gDumpAt = 0;gAuDumpArm = 1;IOLog("MEIZU AUDIO: D431 dump armed (8192 frames in and out)\n");break;
    case 60: case 61: meizu21_amp_bits = st == 60 ? 16 : 32;IOLog("MEIZU AUDIO: link width %d bit\n", meizu21_amp_bits);break;
    case 50: case 51: case 52: case 53: case 54: case 55: case 56: case 57: case 58: meizu21_amp_cmd(st - 50);break;
    case 15: IOLog("MEIZU AUDIO STAGE 15: amplifiers on (variant %d) -> %d\n", meizu21_amp_var, meizu21_amp_play(1));break;
    case 16: IOLog("MEIZU AUDIO STAGE 16: amplifiers off -> %d\n", meizu21_amp_play(0));break;
    case 30: case 31: case 32: case 33: case 34: case 35: case 36: case 37: case 38: case 39: case 40: case 41: case 42: case 43: case 44: case 45:
        meizu21_amp_var = (int)st - 30;IOLog("MEIZU AUDIO: amplifier variant %d\n", meizu21_amp_var);break;
    case 9: meizu21_audio_smmu_poll("manual");break;
    case 13: {
        // D340: D339's result lines got lost on the serial log while the sweep ran; the results are kept and printed together at the end, slowly.
        // Configurations that have a chance: LPAIF type 0, 1, 2, 5 x interface 0, 1 x data line 1, 2. For each that STARTs, both amplifiers are asked whether their PLL locks
        // (reference codes 0x21 = 3.072 MHz, 0x1B = 1.536 MHz) while data keeps flowing; lock mask: bit 0 0x40/0x21, 1 0x40/0x1B, 2 0x41/0x21, 3 0x41/0x1B.
        struct Res {unsigned t, i, s;int cfg, pr, mp, st;unsigned pads, lock;};
        static Res res[8];unsigned nres = 0;
        static const unsigned cf[4][2] = {{0, 1}, {0, 2}, {0, 3}, {0, 0}};   // D341: secondary first
        static const unsigned codes[2] = {0x21, 0x1B};
        for (unsigned ci = 0; ci < 4; ci++) for (unsigned sd = 1; sd <= 2; sd++) {
            Res &r = res[nres++];r = {cf[ci][0], cf[ci][1], sd, -9, -9, -9, -9, 0, 0};
            (void)closeAll();gOpenN = ++n;gContMode = 0;
            if (openTwoN(n) != 0) {(void)closeAll();continue;}
            int fm = shmFormat(n, 0x7000 + n);if (fm != 0) (void)shmFormat(n, 1);
            r.cfg = graphConfig(r.t, r.i, sd);
            r.pr = apmQuiet(0x01001001, 0x4000 + n);
            r.mp = shmMap();
            auto feed = [&]() {for (unsigned k = 0; k < 8; k++) {(void)shmWrite(n, gShmDsp + (uint64_t)k * 4096, 4096, k);IOSleep(2);}};   // D341: never more than 8 outstanding (16 jammed the GLINK queue)
            feed();IOSleep(40);
            r.st = apmQuiet(0x01001002, 0x4000 + n);
            if (r.cfg == 0 && r.pr == 0 && r.mp == 0 && r.st == 0) {
                IOSleep(20);r.pads = meizu21_scan_mask(6000);
                for (unsigned a = 0x40; a <= 0x41; a++) for (unsigned c = 0; c < 2; c++) {
                    feed();
                    uint32_t o[4];const int e = meizu21_amp_pll_probe(a, codes[c], o);
                    if (!e && (o[1] & 2)) r.lock |= 1u << ((a - 0x40) * 2 + c);
                }
            }
            (void)apmQuiet(0x01001003, 0x4000 + n);(void)apmQuiet(0x01001004, 0x4000 + n);
            IOSleep(30);
        }
        (void)closeAll();
        meizu21_audio_smmu_poll("sweep3 end");
        IOSleep(2000);
        IOLog("MEIZU AUDIO SWEEP3 results (type interface line: cfg prep map START pads lock)\n");
        for (unsigned k = 0; k < nres; k++) {
            IOLog("MEIZU AUDIO SWEEP3 %u %u %u: cfg %d prep %d map %d START %d pads %02x lock %x\n", res[k].t, res[k].i, res[k].s, res[k].cfg, res[k].pr, res[k].mp, res[k].st, res[k].pads, res[k].lock);
            IOSleep(80);
        }
        break;
    }
    case 11: case 12: gCfgSd = st - 10;IOLog("MEIZU AUDIO: data line %u selected for the next stage 1\n", gCfgSd);break;
    case 10: {
        // D334: every interface configuration that START accepted in D322 (LPAIF type x interface x data line), each run with data flowing; which pads toggle?
        // The takeover (stage 2) and the pins (stage 1) are assumed to be in place. Format of a result line: type idx sd: START status, pads that toggled (bit 0-3 g121-g124, bit 4-7 g126-g129).
        static const unsigned tys[] = {0, 1, 2, 3, 5};
        for (unsigned ti = 0; ti < 5; ti++) for (unsigned ix = 0; ix < 2; ix++) for (unsigned sd = 1; sd <= 2; sd++) {
            (void)closeAll();gOpenN = ++n;gContMode = 0;
            if (openTwoN(n) != 0) {IOLog("MEIZU AUDIO SWEEP %u %u %u: open failed\n", tys[ti], ix, sd);(void)closeAll();continue;}
            int fm = shmFormat(n, 0x7000 + n);if (fm != 0) (void)shmFormat(n, 1);
            const int cfg = graphConfig(tys[ti], ix, sd);
            const int pr = apmQuiet(0x01001001, 0x4000 + n);
            const int mp = shmMap();
            int bad = 0;for (unsigned k = 0; k < 8; k++) {if (shmWrite(n, gShmDsp + (uint64_t)k * 4096, 4096, k)) bad++;IOSleep(3);}
            IOSleep(60);   // D335: the transmit queue to the DSP must drain, else START is not sent (-2)
            const int stt = apmQuiet(0x01001002, 0x4000 + n);
            unsigned m1 = 0, m2 = 0;
            if (stt == 0) {IOSleep(20);m1 = meizu21_scan_mask(6000);IOSleep(30);m2 = meizu21_scan_mask(6000);}
            IOLog("MEIZU AUDIO SWEEP %u %u %u: cfg %d prep %d map %d send-fail %d START %d pads %02x %02x\n", tys[ti], ix, sd, cfg, pr, mp, bad, stt, m1, m2);
            (void)apmQuiet(0x01001003, 0x4000 + n);(void)apmQuiet(0x01001004, 0x4000 + n);
            IOSleep(30);
        }
        (void)closeAll();
        meizu21_audio_smmu_poll("sweep end");
        break;
    }
    default: break;
    }
    if (!gFast) IOLog("MEIZU AUDIO STAGE %u: done\n", st);
}
// D347: /dev/meizu-audio-0, the sink of the iOS audio plug-in (MeizuAudio.driver): 48 kHz, 16 bit, 2 channels written by the HAL's I/O thread. A ring buffer takes the writes
// (EAGAIN when full: the plug-in must not wait); a pump thread brings the whole chain up when loud samples arrive (graph open, SMMU takeover once, map, START, amplifiers on),
// feeds the DSP's shared-memory buffers (mono mix of both channels, volume, -12 dB safety), and takes everything down again after four seconds of silence.
struct AuVol {uint32_t below, muted;};   // below: eighths of a dB under the loudest; muted
#define AU_SET_VOLUME _IOW('m', 1, AuVol)
struct AuLog {char s[160];};
#define AU_LOG _IOW('m', 2, AuLog)   // D350: the plug-in's messages (its stderr is lost) into the kernel log
static IOLock *gAuLock;
static uint8_t gAuRing[1048576];   // D369: 32-bit stereo, 8 bytes a frame: 2.7 s
static uint32_t gAuOnset, gAuSlack = 49152;static bool gAuOnsetSet;   // D369: ring position of the first loud sample after silence
static volatile uint32_t gAuW, gAuR, gAuBelow, gAuMuted;
static volatile uint64_t gAuLoudMs;
static volatile int gAuUp;
static uint64_t auNowMs() {uint64_t ns = 0;absolutetime_to_nanoseconds(mach_absolute_time(), &ns);return ns / 1000000;}
static int auOpen(dev_t, int, int, struct proc *) {return 0;}
static int auClose(dev_t, int, int, struct proc *) {return 0;}
static int auRead(dev_t, struct uio *, int) {return 0;}
static int auWrite(dev_t, struct uio *u, int) {
    const user_ssize_t len = uio_resid(u);
    if (len <= 0) return 0;
    if (!gAuLock) return EAGAIN;
    IOLockLock(gAuLock);
    // D351: never refuse. D350's log: while the chain was idle the ring filled with Safari's quiet lead-in and every later write was refused (271360 of 279360 frames), so
    // the loud part never reached the loudness check and the stream never started. The oldest bytes give way instead.
    if ((uint32_t)len > sizeof gAuRing) {IOLockUnlock(gAuLock);return EINVAL;}
    if ((uint32_t)len > sizeof gAuRing - (gAuW - gAuR)) gAuR = gAuW + (uint32_t)len - (uint32_t)sizeof gAuRing;
    uint32_t left = (uint32_t)len, pos = gAuW % sizeof gAuRing;int err = 0;bool loud = false;
    while (left && !err) {
        uint32_t c = sizeof gAuRing - pos;if (c > left) c = left;
        err = uiomove((const char *)gAuRing + pos, (int)c, u);
        if (err) break;
        const int32_t *sm = (const int32_t *)(gAuRing + pos);
        for (uint32_t i = 0; i + 1 < c / 4; i += 2) {   // D431: statistics of what arrives
            const int32_t l = sm[i], r = sm[i + 1];const uint32_t al = l < 0 ? 0u - (uint32_t)l : (uint32_t)l, ar = r < 0 ? 0u - (uint32_t)r : (uint32_t)r;
            gAuIn.frames++;if (al > gAuIn.peak) gAuIn.peak = al;if (ar > gAuIn.peak) gAuIn.peak = ar;gAuIn.bits |= (uint32_t)l | (uint32_t)r;
            if (!l && !r) gAuIn.zeros++;if (l != r) gAuIn.differ++;
            const int64_t step = (int64_t)l - gAuIn.last;if (step > (1LL << 30) || step < -(1LL << 30)) gAuIn.jumps++;gAuIn.last = l;
            if (gAuDumpArm && gDumpInN < 8192 && (gDumpInN || al > 0x20000)) gDumpIn[gDumpInN++] = l;
        }
        for (uint32_t i = 0; i < c / 4; i++) if (sm[i] > 0x20000 || sm[i] < -0x20000) {   // D351: any sound (2 of 32768 in 16-bit terms; Darwin's software volume makes media very small)
            if (!loud && !gAuOnsetSet) {gAuOnset = (gAuW + 4 * i) & ~7u;gAuOnsetSet = true;}
            loud = true;break;
        }
        pos = (pos + c) % sizeof gAuRing;gAuW += c;left -= c;
    }
    if (loud) gAuLoudMs = auNowMs();
    {const uint64_t now = auNowMs();if (gAuIn.at && now - gAuIn.at < 1000 && now - gAuIn.at > gAuIn.gap) gAuIn.gap = (uint32_t)(now - gAuIn.at);gAuIn.at = now;}
    IOLockUnlock(gAuLock);
    return err;
}
static int auIoctl(dev_t, u_long cmd, caddr_t data, int, struct proc *) {
    if (cmd == AU_SET_VOLUME && data) {const AuVol *v = (const AuVol *)data;gAuBelow = v->below;gAuMuted = v->muted;IOLog("MEIZU AUDIO DEV: volume %u/8 dB under, muted %u\n", v->below, v->muted);return 0;}
    if (cmd == AU_LOG && data) {char line[161];memcpy(line, data, 160);line[160] = 0;IOLog("MEIZU AUDIO HAL: %s\n", line);return 0;}
    return ENOTTY;
}
static int auStop(struct tty *, int) {return 0;}
static int auReset(int) {return 0;}
static int auSelect(dev_t, int, void *, struct proc *) {return ENODEV;}
static const struct cdevsw auCdevsw = {.d_open = auOpen, .d_close = auClose, .d_read = auRead, .d_write = auWrite, .d_ioctl = auIoctl, .d_stop = auStop, .d_reset = auReset,
 .d_select = auSelect, .d_mmap = eno_mmap, .d_strategy = eno_strat, .d_reserved_1 = eno_getc, .d_reserved_2 = eno_putc};
static const uint16_t auGainTab[17] = {32768, 23197, 16422, 11626, 8231, 5827, 4125, 2920, 2067, 1463, 1036, 733, 519, 367, 260, 184, 130};   // 0, -3 ... -48 dB, Q15
// D428-AU-BEGIN: the fallback processing (amplifiers' firmware not running), integer only; tested on the build host (checks/au_process_test.py).
// Mono mix at full precision, the same 250 Hz high-pass with its rounding error carried, then a look-ahead peak limiter in place of the
// per-sample wave shaper (everything above 12000 of 32767 was bent 4:1 sample by sample). The ceiling is what a full-scale input reached
// before (14800 of 32767), so nothing gets louder at the peaks: the speaker has no protection running.
#define AU_AHEAD 64
#define AU_CEILING ((int64_t)14800 << 16)
#define AU_ONE ((int64_t)1 << 30)
struct AuDsp {int64_t x1, x2, y1, y2, err, gain;int64_t delay[AU_AHEAD], need[AU_AHEAD];uint32_t at, seed;bool live;};
static void auDspReset(AuDsp &d) {const uint32_t seed = d.seed;bzero(&d, sizeof d);d.seed = seed ? seed : 0x1234567u;d.gain = AU_ONE;for (unsigned k = 0; k < AU_AHEAD; k++) d.need[k] = AU_ONE;}
// one stereo frame in (32-bit), volume g (Q15); one mono sample out (32-bit scale), AU_AHEAD frames later
static int32_t auDspStep(AuDsp &d, int32_t left, int32_t right, int32_t g) {
    if (!d.live) {auDspReset(d);d.live = true;}
    const int64_t x0 = ((int64_t)left + (int64_t)right) >> 3;   // mono, a quarter of 32-bit scale (headroom for the filter)
    const int64_t acc = 262295163LL * x0 + (-524590327LL) * d.x1 + 262295163LL * d.x2 - (-524449853LL) * d.y1 - 256295344LL * d.y2 + d.err;
    const int64_t y0 = acc >> 28;
    d.err = acc - y0 * ((int64_t)1 << 28);
    d.x2 = d.x1;d.x1 = x0;d.y2 = d.y1;d.y1 = y0;
    const int64_t v = (y0 * 4 * g) >> 15, a = v < 0 ? -v : v;
    // the slot at 'at' holds the sample that now leaves; the new one takes its place and leaves AU_AHEAD frames from here
    const int64_t out = d.delay[d.at], outNeed = d.need[d.at];
    d.delay[d.at] = v;d.need[d.at] = a > AU_CEILING ? (AU_CEILING << 30) / a : AU_ONE;
    d.at = (d.at + 1) % AU_AHEAD;
    // the gain may not exceed what any waiting sample needs, reached along a straight ramp that ends when it leaves
    int64_t target = outNeed;
    for (unsigned k = 0; k < AU_AHEAD; k++) {
        const int64_t n = d.need[(d.at + k) % AU_AHEAD];
        if (n < AU_ONE) {const int64_t t = n + (((AU_ONE - n) * (int64_t)(k + 1)) / AU_AHEAD);if (t < target) target = t;}
    }
    const int64_t up = d.gain + ((AU_ONE - d.gain) >> 12) + 1;   // release, about 85 ms
    d.gain = up < target ? up : target;if (d.gain > AU_ONE) d.gain = AU_ONE;
    int64_t o = (out * d.gain) >> 30;
    if (o > AU_CEILING) o = AU_CEILING;if (o < -AU_CEILING) o = -AU_CEILING;
    return (int32_t)o;
}
// 32-bit to 16-bit with triangular dither (silence stays silent)
static int16_t auDither(AuDsp &d, int32_t v) {
    if (!v) return 0;
    d.seed = d.seed * 1664525u + 1013904223u;const int32_t r1 = (int32_t)(d.seed >> 16);
    d.seed = d.seed * 1664525u + 1013904223u;const int32_t r2 = (int32_t)(d.seed >> 16);
    int64_t s = ((int64_t)v + r1 - r2 + 32768) >> 16;
    if (s > 32767) s = 32767;if (s < -32768) s = -32768;
    return (int16_t)s;
}
// D428-AU-END
static AuDsp gAuDsp;static uint32_t gAuSkipped, gAuDropped;
static void auFill(uint8_t *dst) {
    static int32_t tmp[2048], res[2048];   // D369: the plug-in's samples are 32-bit signed integer (the 16-bit stream lost the quiet detail of Darwin's software volume)
    const bool w32 = (meizu21_amp_bits == 32);
    const unsigned frames = w32 ? 512 : 1024, bytes = frames * 8;
    bool have = false;
    IOLockLock(gAuLock);
    // D428: the plug-in's clock runs ahead of the DSP's: near the limit one frame a block is left out (inaudible); far beyond it, as before
    if (gAuW - gAuR > gAuSlack + 32768) {gAuR = gAuW - 16384;gAuDropped++;}
    if (gAuW - gAuR >= bytes) {
        uint32_t pos = gAuR % sizeof gAuRing, c = sizeof gAuRing - pos;if (c > bytes) c = bytes;
        memcpy(tmp, gAuRing + pos, c);if (c < bytes) memcpy((uint8_t *)tmp + c, gAuRing, bytes - c);
        gAuR += bytes;have = true;
        /* Only trim clock drift during quiet blocks or when far over slack; dropping 1 frame per loud block injects ~94 Hz phase clicks. */
        bool quiet = true;for (unsigned i = 0; i < frames * 2; i++) if (tmp[i] > 0x20000 || tmp[i] < -0x20000) {quiet = false;break;}
        if (quiet && gAuW - gAuR > 32768 + bytes) gAuR += bytes;
        else if (gAuW - gAuR > gAuSlack + 8192) {gAuR += 8;gAuSkipped++;}
    }
    else if (gAuUp) gAuIn.under++;
    IOLockUnlock(gAuLock);
    unsigned step = (gAuBelow + 12) / 24;if (step > 16) step = 16;
    const int32_t g = gAuMuted ? 0 : ((int32_t)auGainTab[step] * 23197) >> 15;   // D367: 23197 = -3 dB (was -6 dB)
    // fallback processing when the amplifiers' firmware is not running: see D428-AU above
    if (meizu21_amp_dsp_ok) {   // the amplifiers' own firmware does the equaliser and protection: plain stereo, volume only
        const int32_t gv = gAuMuted ? 0 : (int32_t)auGainTab[step];
        for (unsigned i = 0; i < frames * 2; i++) res[i] = have ? (int32_t)(((int64_t)tmp[i] * gv) >> 15) : 0;
    } else {
        for (unsigned i = 0; i < frames; i++) {
            if (have) {const int32_t v = auDspStep(gAuDsp, tmp[2 * i], tmp[2 * i + 1], g);res[2 * i] = res[2 * i + 1] = v;}
            else {gAuDsp.live = false;res[2 * i] = res[2 * i + 1] = 0;}
        }
    }
    if (!w32 && !meizu21_amp_dsp_ok) {   // D428: both channels carry the same dithered sample
        int16_t *o16 = (int16_t *)dst;for (unsigned i = 0; i < frames; i++) o16[2 * i] = o16[2 * i + 1] = auDither(gAuDsp, res[2 * i]);
        return;
    }
    if (gAuDumpArm) for (unsigned i = 0; i < frames && gDumpOutN < 8192; i++) if (gDumpOutN || res[2 * i] > 0x20000 || res[2 * i] < -0x20000) gDumpOut[gDumpOutN++] = res[2 * i];
    if (w32) memcpy(dst, res, frames * 8);
    else {int16_t *o16 = (int16_t *)dst;for (unsigned i = 0; i < frames * 2; i++) o16[i] = (int16_t)(res[i] >> 16);}
}
static bool gAuTook;
static uint32_t gAuSent, gAuBase;
extern "C" int meizu21_amp_fw_loaded(void);
static inline bool apFwLoaded_ext() {return meizu21_amp_fw_loaded() != 0;}
static bool gAu32Bad;
static bool auBring(int bits) {
    meizu21_amp_bits = bits;
    meizu21_audio_stage(1);
    if (!gAuTook) {meizu21_audio_stage(2);meizu21_audio_stage(3);gAuTook = true;}
    if (!gShmHandle) meizu21_audio_stage(4);
    if (!gShmVa) return false;
    bzero(gShmVa, 65536);__asm__ volatile("dsb sy" ::: "memory");
    gAuBase = gShmDone;gAuSent = 0;
    for (unsigned k = 0; k < 8; k++) {(void)shmWrite(gN, gShmDsp + (uint64_t)k * 4096, 4096, k);IOSleep(2);}
    gAuSent = 8;
    IOSleep(60);
    const int st = apmQuiet(0x01001002, 0x4000 + gN);
    if (st != 0) {IOLog("MEIZU AUDIO DEV: START failed %d (width %d)\n", st, bits);meizu21_audio_stage(8);return false;}
    return true;
}
static bool auStart() {
    gFast = true;
    bool ok = false;
    if (apFwLoaded_ext() && !gAu32Bad && !meizu21_amp_bypass) {
        ok = auBring(32);
        if (ok) {
            const int ap = meizu21_amp_play(1);
            IOLog("MEIZU AUDIO DEV: 32-bit slot (3.072 MHz), amplifiers %d, firmware %s\n", ap, meizu21_amp_dsp_ok ? "ALIVE" : "not alive");
            if (meizu21_amp_dsp_ok) {gFast = false;return true;}
            (void)meizu21_amp_play(0);meizu21_audio_stage(8);
        }
        gAu32Bad = true;   // do not spend the start-up time again in this boot
    }
    ok = auBring(16);
    if (!ok) {gFast = false;return false;}
    const int ap = meizu21_amp_play(1);
    IOLog("MEIZU AUDIO DEV: stream up (16-bit), amplifiers %d, firmware %s\n", ap, meizu21_amp_dsp_ok ? "alive" : "bypass");
    gFast = false;
    return true;
}
static void auEnd() {
    gFast = true;
    (void)meizu21_amp_play(0);
    meizu21_audio_stage(8);
    gFast = false;
    IOLog("MEIZU AUDIO DEV: stream down (D428 limiter; frames left out %u, backlog drops %u)\n", gAuSkipped, gAuDropped);
}
static void auPump(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "meizu21-audio");
    while (!gBootDone) IOSleep(500);
    uint64_t retry = 0, stall = 0;uint32_t lastDone = 0;
    for (;;) {
        IOSleep(4);
        const uint64_t now = auNowMs();
        if (!gAuUp) {
            if (meizu21_au_restart) {meizu21_au_restart = 0;gAu32Bad = false;}
            if (now > retry && gAuLoudMs && now - gAuLoudMs < 3000 && gAuOnsetSet && gAuW - gAuR >= 4096) {
                IOLog("MEIZU AUDIO DEV: loud samples, bringing the stream up\n");
                if (auStart()) {
                    gAuUp = 1;stall = 0;IOLockLock(gAuLock);
                    uint32_t from = gAuOnset - 4096;                       // 512 frames of lead-in before the first loud sample
                    gAuSlack = 49152 + (gAuW > from ? (gAuW - from) : 0);   // the backlog of the start-up is kept; only drift beyond it is dropped
                    if ((int32_t)(from - gAuR) > 0) gAuR = from;           // older quiet data is dropped, nothing from the sound itself
                    if ((int32_t)(gAuW - gAuR) > (int32_t)(sizeof gAuRing)) gAuR = gAuW - (uint32_t)sizeof gAuRing;
                    IOLog("MEIZU AUDIO DEV: stream starts %u frames before the end of the data\n", (gAuW - gAuR) / 8);
                    IOLockUnlock(gAuLock);
                }
                else retry = auNowMs() + 3000;
            }
            continue;
        }
        if (meizu21_au_restart) {meizu21_au_restart = 0;gAu32Bad = false;auEnd();gAuUp = 0;gAuOnsetSet = false;continue;}   // D429
        if (now - gAuLoudMs > 30000) {auEnd();gAuUp = 0;gAuOnsetSet = false;continue;}   // D369: 30 s of silence (was 4 s)
        {static uint64_t said;if (now - said > 2000) {said = now;
            IOLog("MEIZU AUDIO D431 in: frames %u peak %08x bits %08x zero %u jumps %u lr-differ %u write-gap %u ms | underrun %u skipped %u dropped %u\n",
                  gAuIn.frames, gAuIn.peak, gAuIn.bits, gAuIn.zeros, gAuIn.jumps, gAuIn.differ, gAuIn.gap, gAuIn.under, gAuSkipped, gAuDropped);
            gAuIn.frames = gAuIn.peak = gAuIn.bits = gAuIn.zeros = gAuIn.jumps = gAuIn.differ = gAuIn.gap = gAuIn.under = 0;}}
        if (gAuDumpArm && gDumpInN == 8192 && gDumpOutN == 8192) {   // one line a turn of this loop, so that none is lost
            const uint32_t side = gDumpAt >> 16, k = gDumpAt & 0xffff;const uint32_t *w = (const uint32_t *)(side ? gDumpOut : gDumpIn) + k;
            IOLog("MEIZU AUD31 %c %04x %08x %08x %08x %08x %08x %08x %08x %08x\n", side ? 'O' : 'I', k, w[0], w[1], w[2], w[3], w[4], w[5], w[6], w[7]);
            if (k + 8 < 8192) gDumpAt += 8;else if (!side) gDumpAt = 1u << 16;else {gAuDumpArm = 0;IOLog("MEIZU AUD31 end\n");}
        }
        unsigned fed = 0;
        while ((gAuSent - (gShmDone - gAuBase)) < 6 && fed < 4) {
            const unsigned slot = gAuSent % 16;
            auFill(gShmVa + (size_t)slot * 4096);
            __asm__ volatile("dsb sy" ::: "memory");
            (void)shmWrite(gN, gShmDsp + (uint64_t)slot * 4096, 4096, slot);
            gAuSent++;fed++;
        }
        {   // progress watchdog: the DSP's consumed-buffer count must keep moving
            const uint32_t dn = gShmDone - gAuBase;
            if (dn != lastDone || !stall) {lastDone = dn;stall = now;}
            else if (now - stall > 1500) {IOLog("MEIZU AUDIO DEV: the DSP stopped consuming (sent %u done %u), stream down\n", gAuSent, dn);auEnd();gAuUp = 0;stall = 0;retry = auNowMs() + 3000;}
        }
    }
}
// ---- M2461 LPASS VA DMIC capture (/dev/hakios-mic): 48 kHz 16-bit mono PCM via AudioReach CODEC_DMA_SOURCE -> PCM_CNV -> PCM_ENC -> RD_SH_MEM_EP ----
namespace {
constexpr uint32_t kMicSgDev = 0x4207u, kMicSgStr = 0x4203u;
constexpr uint32_t kMicIidDma = 0x6270u, kMicIidCnv = 0x6222u, kMicIidEnc = 0x6223u, kMicIidShm = 0x6224u;
constexpr uint32_t kMicShmBase = 0x10000u, kMicSlotStride = 2048u, kMicPeriodBytes = 1920u, kMicSlots = 8u;
IOSimpleLock *gMicLock;
uint8_t gMicRing[65536];
volatile uint32_t gMicW, gMicR, gMicOpen, gMicRunning, gMicQueued;
uint32_t gMicNextSlot;
int micOpenGraph(void) {
    // Device subgraph: CODEC_DMA_SOURCE (0x07001024)
    {Pkt p;begin(p, 1, 1, 0x01001000, true);
     param(p, 1, 0x08001001, 48);put(p, 1);put(p, kMicSgDev);put(p, 3);
     put(p, 0x0800100E);put(p, 4);put(p, 2);put(p, 0x0800100F);put(p, 4);put(p, 1);put(p, 0x08001010);put(p, 4);put(p, 2);pad8(p);
     param(p, 1, 0x08001000, 32);put(p, 1);put(p, kMicSgDev);put(p, 1);put(p, 0x08001011);put(p, 8);put(p, 1);put(p, 0x0B001001);pad8(p);
     param(p, 1, 0x08001002, 24);put(p, 1);put(p, kMicSgDev);put(p, kMicSgDev);put(p, 1);put(p, 0x07001024);put(p, kMicIidDma);pad8(p);
     param(p, 1, 0x08001003, 32);put(p, 1);put(p, kMicIidDma);put(p, 1);put(p, 0x08001015);put(p, 8);put(p, 0);put(p, 1);pad8(p);
     param(p, 1, 0x08001004, 8);put(p, 0);pad8(p);
     finish(p, true);
     const int st = send(p, 0x01001000, 0, 3000, "MIC GRAPH_OPEN dev");
     if (st != 0) return st;}
    // Device SET_CFG: 48 kHz 16-bit mono, frame size factor 1, CODEC_DMA (LPAIF_RXTX=1, CODEC_TX3=4, chmask=1), power mode 0
    {Pkt p;begin(p, 1, 1, 0x01001006, true);
     param(p, kMicIidDma, 0x08001017, 16);put(p, 48000);put16(p, 16, 1);put(p, 1);pad8(p);
     param(p, kMicIidDma, 0x08001018, 8);put(p, 1);pad8(p);
     param(p, kMicIidDma, 0x08001063, 16);put(p, 1);put(p, 4);put(p, 1);pad8(p);
     param(p, kMicIidDma, 0x08001176, 8);put(p, 0);pad8(p);
     finish(p, true);
     const int st = send(p, 0x01001006, 0, 3000, "MIC SET_CFG dev");
     if (st != 0) return st;}
    // Stream subgraph: PCM_CNV (0x07001003) -> PCM_ENC (0x07001004) -> RD_SH_MEM_EP (0x07001001)
    {Pkt p;begin(p, 1, 1, 0x01001000, true);
     param(p, 1, 0x08001001, 48);put(p, 1);put(p, kMicSgStr);put(p, 3);
     put(p, 0x0800100E);put(p, 4);put(p, 2);put(p, 0x0800100F);put(p, 4);put(p, 1);put(p, 0x08001010);put(p, 4);put(p, 2);pad8(p);
     param(p, 1, 0x08001000, 32);put(p, 1);put(p, kMicSgStr);put(p, 1);put(p, 0x08001011);put(p, 8);put(p, 1);put(p, 0x0B001001);pad8(p);
     param(p, 1, 0x08001002, 40);put(p, 1);put(p, kMicSgStr);put(p, kMicSgStr);put(p, 3);
     put(p, 0x07001003);put(p, kMicIidCnv);put(p, 0x07001004);put(p, kMicIidEnc);put(p, 0x07001001);put(p, kMicIidShm);pad8(p);
     param(p, 1, 0x08001003, 80);put(p, 3);
     put(p, kMicIidCnv);put(p, 1);put(p, 0x08001015);put(p, 8);put(p, 1);put(p, 1);
     put(p, kMicIidEnc);put(p, 1);put(p, 0x08001015);put(p, 8);put(p, 1);put(p, 1);
     put(p, kMicIidShm);put(p, 1);put(p, 0x08001015);put(p, 8);put(p, 1);put(p, 0);pad8(p);
     param(p, 1, 0x08001004, 56);put(p, 3);
     put(p, kMicIidDma);put(p, 1);put(p, kMicIidCnv);put(p, 2);
     put(p, kMicIidCnv);put(p, 1);put(p, kMicIidEnc);put(p, 2);
     put(p, kMicIidEnc);put(p, 1);put(p, kMicIidShm);put(p, 2);pad8(p);
     finish(p, true);
     const int st = send(p, 0x01001000, 0, 3000, "MIC GRAPH_OPEN stream");
     if (st != 0) return st;}
    // Stream SET_CFG: PCM_OUTPUT_FORMAT_CFG (0x08001008) on CNV & ENC: 16-bit mono interleaved
    {Pkt p;begin(p, 1, 1, 0x01001006, true);
     for (unsigned k = 0; k < 2; k++) {
         param(p, k ? kMicIidEnc : kMicIidCnv, 0x08001008, 32);
         put(p, 1);put(p, 0x09001000);put(p, 20);
         put16(p, 16, 1);put16(p, 16, 15);put16(p, 1, 1);put16(p, 0, 1);put(p, 1);pad8(p);
     }
     finish(p, true);
     return send(p, 0x01001006, 0, 3000, "MIC SET_CFG stream");}
}
int micQueueRead(unsigned slot) {
    Pkt p;begin(p, 1, kMicIidShm, 0x0400100B, false); // DATA_CMD_RD_SH_MEM_EP_DATA_BUFFER_V2
    const uint64_t addr = gShmDsp + kMicShmBase + (uint64_t)slot * kMicSlotStride;
    put(p, (uint32_t)addr);put(p, (uint32_t)(addr >> 32));put(p, gShmHandle);put(p, kMicPeriodBytes);
    put(p, 0);put(p, 0);put(p, 0);put(p, 0);
    finish(p, false);
    const uint32_t tok = 0x20000000u | slot;
    memcpy(p.b + 16, &tok, 4);
    return meizu21_adsp_send(gGprChannel, p.b, p.n);
}
void micStopGraph(void) {
    (void)apmQuiet(0x01001003, kMicSgStr);(void)apmQuiet(0x01001003, kMicSgDev);
    (void)apmQuiet(0x01001004, kMicSgStr);(void)apmQuiet(0x01001004, kMicSgDev);
    (void)meizu21_dmic_hw(0);
    gMicRunning = 0;gMicQueued = 0;
}
void micPump(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "meizu21-mic");
    while (!gBootDone) IOSleep(500);
    uint64_t retry = 0;
    for (;;) {
        IOSleep(10);
        const uint64_t now = auNowMs();
        if (!__atomic_load_n(&gMicOpen, __ATOMIC_ACQUIRE)) {
            if (gMicRunning) {micStopGraph();IOLog("MEIZU MIC: capture stopped\n");}
            continue;
        }
        if (!gMicRunning) {
            if (now < retry) continue;
            if (!gAuTook) {if (!shmFromSmmu()) {retry = now + 3000;continue;} (void)meizu21_au_clear_gfie();gAuTook = true;}
            if (!gShmHandle) {if (shmMap() < 0 || !gShmHandle) {retry = now + 3000;continue;}}
            (void)prmCore(1);(void)prmCore(2);
            (void)prmClock(0x307u, 19200000u); // VA_CORE_MCLK
            (void)prmClock(0x30cu, 19200000u); // TX_CORE_MCLK
            if (meizu21_dmic_hw(1) != 0 || micOpenGraph() != 0 ||
                apmQuiet(0x01001001, kMicSgDev) != 0 || apmQuiet(0x01001001, kMicSgStr) != 0 ||
                apmQuiet(0x01001002, kMicSgDev) != 0 || apmQuiet(0x01001002, kMicSgStr) != 0) {
                micStopGraph();retry = now + 3000;continue;
            }
            gMicNextSlot = 0;gMicQueued = 0;gMicRunning = 1;
            IOLog("MEIZU MIC: LPASS VA DMIC capture started (48 kHz 16-bit mono)\n");
        }
        while (gMicRunning && __atomic_load_n(&gMicQueued, __ATOMIC_ACQUIRE) < 4u) {
            const unsigned slot = gMicNextSlot++ % kMicSlots;
            if (micQueueRead(slot) == 0) __atomic_fetch_add(&gMicQueued, 1u, __ATOMIC_ACQ_REL);
            else break;
        }
    }
}
static void micOnReadDone(uint32_t tok, uint32_t status, uint32_t dataBytes) {
    if ((tok & 0xFFFF0000u) != 0x20000000u) return;
    if (__atomic_load_n(&gMicQueued, __ATOMIC_ACQUIRE) > 0) __atomic_fetch_sub(&gMicQueued, 1u, __ATOMIC_ACQ_REL);
    const unsigned slot = tok & 0xFFFFu;
    if (status != 0 || slot >= kMicSlots || !gShmVa || !gMicLock || !dataBytes) return;
    const uint32_t n = dataBytes > kMicPeriodBytes ? kMicPeriodBytes : dataBytes;
    const uint8_t *src = gShmVa + kMicShmBase + (size_t)slot * kMicSlotStride;
    __asm__ volatile("dmb oshld" ::: "memory");
    IOSimpleLockLock(gMicLock);
    if (n > sizeof gMicRing - (gMicW - gMicR)) gMicR = gMicW + n - (uint32_t)sizeof gMicRing;
    uint32_t pos = gMicW % sizeof gMicRing, c = sizeof gMicRing - pos;
    if (c > n) c = n;
    memcpy(gMicRing + pos, src, c);
    if (c < n) memcpy(gMicRing, src + c, n - c);
    gMicW += n;
    IOSimpleLockUnlock(gMicLock);
}
} // namespace
static int micOpen(dev_t, int, int, struct proc *) {
    if (gMicLock) {IOSimpleLockLock(gMicLock);gMicR = gMicW;IOSimpleLockUnlock(gMicLock);}
    __atomic_fetch_add(&gMicOpen, 1u, __ATOMIC_ACQ_REL);
    return 0;
}
static int micClose(dev_t, int, int, struct proc *) {
    if (__atomic_load_n(&gMicOpen, __ATOMIC_ACQUIRE) > 0) __atomic_fetch_sub(&gMicOpen, 1u, __ATOMIC_ACQ_REL);
    return 0;
}
static int micRead(dev_t, struct uio *u, int) {
    const user_ssize_t want = uio_resid(u);
    if (want <= 0 || !gMicLock) return 0;
    uint8_t tmp[4096];
    uint32_t req = (uint32_t)(want > (user_ssize_t)sizeof tmp ? (user_ssize_t)sizeof tmp : want);
    IOSimpleLockLock(gMicLock);
    uint32_t avail = gMicW - gMicR;
    if (!avail) {IOSimpleLockUnlock(gMicLock);return EAGAIN;}
    uint32_t take = req < avail ? req : avail;
    take &= ~1u; // whole 16-bit mono frames
    uint32_t pos = gMicR % sizeof gMicRing, c = sizeof gMicRing - pos;
    if (c > take) c = take;
    memcpy(tmp, gMicRing + pos, c);
    if (c < take) memcpy(tmp + c, gMicRing, take - c);
    gMicR += take;
    IOSimpleLockUnlock(gMicLock);
    return take ? uiomove((const char *)tmp, (int)take, u) : 0;
}
static int micWrite(dev_t, struct uio *, int) {return ENODEV;}
static int micIoctl(dev_t, u_long, caddr_t, int, struct proc *) {return ENOTTY;}
static const struct cdevsw micCdevsw = {.d_open = micOpen, .d_close = micClose, .d_read = micRead, .d_write = micWrite, .d_ioctl = micIoctl,
 .d_stop = auStop, .d_reset = auReset, .d_select = auSelect, .d_mmap = eno_mmap, .d_strategy = eno_strat, .d_reserved_1 = eno_getc, .d_reserved_2 = eno_putc};
// D308: the experiments of D301-D307 stay in the source but are off. D307 (an out-of-band buffer the DSP was pointed at) froze the phone: the DSP reads memory through the
// apps SMMU, which has no mapping for the audio streams (SID 0x1001/0x1061); that needs an SMMU takeover first.
extern "C" {volatile int meizu21_gpr_experiment=1;}   // D328: in band only, source + I2S sink graph
extern "C" void meizu21_gpr_start(void) {
 if(!meizu21_gpr_experiment)return;
    static const Meizu21AdspClient client = {gprState, gprReceive};
    gGprChannel = meizu21_adsp_channel("adsp_apps", 512, 20, 0, &client, nullptr);
    if (!gGprChannel) {IOLog("MEIZU GPR: no channel slot\n");return;}
    thread_t t;if (kernel_thread_start(gprThread, nullptr, &t) == KERN_SUCCESS) thread_deallocate(t);
    gAuLock = IOLockAlloc();
    const int major = cdevsw_add(-1, &auCdevsw);
    if (major >= 0) devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "meizu-audio-0");
    IOLog("MEIZU AUDIO DEV: /dev/meizu-audio-0 major %d\n", major);
    int micEn = 1;PE_parse_boot_argn("meizu21_mic", &micEn, sizeof(micEn));
    if (micEn) {
        gMicLock = IOSimpleLockAlloc();
        const int mm = cdevsw_add(-1, &micCdevsw);
        if (mm >= 0) devfs_make_node(makedev(mm, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "hakios-mic");
        IOLog("MEIZU MIC DEV: /dev/hakios-mic major %d\n", mm);
        thread_t mt;if (kernel_thread_start(micPump, nullptr, &mt) == KERN_SUCCESS) thread_deallocate(mt);
    }
    thread_t t2;if (gAuLock && kernel_thread_start(auPump, nullptr, &t2) == KERN_SUCCESS) thread_deallocate(t2);
}
