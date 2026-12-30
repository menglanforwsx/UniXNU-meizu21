// SPDX-License-Identifier: BSD-2-Clause-Patent
// Speaker amplifiers (2 x Cirrus CS35L4x, DEVID 0x35a42; device tree: i2c@888000 = QUP SE10, SDA GPIO8, SCL GPIO9, addresses 0x40 RCV and 0x41 SPK, reset GPIO164
// of the SPK amplifier) over bit-banged I2C like the haptic chip (D302 showed both answer after a reset pulse), and the secondary MI2S pins that carry
// the audio to them (device tree fm_i2s1_pinctrl: GPIO121 SCK, GPIO122 SD0, GPIO123 WS, GPIO124 SD1, TLMM function 1 on each).
// Called from the GPR worker (Meizu21Gpr.inc). Registers and the clock setup follow Meizu 21 kernel cs35l43.c/.h.
#include "Meizu21Cs35l43Policy.h"
static struct {uintptr_t pin[3];OSSharedPtr<IOMemoryMap> map[3];uint32_t orig[3],origIo[3],run[3];bool mapped,resetDone;} ap;
static struct {uintptr_t pin[4];OSSharedPtr<IOMemoryMap> map[4];uint32_t orig[4];bool mapped;} mi;
static int apWaitChannel;
static const unsigned apGpio[3]={8,9,164};
static const unsigned miGpio[4]={121,122,123,124};
enum {AP_SDA=0,AP_SCL=1,AP_RST=2};
static uint32_t apRd(uintptr_t b,unsigned o){uint32_t v=*(volatile uint32_t*)(b+o);__asm__ volatile("dmb oshld":::"memory");return v;}
static void apWr(uintptr_t b,unsigned o,uint32_t v){*(volatile uint32_t*)(b+o)=v;__asm__ volatile("dsb osh":::"memory");}
static void apWait(unsigned ms){uint64_t d;clock_interval_to_deadline(ms,NSEC_PER_MSEC,&d);(void)assert_wait_deadline(&apWaitChannel,THREAD_UNINT,d);thread_block(THREAD_CONTINUE_NULL);}
static void apLow(unsigned i){apWr(ap.pin[i],4,apRd(ap.pin[i],4)&~2u);apWr(ap.pin[i],0,ap.run[i]|(1u<<9));}
static void apRelease(unsigned i){apWr(ap.pin[i],0,ap.run[i]&~(1u<<9));}
static unsigned apSample(unsigned i){return apRd(ap.pin[i],4)&1;}
static inline void apDelay(void){IODelay(5);}
static void apSclHigh(void){apRelease(AP_SCL);for(unsigned n=0;n<100 && !apSample(AP_SCL);n++)IODelay(1);}
static void apStart(void){apRelease(AP_SDA);apSclHigh();apDelay();apLow(AP_SDA);apDelay();apLow(AP_SCL);apDelay();}
static void apStop(void){apLow(AP_SDA);apDelay();apSclHigh();apDelay();apRelease(AP_SDA);apDelay();}
static bool apByte(uint8_t b){
  for(unsigned i=0;i<8;i++){if(b&0x80)apRelease(AP_SDA);else apLow(AP_SDA);b=(uint8_t)(b<<1);apDelay();apSclHigh();apDelay();apLow(AP_SCL);}
  apRelease(AP_SDA);apDelay();apSclHigh();apDelay();bool ack=!apSample(AP_SDA);apLow(AP_SCL);apDelay();return ack;
}
static uint8_t apRecv(bool ack){
  uint8_t v=0;apRelease(AP_SDA);
  for(unsigned i=0;i<8;i++){apDelay();apSclHigh();apDelay();v=(uint8_t)((v<<1)|apSample(AP_SDA));apLow(AP_SCL);}
  if(ack)apLow(AP_SDA);else apRelease(AP_SDA);
  apDelay();apSclHigh();apDelay();apLow(AP_SCL);apRelease(AP_SDA);return v;
}
// 32-bit register address and 32-bit big-endian data, as the CS35L4x family does it over I2C.
static int apRead32(uint8_t a,uint32_t reg,uint32_t *out){
  apStart();
  if(!apByte((uint8_t)(a<<1))){apStop();return -1;}
  for(int s=24;s>=0;s-=8)if(!apByte((uint8_t)(reg>>s))){apStop();return -2;}
  apStart();
  if(!apByte((uint8_t)((a<<1)|1))){apStop();return -3;}
  uint32_t v=0;for(unsigned i=0;i<4;i++)v=(v<<8)|apRecv(i<3);
  apStop();*out=v;return 0;
}
static int apWrite32(uint8_t a,uint32_t reg,uint32_t val){
  apStart();
  if(!apByte((uint8_t)(a<<1))){apStop();return -1;}
  for(int s=24;s>=0;s-=8)if(!apByte((uint8_t)(reg>>s))){apStop();return -2;}
  for(int s=24;s>=0;s-=8)if(!apByte((uint8_t)(val>>s))){apStop();return -3;}
  apStop();return 0;
}
static int apUpdate(uint8_t a,uint32_t reg,uint32_t mask,uint32_t val){
  uint32_t v=0;int e=apRead32(a,reg,&v);if(e)return e;
  return apWrite32(a,reg,(v&~mask)|(val&mask));
}
static bool apMapPins(void){
  if(ap.mapped)return true;
  for(unsigned i=0;i<3;i++){
    ap.pin[i]=mapPhys(0xf100000+apGpio[i]*0x1000,0x1000,ap.map[i]);
    if(!ap.pin[i])return false;
    ap.orig[i]=apRd(ap.pin[i],0);ap.origIo[i]=apRd(ap.pin[i],4);
  }
  ap.run[AP_SDA]=(ap.orig[AP_SDA]&~0x3ffu)|(2u<<6)|3u;
  ap.run[AP_SCL]=(ap.orig[AP_SCL]&~0x3ffu)|(2u<<6)|3u;
  ap.run[AP_RST]=(ap.orig[AP_RST]&~0x3ffu)|(2u<<6)|(1u<<9);
  ap.mapped=true;return true;
}
// out[0] PLL_CLK_CTRL, out[1] IRQ1_STATUS3 (bit 1 = PLL locked), out[2] IRQ1_STATUS4 (bit 1 = OTP boot done), out[3] DEVID; BCLK frequency code from the Linux table
// (3072000 Hz = 0x21). Returns 0, or a negative I2C error. The amplifier's PLL runs from its SCLK pin, so this shows whether the LPASS drives a bit clock.
extern "C" uint32_t meizu21_amp_pup;   // IRQ1_STATUS1 after the probe (bit 24 = power-up done)
uint32_t meizu21_amp_pup;
extern "C" int meizu21_amp_pll_probe(unsigned addr,unsigned code,uint32_t out[4]){
  out[0]=out[1]=out[2]=out[3]=0;
  if(!apMapPins())return -100;
  apRelease(AP_SDA);apRelease(AP_SCL);
  if(!ap.resetDone){
    apWr(ap.pin[AP_RST],4,apRd(ap.pin[AP_RST],4)&~2u);apWr(ap.pin[AP_RST],0,ap.run[AP_RST]);apWait(5);
    apWr(ap.pin[AP_RST],4,apRd(ap.pin[AP_RST],4)|2u);apWait(10);ap.resetDone=true;
  }
  int e=apRead32((uint8_t)addr,0,&out[3]);
  for(unsigned n=0;!e && n<50;n++){e=apRead32((uint8_t)addr,0x10014,&out[2]);if(e||(out[2]&2))break;apWait(2);}
  if(!e)e=apUpdate((uint8_t)addr,0x2C04,0x800,1u<<11);                   // PLL_OPENLOOP on while reconfiguring
  if(!e)e=apUpdate((uint8_t)addr,0x2C04,0x7E0,code<<5);                  // reference clock frequency
  if(!e)e=apUpdate((uint8_t)addr,0x2C04,0x10,0);                         // PLL_CLK_EN off
  if(!e)e=apUpdate((uint8_t)addr,0x2C04,0x7,0);                          // source SCLK
  if(!e)e=apUpdate((uint8_t)addr,0x2C04,0x800,0);                        // closed loop
  if(!e)e=apUpdate((uint8_t)addr,0x2C04,0x10,1u<<4);                     // PLL_CLK_EN on
  if(!e)e=apWrite32((uint8_t)addr,0xE010,0x01000000);                   // clear a stale power-up-done flag
  if(!e)e=apUpdate((uint8_t)addr,0x2014,1,1);                            // D342: GLOBAL_EN (boost and amplifier stay off: PWR_CTRL2 = 0)
  if(!e){apWait(25);e=apRead32((uint8_t)addr,0x2C04,&out[0]);}
  if(!e)e=apRead32((uint8_t)addr,0x10018,&out[1]);
  meizu21_amp_pup=0;if(!e)(void)apRead32((uint8_t)addr,0x10010,&meizu21_amp_pup);
  (void)apUpdate((uint8_t)addr,0x2014,1,0);                              // back to standby
  apWait(5);
  for(unsigned i=0;i<2;i++){apWr(ap.pin[i],4,ap.origIo[i]);apWr(ap.pin[i],0,ap.orig[i]);}   // the reset line stays driven high: the amplifier stays out of reset
  return e;
}
// D430: the amplifiers are CS35L43 (stock device tree cs35l43@40/@41). Until D429 they got the cs35l41's errata patch and OTP trim
// unpack, which put another part's trims over this one's analog settings. The stock module (cs35l43_dlkm.ko) unpacks no OTP; its errata
// patch is these two registers.
static int apInit(uint8_t a,unsigned *nwr){
  int e=apWrite32(a,0x7404,0x11330000);if(!e)e=apWrite32(a,0x3850,0x50000802);
  /* Match stock cs35l43_probe / cs35l43_set_pdata: DC input watchdog + SDOUT Hi-Z. */
  if(!e)e=apUpdate(a,MEIZU21_CS35L43_REG_ALIVE_DCIN_WD,0x7Fu,0x03u);
  if(!e)e=apUpdate(a,MEIZU21_CS35L43_REG_ASP_CONTROL3,0x03u,0x03u);
  if(nwr)*nwr=4;
  return e;
}
static int apConfig(uint8_t a);
static int apPllOn(uint8_t a,unsigned code);
static void apKey(uint8_t a,uint32_t v2084);
static int apInit(uint8_t a,unsigned *nwr);
extern "C" int meizu21_amp_bits;
int meizu21_amp_bits=16;
static int apConfig(uint8_t a){
  const bool w32=(meizu21_amp_bits==32);
  const uint32_t slotBits=w32?32u:16u,wl=w32?24u:16u;
  int e=apUpdate(a,0x2C0C,0x1F,3);                                        // GLOBAL_FS 48 kHz
  if(!e)e=apWrite32(a,0x2D10,w32?0x0003C024:0x00073047);                  // TST_FS_MON0: stock cs35l43_fs_mon (3.072 MHz 36/60, 1.536 MHz 71/115)
  if(!e)e=apWrite32(a,MEIZU21_CS35L43_REG_ASP_CONTROL2,meizu21Cs35l43AspControl2(slotBits)); // I2S consumer, symmetric RX/TX slot width
  if(!e)e=apUpdate(a,MEIZU21_CS35L43_REG_ASP_DATA_CTRL5,0x3F,wl);         // ASP_RX_WL (24 in 32-bit slot, 16 in 16-bit)
  if(!e)e=apUpdate(a,MEIZU21_CS35L43_REG_ASP_DATA_CTRL1,0x3F,wl);         // ASP_TX_WL
  if(!e)e=apWrite32(a,MEIZU21_CS35L43_REG_ASP_FRAME_CTRL5,MEIZU21_CS35L43_ASP_RX_SLOTS_STEREO); // ASPRX1=slot0 (L), ASPRX2=slot1 (R)
  return e;
}
static int apPllOn(uint8_t a,unsigned code){
  int e=apUpdate(a,0x2C04,0x800,1u<<11);
  if(!e)e=apUpdate(a,0x2C04,0x7E0,code<<5);
  if(!e)e=apUpdate(a,0x2C04,0x10,0);
  if(!e)e=apUpdate(a,0x2C04,0x7,0);
  if(!e)e=apUpdate(a,0x2C04,0x800,0);
  if(!e)e=apUpdate(a,0x2C04,0x10,1u<<4);
  return e;
}
static void apKey(uint8_t a,uint32_t v2084){
  (void)apWrite32(a,0x40,0x55);(void)apWrite32(a,0x40,0xAA);(void)apWrite32(a,0x2084,v2084);(void)apWrite32(a,0x40,0xCC);(void)apWrite32(a,0x40,0x33);
}
// ---- D351: the Android protection firmware on the amplifiers' HALO DSP (upstream cs_dsp.c + cs35l41_hda.c order) ----
#include "MeizuAmpFw.h"
static bool apInited[2];
extern "C" int meizu21_amp_dsp_ok;   // both amplifiers run the protection firmware (paused between streams)
int meizu21_amp_dsp_ok;
extern "C" int meizu21_amp_bypass;
int meizu21_amp_bypass;   // D429: serial "tune audio 64" plays past the protection firmware (65 back), to compare by ear
static uint32_t apLe32(const uint8_t *p){return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);}
static unsigned apLe16(const uint8_t *p){return (unsigned)p[0]|((unsigned)p[1]<<8);}
// a run of 32-bit registers in one transfer (the address auto-increments), bytes in the device's order as the files store them
static int apWriteBurst(uint8_t a,uint32_t reg,const uint8_t *p,uint32_t len){
  while(len){
    const uint32_t n=len>256?256:len;
    apStart();
    if(!apByte((uint8_t)(a<<1))){apStop();return -1;}
    for(int s=24;s>=0;s-=8)if(!apByte((uint8_t)(reg>>s))){apStop();return -2;}
    for(uint32_t i=0;i<n;i++)if(!apByte(p[i])){apStop();return -3;}
    apStop();reg+=n;p+=n;len-=n;
  }
  return 0;
}
// cs35l41_dsp1_regions + cs_dsp_halo_region_to_reg
static bool apR2R(unsigned t,uint32_t off,uint32_t *reg){
  switch(t){
  case 0x10:*reg=0x03800000+off*5;return true;               // PM packed
  case 0x11:*reg=(0x02000000+off*3)&~3u;return true;         // XM packed
  case 0x12:*reg=(0x02C00000+off*3)&~3u;return true;         // YM packed
  case 0x05:*reg=0x02800000+off*4;return true;               // XM unpacked
  case 0x06:*reg=0x03400000+off*4;return true;               // YM unpacked
  }
  return false;
}
struct ApAlg{uint32_t id,xm,ym;};
static ApAlg apAlgs[2][40];static unsigned apNAlg[2];
static int apLoadWmfw(uint8_t a,unsigned *nreg,unsigned *nbytes){
  const uint8_t *d=apFwWmfw;const uint32_t sz=sizeof apFwWmfw;
  if(sz<40||memcmp(d,"WMFW",4)||d[10]!=4)return -10;           // HALO core
  uint32_t pos=apLe32(d+4);
  while(pos+8<=sz){
    const uint32_t off=apLe32(d+pos)&0xffffff;const unsigned t=d[pos+3];const uint32_t ln=apLe32(d+pos+4);
    if(ln>sz-pos-8)return -11;
    uint32_t reg;
    if(apR2R(t,off,&reg)){const int e=apWriteBurst(a,reg,d+pos+8,ln);if(e)return e;(*nreg)++;*nbytes+=ln;}
    pos+=8+ln;
  }
  return 0;
}
// cs_dsp_halo_setup_algs: the firmware's id header and algorithm list, read back through the unpacked XM view (also proves the load)
static int apReadAlgs(uint8_t a,unsigned k){
  uint32_t w[10];
  for(unsigned i=0;i<10;i++){if(apRead32(a,0x02800000+4*i,&w[i]))return -20;w[i]&=0xffffff;}
  const uint32_t n=w[9];
  if(n==0||n>38)return -21;
  apAlgs[k][0]={w[3],w[5],w[7]};
  for(uint32_t i=0;i<n;i++){
    uint32_t v[6];
    for(unsigned j=0;j<6;j++){if(apRead32(a,0x02800000+4*(10+6*i+j),&v[j]))return -22;v[j]&=0xffffff;}
    apAlgs[k][i+1]={v[0],v[2],v[4]};
  }
  uint32_t term=0;if(apRead32(a,0x02800000+4*(10+6*n),&term))return -23;
  if((term&0xffffff)!=0xbedead)return -24;
  apNAlg[k]=n+1;
  return 0;
}
// cs_dsp_load_coeff
static int apLoadBin(uint8_t a,unsigned k,const uint8_t *c,uint32_t sz,unsigned *nb,unsigned *miss){
  if(sz<16||memcmp(c,"WMDR",4))return -30;
  uint32_t p=apLe32(c+4);
  while(p+20<=sz){
    const unsigned off=apLe16(c+p),ty=apLe16(c+p+2);const uint32_t id=apLe32(c+p+4),ln=apLe32(c+p+16);
    if(ln>sz-p-20)return -31;
    bool have=false;uint32_t reg=0;
    if(ty==0xf000 && off!=0){reg=off;have=true;}                      // absolute register
    else if(ty==0x05||ty==0x06||ty==0x11||ty==0x12){
      for(unsigned i=0;i<apNAlg[k];i++)if(apAlgs[k][i].id==id){
        const uint32_t base=(ty==0x05||ty==0x11)?apAlgs[k][i].xm:apAlgs[k][i].ym;
        have=apR2R(ty,base,&reg);reg+=off;break;
      }
      if(!have)(*miss)++;
    }
    if(have){const int e=apWriteBurst(a,reg,c+p+20,ln);if(e)return e;(*nb)++;}
    p+=(ln+20+3)&~3u;
  }
  return 0;
}
static uint32_t apMbBase=0x13000;static bool apMbOps;   // D359: mailbox register base and protocol found by apMailDiscover
static int apMboxT(uint8_t a,uint32_t cmd,uint32_t want,uint32_t *sts,unsigned tries){   // cs35l41_set_cspl_mbox_cmd
  int e=apWrite32(a,(apMbBase+0x20),cmd);
  for(unsigned i=0;!e && i<tries;i++){apWait(2);e=apRead32(a,(apMbBase+0x04),sts);if(!e)*sts&=0xffffff;if(!e && *sts==want)return 0;}
  return e?e:-40;
}
static int apMbox(uint8_t a,uint32_t cmd,uint32_t want,uint32_t *sts){return apMboxT(a,cmd,want,sts,20);}
// D354: this firmware (FIRMWARE_PLAYBACK / AUDIO_SYSTEM / PM / MAILBOX queue, from its own control table) takes opcode commands in VIRT1_MBOX_1
// and clears the register when it has them (cs35l56_mbox_send); the CS35L41 commands 1/2/3 of D351-D353 are not opcodes and were never taken.
static int apOp(uint8_t a,uint32_t op,unsigned tries){
  int e=apWrite32(a,(apMbBase+0x20),op);uint32_t v=op;
  for(unsigned i=0;!e && i<tries;i++){apWait(1);e=apRead32(a,(apMbBase+0x20),&v);if(!e && v==0)return 0;}
  return e?e:-50;
}
// firmware controls (wmfw control table, XM unpacked view: 0x02800000 + (algorithm XM base + offset) * 4)
static uint32_t apCtl(uint8_t a,unsigned k,uint32_t alg,uint32_t off){
  for(unsigned i=0;i<apNAlg[k];i++)if(apAlgs[k][i].id==alg){uint32_t v=0xdeadbeef;(void)apRead32(a,0x02800000+(apAlgs[k][i].xm+off)*4,&v);return v;}
  return 0xffffffff;
}
static void apFwLook(uint8_t a,const char *when){
  const unsigned k=a&1;
  const uint32_t hs=apCtl(a,k,0x1820d6,0),hb=apCtl(a,k,0x1820d6,1),en=apCtl(a,k,0x5f212,0),ck=apCtl(a,k,0x5f212,0xa),as=apCtl(a,k,0x5f212,0xb),
                 lc=apCtl(a,k,0x5f212,0xc),er=apCtl(a,k,0x5f212,0x10),pm=apCtl(a,k,0x5f206,8),wt=apCtl(a,k,0x5f203,2),rd=apCtl(a,k,0x5f203,3);
  uint32_t ccm=0,sc1=0,sc2=0,sc3=0,sc4=0;(void)apRead32(a,0x02BC1000,&ccm);(void)apRead32(a,0x02B805C0,&sc1);(void)apRead32(a,0x02B805C8,&sc2);(void)apRead32(a,0x02B805D0,&sc3);(void)apRead32(a,0x02B805D8,&sc4);
  apWait(20);const uint32_t hb2=apCtl(a,k,0x1820d6,1);
  uint32_t m1=0,m2=0,pll=0,dck=0,lk=0,pw1=0;(void)apRead32(a,(apMbBase+0x20),&m1);(void)apRead32(a,(apMbBase+0x04),&m2);
  (void)apRead32(a,0x2C04,&pll);(void)apRead32(a,0x2C08,&dck);(void)apRead32(a,0x10018,&lk);(void)apRead32(a,0x2014,&pw1);
  uint32_t w290c=0,w2900=0;(void)apRead32(a,0x290c,&w290c);(void)apRead32(a,0x2900,&w2900);
  IOLog("MEIZU AMP FW %02x %s [0x290c %x 0x2900 %x]: HALO_STATE %x heartbeat %x | audio en %x clock-ok %x state %x last-cmd %x error %x | PM %x | queue wt %x rd %x | mbox %x %x | pll %x dspclk %x irq3 %x pwr1 %x | core %x scratch %x %x %x %x hb+20ms %x\n",
        a,when,w290c,w2900,hs,hb,en,ck,as,lc,er,pm,wt,rd,m1,m2,pll,dck,lk,pw1,ccm,sc1,sc2,sc3,sc4,hb2);
}
// D359: which mailbox does this firmware read, and with which protocol? Bases: 0x13000 (CS35L41) and 0x11000 (CS35L45/56). For each: the 8 words there, a CSPL command (REINIT = 3)
// whose answer is a change of MBOX_2, then a PING (0x0A000000, harmless) whose answer is the command register clearing. The first that is taken sets the base and protocol.
static void apMailDiscover(uint8_t a){
  static const uint32_t bases[2]={0x13000,0x11000};
  for(unsigned b=0;b<2;b++){
    const uint32_t B=bases[b];uint32_t w[8]={0xdead,0xdead,0xdead,0xdead,0xdead,0xdead,0xdead,0xdead};
    for(unsigned i=0;i<8;i++)(void)apRead32(a,B+4*i,&w[i]);
    IOLog("MEIZU AMP MBOX %02x base %x words: %x %x %x %x %x %x %x %x\n",a,B,w[0],w[1],w[2],w[3],w[4],w[5],w[6],w[7]);
    uint32_t s0=0,v=0,s1=0;(void)apRead32(a,B+4,&s0);
    (void)apWrite32(a,B+0x20,3);bool taken41=false;
    for(unsigned i=0;i<30;i++){apWait(1);(void)apRead32(a,B+4,&s1);(void)apRead32(a,B+0x20,&v);if(s1!=s0||v==0){taken41=true;break;}}
    IOLog("MEIZU AMP MBOX %02x base %x REINIT(3): command reg %x, status %x -> %x : %s\n",a,B,v,s0,s1,taken41?"TAKEN":"ignored");
    (void)apWrite32(a,B+0x20,0);
    (void)apWrite32(a,B+0x20,0x0A000000);bool taken56=false;
    for(unsigned i=0;i<30;i++){apWait(1);(void)apRead32(a,B+0x20,&v);if(v==0){taken56=true;break;}}
    IOLog("MEIZU AMP MBOX %02x base %x PING: command reg %x : %s\n",a,B,v,taken56?"TAKEN":"ignored");
    if(taken41||taken56)IOLog("MEIZU AMP MBOX %02x: base %x answers (%s)\n",a,B,taken56?"opcode":"CSPL");
  }
}
static void apCtlW(uint8_t a,unsigned k,uint32_t alg,uint32_t off,uint32_t val){
  for(unsigned i=0;i<apNAlg[k];i++)if(apAlgs[k][i].id==alg){(void)apWrite32(a,0x02800000+(apAlgs[k][i].xm+off)*4,val);return;}
}
// the firmware's host queue: look at it, optionally acknowledge everything in it (QUEUE_RD = QUEUE_WT)
static void apQueue(uint8_t a,const char *when,bool ack){
  const unsigned k=a&1;
  const uint32_t base=apCtl(a,k,0x5f203,0),len=apCtl(a,k,0x5f203,1),wt=apCtl(a,k,0x5f203,2),rd=apCtl(a,k,0x5f203,3),st=apCtl(a,k,0x5f203,4);
  uint32_t w[8]={0,0,0,0,0,0,0,0};
  if(base!=0xffffffff && base<0x10000)for(unsigned i=0;i<8;i++)(void)apRead32(a,0x02800000+(base+i)*4,&w[i]);
  IOLog("MEIZU AMP QUEUE %02x %s: base %x len %x wt %x rd %x status %x | words at base %x %x %x %x %x %x %x %x\n",a,when,base,len,wt,rd,st,w[0],w[1],w[2],w[3],w[4],w[5],w[6],w[7]);
  if(ack && wt!=0xffffffff && wt!=rd){
    apCtlW(a,k,0x5f203,3,wt);
    apWait(30);
    IOLog("MEIZU AMP QUEUE %02x acknowledged: wt %x rd %x status %x\n",a,apCtl(a,k,0x5f203,2),apCtl(a,k,0x5f203,3),apCtl(a,k,0x5f203,4));
  }
}
static void apAspLook(uint8_t a,const char *when){
  uint32_t r[13]={0};static const uint32_t reg[13]={0x4800,0x4804,0x4808,0x480C,0x4820,0x4830,0x4840,0x4C00,0x4C40,0x2C04,0x2C08,0x2C0C,0x2D10};
  for(unsigned i=0;i<13;i++)(void)apRead32(a,reg[i],&r[i]);
  const unsigned k=a&1;
  IOLog("MEIZU AMP ASP %02x %s: enables %x rate %x format %x hiz %x rxslot %x txwl %x rxwl %x dacsrc %x dsprx1 %x pll %x dspclk %x globalclk %x fsmon %x | firmware sampling-rate %x clock-ok %x\n",
        a,when,r[0],r[1],r[2],r[3],r[4],r[5],r[6],r[7],r[8],r[9],r[10],r[11],r[12],apCtl(a,k,0x5f212,3),apCtl(a,k,0x5f212,0xa));
}
static int apOpB(uint8_t a,uint32_t B,uint32_t op,unsigned tries);
static uint32_t apCtl(uint8_t a,unsigned k,uint32_t alg,uint32_t off);
// Android cs35l43_resume_runtime: WAKEUP until 0x290c & 0x3f0
static void apWakeup(uint8_t a,const char *when){
  uint32_t v=0;unsigned n=0;
  for(;n<5;n++){(void)apWrite32(a,0x13020,0x02000002);apWait(2);v=0;(void)apRead32(a,0x290c,&v);if(v&0x3f0)break;}
  uint32_t m1=0,m2=0;(void)apRead32(a,0x13020,&m1);(void)apRead32(a,0x13004,&m2);
  IOLog("MEIZU AMP WAKEUP %02x %s: %u tries, 0x290c %x, PM_CUR_STATE %x, mbox cmd %x status %x\n",a,when,n+1,v,apCtl(a,a&1,0x5f206,8),m1,m2);
}
static bool apFwLoaded;      // D353: firmware loaded and booted (status RUNNING, PAUSED or READY_FOR_REINIT); the handshake happens at stream start
static uint32_t apFwState[2];
static int apFwOne(uint8_t a,unsigned k,const uint8_t *bin,uint32_t binsz,const uint8_t *delta,uint32_t dsz){
  uint64_t t0=mach_absolute_time();
  if(!apInited[k]){apInited[k]=true;unsigned nw=0;(void)apInit(a,&nw);}
  int e=apUpdate(a,0x2014,1,0);                                          // not active while loading
  if(!e)e=apUpdate(a,0x2C04,0x10000,0x10000);                            // D363: PLL_FORCE_EN, as Android's preload event does before it loads the firmware
  if(!e)e=apUpdate(a,0x02BC1000,1,0);                                    // core off (cs_dsp_halo_stop_core)
  if(!e)e=apWrite32(a,0x02B80010,1);                                     // core soft reset
  if(!e)e=apWrite32(a,0x2C08,3);                                         // DSP_CLK_CTRL: DSP clock on
  unsigned nr=0,nby=0,nb=0,nb2=0,miss=0;
  if(!e)e=apLoadWmfw(a,&nr,&nby);
  if(!e)e=apReadAlgs(a,k);
  if(!e)e=apLoadBin(a,k,bin,binsz,&nb,&miss);
  if(!e)e=apLoadBin(a,k,delta,dsz,&nb2,&miss);
  if(!e){                                                                // cs_dsp_halo_configure_mpu, lock_regions 0xFFFFFFFF
    e=apWrite32(a,0x02BC3140,0x5555);if(!e)e=apWrite32(a,0x02BC3140,0xAAAA);
    for(unsigned j=0;!e && j<4;j++){
      const uint32_t b=0x02BC3000+0x18*j;
      e=apWrite32(a,b+0x00,0xFFFFFFFF);if(!e)e=apWrite32(a,b+0x04,0xFFFFFFFF);if(!e)e=apWrite32(a,b+0x08,0xFFFFFFFF);
      if(!e)e=apWrite32(a,b+0x0C,0xFFFFFFFF);if(!e)e=apWrite32(a,b+0x14,0xFFFFFFFF);
    }
    if(!e)e=apWrite32(a,0x02BC3140,0);
  }
  if(!e)e=apWrite32(a,0x02BC1000,0x80);                             // D365: Android's cold start: core control 0x80 (reset and enable off)
  if(!e)e=apWrite32(a,0x2900,0);
  if(!e)e=apWrite32(a,0x02BC7000,0x00111000);                            // halo watchdog configuration
  if(!e)e=apWrite32(a,0x02BC7008,3);
  if(!e){apCtlW(a,k,0x1820d6,0,0);apCtlW(a,k,0x1820d6,1,0);apCtlW(a,k,0x5f212,0xb,0);   // HALO_STATE, HEARTBEAT, AUDIO_STATE
         IOLog("MEIZU AMP FW %02x before start: HALO_STATE %x heartbeat %x\n",a,apCtl(a,k,0x1820d6,0),apCtl(a,k,0x1820d6,1));}
  if(!e)e=apWrite32(a,0x2900,2);                                         // D363: Android writes 0x2900 = 2 right before it starts the core
  if(!e)e=apUpdate(a,0x02BC1000,0x201,0x201);                            // cs_dsp_halo_start_core: reset + enable, then out of reset
  if(!e)e=apUpdate(a,0x02BC1000,0x200,0);
  uint32_t sts=0xdead;int run=-9;
  {unsigned t=0;uint32_t hs=0;for(;!e && t<100;t++){apWait(3);hs=apCtl(a,k,0x1820d6,0);if(hs!=0 && hs!=0xffffffff && hs!=0xdeadbeef)break;}
   IOLog("MEIZU AMP FW %02x after start: HALO_STATE %x after %u ms (0 = the firmware code did not run)\n",a,hs,t*3);}
  for(unsigned i=0;!e && i<100;i++){apWait(3);if(apRead32(a,(apMbBase+0x04),&sts))continue;sts&=0xffffff;if(sts<=2){run=0;break;}}
  int ri=0;uint32_t rsts=0;
  int pz=0;uint32_t psts=0;
  if(!e && !run){
    apQueue(a,"after start",true);apWakeup(a,"after start");
    ri=apOpB(a,0x13000,MEIZU21_CS35L43_MBOX_PREVENT_HIB,50);
    /* Match stock cs35l43_dsp_audio_ev: apply speaker Re calibration (CAL_R_SEL) and ALLOW_ACT_BOOT before first play. */
    if(!ri){
      apCtlW(a,k,MEIZU21_CS35L43_ALG_PROTECT_LITE,MEIZU21_CS35L43_XM_CAL_R_SEL,MEIZU21_CS35L43_DEFAULT_CALR);
      apCtlW(a,k,MEIZU21_CS35L43_ALG_AUDIO_SYS_EXT,MEIZU21_CS35L43_XM_ALLOW_ACT_BOOT,1u);
      pz=apOpB(a,0x13000,MEIZU21_CS35L43_MBOX_AUDIO_PAUSE,50);
    }
  }
  if(!e){apFwLook(a,ri?"reinit failed":pz?"pause failed":"paused");}
  if(!e && !run && (ri||pz))apMailDiscover(a);
  if(!e && !run)apFwState[k]=1;
  uint64_t ns=0;absolutetime_to_nanoseconds(mach_absolute_time()-t0,&ns);
  IOLog("MEIZU AMP FW %02x: %d | wmfw %u regions %u bytes, %u algorithms (id %06x), tuning %u + music %u blocks, %u without algorithm | start status %x -> %d, reinit %d (status %x), pause %d (status %x) | %llu ms\n",
        a,e,nr,nby,apNAlg[k]?apNAlg[k]-1:0,apAlgs[k][0].id,nb,nb2,miss,sts,run,ri,rsts,pz,psts,(unsigned long long)(ns/1000000));
  return (!e && !run)?0:(e?e:-41);   // D357: loaded and running; the handshake is tried again at stream start
}
// at boot, once: RCV (0x40) and SPK (0x41) with their own tunings and the music delta (mixer_paths: "speaker" -> rcv_prot + spk_prot, Delta Select music)
extern "C" int meizu21_amp_fw_boot(void){
  if(!apMapPins())return -100;
  apRelease(AP_SDA);apRelease(AP_SCL);
  apWr(ap.pin[AP_RST],4,apRd(ap.pin[AP_RST],4)&~2u);apWr(ap.pin[AP_RST],0,ap.run[AP_RST]);apWait(5);
  apWr(ap.pin[AP_RST],4,apRd(ap.pin[AP_RST],4)|2u);apWait(10);ap.resetDone=true;apInited[0]=apInited[1]=false;
  for(unsigned addr=0x40;addr<=0x41;addr++){uint32_t v=0;for(unsigned i=0;i<100;i++){if(!apRead32((uint8_t)addr,0x1001C,&v) && (v&2))break;apWait(2);}
    uint32_t pc=0,dc=0;(void)apRead32((uint8_t)addr,0x2C04,&pc);(void)apRead32((uint8_t)addr,0x2C08,&dc);
    IOLog("MEIZU AMP FW %02x after reset: otp-boot-done flag %x, PLL_CLK_CTRL %x DSP_CLK_CTRL %x\n",addr,v,pc,dc);}
  const int r0=apFwOne(0x40,0,apFwRcvBin,sizeof apFwRcvBin,apFwRcvMusic,sizeof apFwRcvMusic);
  const int r1=apFwOne(0x41,1,apFwSpkBin,sizeof apFwSpkBin,apFwSpkMusic,sizeof apFwSpkMusic);
  for(unsigned i=0;i<2;i++){apWr(ap.pin[i],4,ap.origIo[i]);apWr(ap.pin[i],0,ap.orig[i]);}
  apFwLoaded=(!r0 && !r1);meizu21_amp_dsp_ok=0;
  IOLog("MEIZU AMP FW: RCV %d SPK %d -> %s (states %x %x)\n",r0,r1,apFwLoaded?"protection firmware loaded, handshake at stream start":"bypass (D349 path)",apFwState[0],apFwState[1]);
  return apFwLoaded?0:-1;
}
// D355 variant bits (serial: tune audio 30+v): 1 skip the clock/format reconfiguration at stream start, 2 send the CSPL command before GLOBAL_EN (cs35l41_hda order:
// play_start = mixer + RESUME, play_done = GLOBAL_EN), 4 send it again after GLOBAL_EN if it was not taken, 8 try the cs35l56 opcodes (D354) first
extern "C" int meizu21_amp_var;
int meizu21_amp_var=22;
static bool apAlive(uint8_t a,unsigned ms){
  const unsigned k=a&1;const uint32_t h0=apCtl(a,k,0x1820d6,1);
  for(unsigned t=0;t<ms;t+=20){apWait(20);if(apCtl(a,k,0x1820d6,1)!=h0 || apCtl(a,k,0x5f212,0xa)==1)return true;}
  return false;
}
static int apOpB(uint8_t a,uint32_t B,uint32_t op,unsigned tries){
  int e=apWrite32(a,B+0x20,op);uint32_t v=op;
  for(unsigned i=0;!e && i<tries;i++){apWait(1);e=apRead32(a,B+0x20,&v);if(!e && v==0)return 0;}
  return e?e:-50;
}
// everything the two known mailbox layouts could take: CSPL on 0x13000 (REINIT when ready for it, else RESUME), the opcode protocol on 0x11000 (prevent hibernation, play)
static void apWake(uint8_t a){
  apWakeup(a,"stream");
  (void)apOpB(a,0x13000,0x02000003,30);(void)apOpB(a,0x13000,0x0B000001,30);   // PREVENT_AUTO_HIBERNATE, AUDIO_PLAY (Android cs35l43_dsp_audio_ev)
}
static int apCspl(uint8_t a,uint32_t *st0o,uint32_t *sto){   // D360: send what the firmware could take, then judge by its own heartbeat / CLOCK_OK
  *st0o=*sto=0;
  apWake(a);
  return apAlive(a,120)?0:-61;
}
static int apPlayDsp(uint8_t a,bool on,uint32_t *o){
  int e=0;const unsigned v=(unsigned)meizu21_amp_var;
  if(on){
    uint32_t st0=0,st=0;int rs=-60;
    apFwLook(a,"stream start");
    const bool w32=(meizu21_amp_bits==32);
    if(!(v&1)){
      e=apConfig(a);
      if(!e)e=apPllOn(a,w32?0x21:0x1B);                    // PLL reference: the bit clock (3.072 MHz = 0x21, 1.536 MHz = 0x1B)
      if(!e)e=apWrite32(a,0x2C08,3);                       // DSP clock
      if(!e)e=apWrite32(a,0x4804,w32?0x21:0x1B);           // ASP_BCLK_FREQ
    }
    if(!e && (v&32)){
      const int fr=(a==0x40)?apFwOne(a,0,apFwRcvBin,sizeof apFwRcvBin,apFwRcvMusic,sizeof apFwRcvMusic):apFwOne(a,1,apFwSpkBin,sizeof apFwSpkBin,apFwSpkMusic,sizeof apFwSpkMusic);
      IOLog("MEIZU AMP FW %02x reloaded at stream start with the bit clock running -> %d\n",a,fr);
      apFwLook(a,"after reload");
    }
    if(!e)e=apUpdate(a,0x4808,0x00000073,0);               // ASP consumer: SCLK/LRCLK master, force, invert all off
    if(!e)e=apUpdate(a,0x3808,0x7F,0x40);
    if(!e)e=apWrite32(a,0x480C,3);                         // SDOUT Hi-Z
    static const uint32_t rx[6]={0x08,0x09,0x29,0x19,0x18,0x28};   // ASPRX1, ASPRX2, then Android's cs35l43_dsp_init: VBSTMON, IMON, VMON, VPMON
    for(unsigned i=0;!e && i<6;i++)e=apWrite32(a,0x4C40+4*i,rx[i]);
    if(!e)e=apWrite32(a,0x4800,0x30000);                   // ASP RX1 + RX2
    if(!e)e=apWrite32(a,MEIZU21_CS35L43_REG_AMP_CTRL,MEIZU21_CS35L43_AMP_CTRL_UNMUTE); // digital volume 0 dB, PCM high-pass on (0x2024 is GLOBAL_SYNC, not mute)
    if(!e)e=apUpdate(a,0x2018,0x3330,0x3320);              // D368: VMON, IMON, VPMON (bit 8), VBSTMON (bit 9), boost
    if(!e){uint32_t p2=0;(void)apRead32(a,0x2018,&p2);IOLog("MEIZU AMP PWR2 %02x: %08x (monitors VPMON/VBSTMON on)\n",a,p2);}
    apFwLook(a,"configured");
    apAspLook(a,"configured");
    apQueue(a,"stream",true);
    if(!e && (v&8)){int q=apOp(a,0x02000003,20);if(!q)q=apOp(a,0x0B000001,20);IOLog("MEIZU AMP FW %02x opcodes -> %d\n",a,q);}
    if(!e){unsigned w=0;for(;w<40 && apCtl(a,a&1,0x5f212,0xa)==0;w++)apWait(5);IOLog("MEIZU AMP FW %02x clock-ok after %u ms: %x\n",a,w*5,apCtl(a,a&1,0x5f212,0xa));}
    if(!e && (v&2)){rs=apCspl(a,&st0,&st);apFwLook(a,rs?"command (before GLOBAL_EN) refused":"command (before GLOBAL_EN) taken");}
    if(!e){for(unsigned i=0;i<3;i++)(void)apWrite32(a,0x10010+4*i,0xFFFFFFFFu);(void)apWrite32(a,0x2034,0);(void)apUpdate(a,0x2034,0x7E,0x7E);(void)apUpdate(a,0x2034,0x7E,0);}   // clear flags, release cycle
    if(!e)apKey(a,0x000F1AA0);
    if(!e)e=apUpdate(a,0x2014,1,1);                        // GLOBAL_EN
    apWait(10);
    apFwLook(a,"GLOBAL_EN");
    if(!e && (!(v&2) || ((v&4) && rs))){apWake(a);rs=apAlive(a,300)?0:-61;apFwLook(a,rs?"command (after GLOBAL_EN) refused":"command (after GLOBAL_EN) taken");}
    apWait(30);apFwLook(a,rs?"0 firmware not running":"0 firmware running");
    if(meizu21_amp_bypass){rs=-90;IOLog("MEIZU AMP %02x: D429 amp bypass asked: DAC from ASP RX1, low gain\n",a);}
    const unsigned k=a&1;if(!rs)apFwState[k]=0;
    if(!e)e=apWrite32(a,MEIZU21_CS35L43_REG_DACPCM1_INPUT,rs?meizu21Cs35l43BypassSrc(a):MEIZU21_CS35L43_SRC_DSP_TX5);
    if(!e){(void)apUpdate(a,MEIZU21_CS35L43_REG_VPBR_CONFIG,0xFFFFFFu,meizu21Cs35l43M2461Vpbr());(void)apUpdate(a,MEIZU21_CS35L43_REG_BLOCK_ENABLES2,0x1000u,0x1000u);} // M2461 DTS VPBR
    if(!e)e=apUpdate(a,MEIZU21_CS35L43_REG_AMP_GAIN,0x7E0u,meizu21Cs35l43GainVal(rs?6u:17u)); // ZC enabled: 17.5 dB protected, safe bypass gain otherwise
    if(!e)e=apUpdate(a,0x2018,1,1);                        // AMP_EN
    if(!e && !rs){                                          // Check real CS35L43 fault bits (not bit 31 = DSP_VIRTUAL2_MBOX_WR_EINT1)
      uint32_t g1=0;apWait(40);(void)apRead32(a,0x10010,&g1);
      IOLog("MEIZU AMP GAIN %02x: 17.5 dB, IRQ1_STATUS1 %08x\n",a,g1);
      if(meizu21Cs35l43HasRealFault(g1)){
        (void)apWrite32(a,0x10010,g1);(void)apWrite32(a,0x2034,0);(void)apUpdate(a,0x2034,0x7E,0x7E);(void)apUpdate(a,0x2034,0x7E,0);
        (void)apUpdate(a,MEIZU21_CS35L43_REG_AMP_GAIN,0x7E0u,meizu21Cs35l43GainVal(8u));apWait(40);(void)apRead32(a,0x10010,&g1);
        IOLog("MEIZU AMP GAIN %02x: tripped, back to 8.5 dB, IRQ1_STATUS1 %08x\n",a,g1);
      }
    }
    if(!e && !rs){
      uint32_t s1=0;
      for(unsigned t=0;t<3;t++){
        apWait(40);(void)apRead32(a,0x10010,&s1);
        IOLog("MEIZU AMP SAFE %02x try %u: IRQ1_STATUS1 %08x pwr2 %08x\n",a,t,s1,0u);
        if(!meizu21Cs35l43HasRealFault(s1))break;
        (void)apWrite32(a,0x10010,s1);(void)apWrite32(a,0x2034,0);(void)apUpdate(a,0x2034,0x7E,0x7E);(void)apUpdate(a,0x2034,0x7E,0);
      }
      if(meizu21Cs35l43HasRealFault(s1)){rs=-70;IOLog("MEIZU AMP SAFE %02x: amplifier fault persists (%08x), falling back\n",a,s1);}
    }
    if(o){o[0]=(uint32_t)rs;o[1]=st;o[4]=st0;(void)apRead32(a,0x10010,&o[2]);(void)apRead32(a,0x10014,&o[3]);}
  }else{
    uint32_t st=0;const int pz=apFwState[a&1]==0?apOpB(a,0x13000,MEIZU21_CS35L43_MBOX_AUDIO_PAUSE,50):0;
    apFwLook(a,pz?"pause refused":"paused");
    if(!pz && apFwState[a&1]==0)apFwState[a&1]=1;
    (void)apWrite32(a,MEIZU21_CS35L43_REG_AMP_CTRL,MEIZU21_CS35L43_AMP_CTRL_MUTE);
    (void)apUpdate(a,0x2018,0x3031,0);
    e=apUpdate(a,0x2014,1,0);
    apWait(5);
    apKey(a,0x000F1AA3);
    (void)apWrite32(a,0x4800,0);
    if(o){o[0]=(uint32_t)pz;o[1]=st;o[2]=o[3]=0;o[4]=0;}
  }
  return e;
}
extern "C" int meizu21_amp_fw_loaded(void){return apFwLoaded?1:0;}
extern "C" void meizu21_amp_cmd(unsigned n){
  if(!apMapPins())return;
  apRelease(AP_SDA);apRelease(AP_SCL);
  for(unsigned addr=0x40;addr<=0x41;addr++){
    uint32_t b=0,w=0;(void)apRead32((uint8_t)addr,(apMbBase+0x04),&b);
    const int e=apMboxT((uint8_t)addr,n,0xffffffff,&w,40);
    IOLog("MEIZU AMP CMD %u on %02x: status before %x after %x (%d)\n",n,addr,b&0xffffff,w,e);
    apFwLook((uint8_t)addr,"after command");
  }
  for(unsigned i=0;i<2;i++){apWr(ap.pin[i],4,ap.origIo[i]);apWr(ap.pin[i],0,ap.orig[i]);}
}
extern "C" int meizu21_amp_play(unsigned on){
  if(!apMapPins())return -100;
  apRelease(AP_SDA);apRelease(AP_SCL);
  int total=0;
  if(apFwLoaded){
    int live=1;
    for(unsigned addr=0x40;addr<=0x41;addr++){uint32_t o[5]={0,0,0,0,0};const int e=apPlayDsp((uint8_t)addr,on!=0,o);IOLog("MEIZU AMP play %s %02x (firmware): err %d mbox %d status %x -> %x | irq %08x %08x\n",on?"on":"off",addr,e,(int)o[0],o[4],o[1],o[2],o[3]);total|=e;if(e||o[0])live=0;}
    if(on){meizu21_amp_dsp_ok=live;IOLog("MEIZU AMP: stream %s\n",live?"through the protection firmware (Android tuning)":"bypass (firmware did not answer)");}
    for(unsigned i=0;i<2;i++){apWr(ap.pin[i],4,ap.origIo[i]);apWr(ap.pin[i],0,ap.orig[i]);}
    return total;
  }
  for(unsigned addr=0x40;addr<=0x41;addr++){
    const uint8_t a=(uint8_t)addr;int e=0;uint32_t s1=0,s2=0,s3=0,pw2=0;
    if(on){
      e=apConfig(a);
      if(!e)e=apPllOn(a,0x1B);
      if(!e)e=apUpdate(a,0x3808,0x7F,0x40);
      if(!e)e=apUpdate(a,0x4800,0x30000,0x30000);          // ASP RX1 and RX2 on
      if(!e)e=apUpdate(a,MEIZU21_CS35L43_REG_DACPCM1_INPUT,0x7F,meizu21Cs35l43BypassSrc(a)); // 0x40 RCV=L, 0x41 SPK=R
      if(!e)e=apUpdate(a,MEIZU21_CS35L43_REG_AMP_GAIN,0x7E0u,meizu21Cs35l43GainVal(6u));     // ZC enabled safe bypass gain
      if(!e)e=apWrite32(a,MEIZU21_CS35L43_REG_AMP_CTRL,MEIZU21_CS35L43_AMP_CTRL_UNMUTE);
      if(!e)e=apUpdate(a,0x2018,0x31,0x21);                // BST_EN = 2, AMP_EN
      if(!e)apKey(a,0x000F1AA0);
      if(!e)e=apUpdate(a,0x2014,1,1);                      // GLOBAL_EN
      apWait(60);
      if(!e)e=apRead32(a,0x10010,&s1);
      if(!e)e=apRead32(a,0x10014,&s2);
      if(!e)e=apRead32(a,0x10018,&s3);
      if(!e)e=apRead32(a,0x2018,&pw2);
      IOLog("MEIZU AMP play on %02x: err %d status1-3 %08x %08x %08x pwr2 %08x\n",addr,e,s1,s2,s3,pw2);
    }else{
      (void)apWrite32(a,MEIZU21_CS35L43_REG_AMP_CTRL,MEIZU21_CS35L43_AMP_CTRL_MUTE);
      e=apUpdate(a,0x2014,1,0);
      apWait(10);
      (void)apUpdate(a,0x2018,0x31,0);
      (void)apUpdate(a,0x4800,0x30000,0);
      apKey(a,0x000F1AA3);
      (void)apRead32(a,0x10010,&s1);(void)apRead32(a,0x10014,&s2);
      IOLog("MEIZU AMP play off %02x: err %d status1-2 %08x %08x\n",addr,e,s1,s2);
    }
    total|=e;
  }
  for(unsigned i=0;i<2;i++){apWr(ap.pin[i],4,ap.origIo[i]);apWr(ap.pin[i],0,ap.orig[i]);}
  return total;
}
extern "C" void meizu21_amp_diag(unsigned addr,unsigned code,const char *when){
  if(!apMapPins())return;
  apRelease(AP_SDA);apRelease(AP_SCL);
  if(!ap.resetDone){
    apWr(ap.pin[AP_RST],4,apRd(ap.pin[AP_RST],4)&~2u);apWr(ap.pin[AP_RST],0,ap.run[AP_RST]);apWait(5);
    apWr(ap.pin[AP_RST],4,apRd(ap.pin[AP_RST],4)|2u);apWait(10);ap.resetDone=true;
  }
  if(!apInited[addr&1]){apInited[addr&1]=true;unsigned nw=0;const int ie=apInit((uint8_t)addr,&nw);IOLog("MEIZU AMP init %02x: D430 cs35l43 errata -> %d (%u register writes)\n",addr,ie,nw);}
  uint32_t dev=0,rev=0,otp=0,b[4]={0,0,0,0},c[4]={0,0,0,0},a[4]={0,0,0,0},pc=0,pw=0,pp=0;
  int e=apRead32((uint8_t)addr,0,&dev);
  if(!e)e=apRead32((uint8_t)addr,4,&rev);
  if(!e)e=apRead32((uint8_t)addr,0x10,&otp);
  for(unsigned i=0;!e && i<4;i++)e=apRead32((uint8_t)addr,0x10010+4*i,&b[i]);
  for(unsigned i=0;!e && i<3;i++)e=apWrite32((uint8_t)addr,0x10010+4*i,0xFFFFFFFFu);   // write 1 to clear the latched flags
  for(unsigned i=0;!e && i<4;i++)e=apRead32((uint8_t)addr,0x10010+4*i,&c[i]);
  if(!e)e=apWrite32((uint8_t)addr,0x2034,0);                                    // protection release cycle for every error class (cs35l41_error_release)
  if(!e)e=apUpdate((uint8_t)addr,0x2034,0x7E,0x7E);
  if(!e)e=apUpdate((uint8_t)addr,0x2034,0x7E,0);
  if(!e)e=apConfig((uint8_t)addr);
  if(!e)e=apUpdate((uint8_t)addr,0x2C04,0x800,1u<<11);
  if(!e)e=apUpdate((uint8_t)addr,0x2C04,0x7E0,code<<5);
  if(!e)e=apUpdate((uint8_t)addr,0x2C04,0x10,0);
  if(!e)e=apUpdate((uint8_t)addr,0x2C04,0x7,0);
  if(!e)e=apUpdate((uint8_t)addr,0x2C04,0x800,0);
  if(!e)e=apUpdate((uint8_t)addr,0x2C04,0x10,1u<<4);
  if(!e)e=apWrite32((uint8_t)addr,0x40,0x55);if(!e)e=apWrite32((uint8_t)addr,0x40,0xAA);if(!e)e=apWrite32((uint8_t)addr,0x2084,0x000F1AA0);   // power-up patch
  (void)apWrite32((uint8_t)addr,0x40,0xCC);(void)apWrite32((uint8_t)addr,0x40,0x33);
  if(!e)e=apUpdate((uint8_t)addr,0x2014,1,1);                                  // GLOBAL_EN
  for(unsigned n=0;!e && n<24;n++){apWait(5);e=apRead32((uint8_t)addr,0x10010,&a[0]);if(e||(a[0]&0x01000000))break;}   // up to 120 ms for power-up done
  for(unsigned i=1;!e && i<4;i++)e=apRead32((uint8_t)addr,0x10010+4*i,&a[i]);
  if(!e)e=apRead32((uint8_t)addr,0x2C04,&pc);
  if(!e)e=apRead32((uint8_t)addr,0x2014,&pw);
  if(!e)e=apRead32((uint8_t)addr,0x2034,&pp);
  (void)apUpdate((uint8_t)addr,0x2014,1,0);
  apWait(5);
  uint32_t bs[4]={0,0,0,0},bp2=0;int be=-9;
  if(!e && !(a[0]&0x01000000)){
    be=0;
    for(unsigned i=0;!be && i<3;i++)be=apWrite32((uint8_t)addr,0x10010+4*i,0xFFFFFFFFu);
    if(!be)be=apUpdate((uint8_t)addr,0x3808,0x7F,0x40);                          // peak current 4000 mA
    if(!be)be=apUpdate((uint8_t)addr,0x2018,0x30,0x20);                          // BST_EN = 2 (boost on)
    if(!be)be=apUpdate((uint8_t)addr,0x2014,1,1);
    for(unsigned n=0;!be && n<24;n++){apWait(5);be=apRead32((uint8_t)addr,0x10010,&bs[0]);if(be||(bs[0]&0x01000000))break;}
    for(unsigned i=1;!be && i<4;i++)be=apRead32((uint8_t)addr,0x10010+4*i,&bs[i]);
    if(!be)be=apRead32((uint8_t)addr,0x2018,&bp2);
    (void)apUpdate((uint8_t)addr,0x2014,1,0);
    apWait(5);
    (void)apUpdate((uint8_t)addr,0x2018,0x30,0);                                 // boost off again
  }
  (void)apWrite32((uint8_t)addr,0x40,0x55);(void)apWrite32((uint8_t)addr,0x40,0xAA);(void)apWrite32((uint8_t)addr,0x2084,0x000F1AA3);   // power-down patch
  (void)apWrite32((uint8_t)addr,0x40,0xCC);(void)apWrite32((uint8_t)addr,0x40,0x33);
  for(unsigned i=0;i<2;i++){apWr(ap.pin[i],4,ap.origIo[i]);apWr(ap.pin[i],0,ap.orig[i]);}
  IOLog("MEIZU AMP %s %02x boost phase: err %d status1-4 %08x %08x %08x %08x pwr2 %08x\n",when,addr,be,bs[0],bs[1],bs[2],bs[3],bp2);
  IOLog("MEIZU AMP %s %02x ref %02x err %d: dev %08x rev %08x otpid %08x | status1-4 at start %08x %08x %08x %08x | after clear %08x %08x %08x %08x | after GLOBAL_EN %08x %08x %08x %08x pll %08x pwr1 %08x prot %08x\n",
        when,addr,code,e,dev,rev,otp,b[0],b[1],b[2],b[3],c[0],c[1],c[2],c[3],a[0],a[1],a[2],a[3],pc,pw,pp);
}
// Secondary MI2S pins: on = TLMM function 1 (i2s1_*) with 8 mA drive, no pull; off = what they were.
extern "C" int meizu21_mi2s_pins(int on){
  if(!mi.mapped){
    for(unsigned i=0;i<4;i++){mi.pin[i]=mapPhys(0xf100000+miGpio[i]*0x1000,0x1000,mi.map[i]);if(!mi.pin[i])return -1;mi.orig[i]=apRd(mi.pin[i],0);}
    mi.mapped=true;
  }
  for(unsigned i=0;i<4;i++)apWr(mi.pin[i],0,on?((1u<<2)|(3u<<6)):mi.orig[i]);
  return 0;
}
// D321: are the secondary MI2S pads toggling? 20000 back-to-back reads of each pad's input bit, counting level changes; with the time this gives a
// lower bound of the toggle rate (the reads are much slower than a 3.072 MHz bit clock, so the count shows activity, not the frequency).
extern "C" void meizu21_mi2s_sample(const char *when){
  if(!mi.mapped)return;
  unsigned tog[4],high[4];uint64_t ns[4];
  for(unsigned i=0;i<4;i++){
    const uint64_t t0=mach_absolute_time();unsigned last=apRd(mi.pin[i],4)&1,t=0,h=0;
    for(unsigned n=0;n<20000;n++){const unsigned v=apRd(mi.pin[i],4)&1;if(v!=last){t++;last=v;}h+=v;}
    uint64_t d=0;absolutetime_to_nanoseconds(mach_absolute_time()-t0,&d);tog[i]=t;high[i]=h;ns[i]=d;
  }
  IOLog("MEIZU MI2S %s: SCK121 %u/%u WS123 %u/%u\n",when,tog[0],high[0],tog[2],high[2]);
  IOLog("MEIZU MI2S %s: SD0-122 %u/%u SD1-124 %u/%u (toggles/high of 20000, %llu us per pin)\n",when,tog[1],high[1],tog[3],high[3],(unsigned long long)(ns[0]/1000));
}
// D333: the device tree has a second set of I2S pads, i2s0 on GPIO126 (sck), 127 (data0), 128 (data1), 129 (ws). Read-only scan of both sets while the interface runs.
static struct {uintptr_t pin[4];OSSharedPtr<IOMemoryMap> map[4];uint32_t orig[4];bool mapped;} m0;
extern "C" int meizu21_mi2s0_pins(int on){
  if(!m0.mapped){
    for(unsigned i=0;i<4;i++){m0.pin[i]=mapPhys(0xf100000+(126+i)*0x1000,0x1000,m0.map[i]);if(!m0.pin[i])return -1;m0.orig[i]=apRd(m0.pin[i],0);}
    m0.mapped=true;
  }
  for(unsigned i=0;i<4;i++)apWr(m0.pin[i],0,on?((1u<<2)|(3u<<6)):m0.orig[i]);
  return 0;
}
extern "C" unsigned meizu21_scan_mask(unsigned reads){
  unsigned mask=0;if(!mi.mapped)return 0;
  for(unsigned set=0;set<2;set++)for(unsigned i=0;i<4;i++){
    uintptr_t b=set?(m0.mapped?m0.pin[i]:0):mi.pin[i];
    if(!b)continue;
    unsigned last=apRd(b,4)&1,t=0;
    for(unsigned k=0;k<reads;k++){const unsigned v=apRd(b,4)&1;if(v!=last){t++;last=v;}}
    if(t>20 && !(set==0&&i==0))mask|=1u<<(set*4+i);   // bit 0..3: g121..124 (bit 0 = the clock pad, never set), bit 4..7: g126..129
  }
  return mask;
}
extern "C" void meizu21_scan_pads(const char *when){
  if(!mi.mapped)return;
  char line[200];unsigned n=0;
  for(unsigned set=0;set<2;set++)for(unsigned i=0;i<4;i++){
    uintptr_t b=set?(m0.mapped?m0.pin[i]:0):mi.pin[i];
    if(!b)continue;
    unsigned last=apRd(b,4)&1,t=0,h=0;
    for(unsigned k=0;k<8000;k++){const unsigned v=apRd(b,4)&1;if(v!=last){t++;last=v;}h+=v;}
    n+=(unsigned)snprintf(line+n,sizeof line-n,"g%u %u/%u ",(set?126:121)+i,t,h);
  }
  IOLog("MEIZU PADS %s: %s (toggles/high of 8000 reads)\n",when,line);
}
extern "C" void meizu21_mi2s_cfg(const char *when){
  if(!mi.mapped)return;
  IOLog("MEIZU MI2S cfg %s: g121 %08x/%08x g122 %08x/%08x g123 %08x/%08x g124 %08x/%08x (cfg/io; cfg bits 2-5 = function, 6-8 = drive)\n",when,
    apRd(mi.pin[0],0),apRd(mi.pin[0],4),apRd(mi.pin[1],0),apRd(mi.pin[1],4),apRd(mi.pin[2],0),apRd(mi.pin[2],4),apRd(mi.pin[3],0),apRd(mi.pin[3],4));
}
extern "C" unsigned meizu21_pad_toggles(unsigned which){
  if(!mi.mapped || which>3)return 0;
  unsigned last=apRd(mi.pin[which],4)&1,t=0;
  for(unsigned n=0;n<20000;n++){const unsigned v=apRd(mi.pin[which],4)&1;if(v!=last){t++;last=v;}}
  return t;
}
// D309: read-only look at how the apps SMMU (0x15000000) routes the audio DSP's DMA streams (device tree: msm-audio-ion iommus SID 0x1001 mask 0x80 and 0x1061, IOVA pool
// 0x10000000..0x20000000). D307 pointed the DSP at a physical buffer and the phone froze; this shows whether those streams translate, bypass or fault. Nothing is written.
// D310: SMMU takeover for the audio DSP's DMA streams. They had no stream-match group at all (D309), so every DSP access to memory was an unmatched-stream fault. Same method as the
// Wi-Fi and USB streams: a free stream-match group per stream pointing at a free context bank, translating (AArch64 stage 1, 4 KB, 32-bit input) with our own page tables, and a
// small buffer mapped at I/O address 0x10000000 (the start of the device tree's audio IOVA pool). Streams: 0x1001 (mask 0x80 in the device tree: also 0x1081) and 0x1061.
// An access outside the mapping is terminated and logged. Exported for the GPR code: the I/O address and the CPU address of the buffer.
static struct {
  IOBufferMemoryDescriptor *tab,*buf;uint8_t *tabV,*bufV;uint64_t tabP,bufP,iova;uintptr_t S;unsigned pages,banks[3],nbanks,l3,faults;bool on;uint32_t bytes;
} au;
static OSSharedPtr<IOMemoryMap> auKeep;
enum {AU_TAB_PAGES=16,AU_BUF_BYTES=98304}; // 64 KiB speaker playback (0x0..0xFFFF) + 32 KiB DMIC capture (0x10000..0x17FFF)
static unsigned auCb(unsigned b,unsigned o){return (au.pages+b)*4096u+o;}
static bool auMapPage(uint64_t iova,uint64_t pa){
  volatile uint64_t *l2=(volatile uint64_t*)(au.tabV+4096u*(1+(unsigned)(iova>>30)))+((iova>>21)&511);
  if(!(*l2&1)){if(au.l3>=AU_TAB_PAGES)return false;*l2=(au.tabP+4096ull*au.l3)|3ull;au.l3++;}
  const uint64_t t=(*l2&0x0000fffffffff000ull)-au.tabP;
  volatile uint64_t *l3=(volatile uint64_t*)(au.tabV+t)+((iova>>12)&511);
  *l3=(pa&~0xfffull)|(1ull<<10)|(2ull<<8)|(1ull<<6)|3ull;      // page, AttrIndx 0, AP=01 read/write, outer shareable, AF
  return true;
}
static void auTlbi(void){
  for(unsigned k=0;k<au.nbanks;k++){const unsigned b=au.banks[k];apWr(au.S,auCb(b,0x610),b);apWr(au.S,auCb(b,0x7f0),0);
    for(unsigned i=0;i<10000 && (apRd(au.S,auCb(b,0x7f4))&1);i++)IODelay(1);}
}
static const char *auSetup(void){
  if(au.on)return nullptr;
  au.S=mapPhys(0x15000000ULL,0xd0000,auKeep);if(!au.S)return "SMMU map failed";
  const uint32_t idr1=apRd(au.S,0x24);au.pages=1u<<(((idr1>>28)&7)+1);
  const IOOptionBits opt=(IOOptionBits)kIODirectionInOut|(IOOptionBits)kIOMemoryPhysicallyContiguous|(IOOptionBits)kIOMapWriteCombineCache;
  au.tab=IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,opt,AU_TAB_PAGES*4096u,0x0000000ffffff000ULL);
  if(!au.tab)return "no page-table memory";
  au.tabV=(uint8_t*)au.tab->getBytesNoCopy();{IOByteCount c=0;au.tabP=au.tab->getPhysicalSegment(0,&c,kIOMemoryMapperNone);if(!au.tabV||!au.tabP||c<AU_TAB_PAGES*4096u)return "page-table address";}
  au.buf=IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,opt,AU_BUF_BYTES,0x0000000ffffff000ULL);
  if(!au.buf)return "no buffer memory";
  au.bufV=(uint8_t*)au.buf->getBytesNoCopy();{IOByteCount c=0;au.bufP=au.buf->getPhysicalSegment(0,&c,kIOMemoryMapperNone);if(!au.bufV||!au.bufP||c<AU_BUF_BYTES)return "buffer address";}
  {volatile uint64_t *z=(volatile uint64_t*)au.tabV;for(unsigned i=0;i<AU_TAB_PAGES*512u;i++)z[i]=0;}
  {volatile uint32_t *z=(volatile uint32_t*)au.bufV;for(unsigned i=0;i<AU_BUF_BYTES/4;i++)z[i]=0;}
  {volatile uint64_t *z=(volatile uint64_t*)au.tabV;z[0]=(au.tabP+4096)|3ull;z[1]=(au.tabP+8192)|3ull;au.l3=3;}
  au.iova=0x10000000ull;au.bytes=AU_BUF_BYTES;
  for(uint64_t o=0;o<AU_BUF_BYTES;o+=4096)if(!auMapPage(au.iova+o,au.bufP+o))return "page table full";
  __asm__ volatile("dsb sy":::"memory");
  auto rd=[](unsigned o){return apRd(au.S,o);};
  auto wr=[](unsigned o,uint32_t v){apWr(au.S,o,v);};
  // D328: back to the exact streams of D310 (0x1001, 0x1081 = 0x1001 with the device tree's mask 0x80, and 0x1061), which took over cleanly. The wide match of D312-D314 aborted the
  // kernel while it was being set up. D307/D311 froze the whole phone when the DSP first read AP memory: the likely mechanism is the SMMU's GLOBAL fault interrupt (sCR0.GFIE is
  // set by the firmware: CR0 002d0406) for a stream without a match, with nobody to handle or mask it. It is switched off above; a fault is then only recorded
  // (polled in auFaults, which prints the stream id of the offender).
  static const uint16_t sids[3]={0x1001,0x1081,0x1061};
  for(unsigned k=0;k<3;k++){
    UfsSmmuPlan pl=planUfsSmmu(sids[k],au.bufP,AU_BUF_BYTES,rd);
    const char *e=pl.error?pl.error:configureUfsSmmu(pl,sids[k],rd,wr);
    if(e){IOLog("MEIZU SMMU AUDIO: stream %04x: %s (slot %u bank %u smr %08x s2cr %08x)\n",sids[k],e,pl.slot,pl.bank,pl.smr,pl.s2cr);return "stream takeover";}
    IOLog("MEIZU SMMU AUDIO: stream %04x -> group %u, context bank %u%s\n",sids[k],pl.slot,pl.bank,pl.reuse?" (reused)":"");
    bool known=false;for(unsigned j=0;j<au.nbanks;j++)if(au.banks[j]==pl.bank)known=true;
    if(!known && au.nbanks<3)au.banks[au.nbanks++]=pl.bank;
  }
  auTlbi();
  for(unsigned k=0;k<au.nbanks;k++){const unsigned b=au.banks[k];
    if(apRd(au.S,auCb(b,0)))return "bank not in bypass";
    apWr(au.S,auCb(b,0x10),1);                                                        // TCR2: PASize 36 bits, 8-bit ASID
    *(volatile uint64_t*)(au.S+auCb(b,0x20))=au.tabP|((uint64_t)b<<48);__asm__ volatile("dsb sy":::"memory");
    *(volatile uint64_t*)(au.S+auCb(b,0x28))=0;__asm__ volatile("dsb sy":::"memory");
    apWr(au.S,auCb(b,0x30),32u|(2u<<12)|(1u<<23));                                    // TCR: T0SZ 32, walks NC outer shareable, TG0 4K, EPD1
    apWr(au.S,auCb(b,0x38),0x0000ff44u);apWr(au.S,auCb(b,0x3c),0);                  // MAIR: 0 normal NC, 1 WB
    apWr(au.S,auCb(b,0x58),apRd(au.S,auCb(b,0x58)));                                  // clear old faults
    const uint64_t t=(uint64_t)apRd(au.S,auCb(b,0x20))|((uint64_t)apRd(au.S,auCb(b,0x24))<<32);
    if(t!=(au.tabP|((uint64_t)b<<48)))return "TTBR0 readback";
  }
  auTlbi();
  for(unsigned k=0;k<au.nbanks;k++){const unsigned b=au.banks[k];
    apWr(au.S,auCb(b,0),1u|2u|4u|0x20u|(1u<<12));                                    // M, TRE, AFE, CFRE (no IRQ: polled), ASIDPNE; faults terminate
    if(!(apRd(au.S,auCb(b,0))&1))return "SCTLR readback";}
  auTlbi();
  au.on=true;return nullptr;
}
// polled fault report: context banks and the global fault register; each is cleared after it is shown (at most 8 lines)
static void auFaults(const char *when){
  if(!au.on)return;
  for(unsigned k=0;k<au.nbanks;k++){const unsigned b=au.banks[k];const uint32_t fsr=apRd(au.S,auCb(b,0x58));
    if(!(fsr&0xc00001feu))continue;
    const uint64_t far=(uint64_t)apRd(au.S,auCb(b,0x60))|((uint64_t)apRd(au.S,auCb(b,0x64))<<32);
    const uint32_t syn0=apRd(au.S,auCb(b,0x68)),sid=apRd(au.S,0x1400+4*b);
    if(au.faults<8)IOLog("MEIZU SMMU AUDIO FAULT (%s) bank %u: fsr %x far %llx fsynr0 %x stream %x (%s)\n",when,b,fsr,(unsigned long long)far,syn0,sid&0xffff,(syn0&16)?"write":"read");
    apWr(au.S,auCb(b,0x58),fsr);au.faults++;}
  const uint32_t g=apRd(au.S,0x48);
  if(g){if(au.faults<8)IOLog("MEIZU SMMU AUDIO GLOBAL FAULT (%s): sgfsr %x far %llx syn0 %x stream %x\n",when,g,(unsigned long long)((uint64_t)apRd(au.S,0x40)|((uint64_t)apRd(au.S,0x44)<<32)),apRd(au.S,0x50),apRd(au.S,0x54)&0xffff);
    apWr(au.S,0x48,g);au.faults++;}
}
// D330: switch off the SMMU's global fault interrupt (CR0.GFIE, bit 2) and clear a pending global fault; its own step so that a crash can be pinned to it
extern "C" int meizu21_au_clear_gfie(void){
  if(!au.S)return -1;
  const uint32_t cr0=apRd(au.S,0);IOLog("MEIZU SMMU AUDIO: CR0 %08x (GFIE bit 2, USFCFG bit 10)\n",cr0);
  const uint32_t g=apRd(au.S,0x48);IOLog("MEIZU SMMU AUDIO: global fault status %x stream %x\n",g,apRd(au.S,0x54)&0xffff);
  if(g)apWr(au.S,0x48,g);
  if(cr0&4u){apWr(au.S,0,cr0&~4u);IOLog("MEIZU SMMU AUDIO: CR0 after clearing GFIE %08x\n",apRd(au.S,0));}
  return 0;
}
extern "C" int meizu21_audio_buffer(uint64_t *iova,uint8_t **va,uint32_t *bytes){
  const char *e=auSetup();if(e){IOLog("MEIZU SMMU AUDIO: %s\n",e);return -1;}
  *iova=au.iova;*va=au.bufV;*bytes=au.bytes;return 0;
}
/* M2461 DMIC hardware bring-up (dt/m2461-flyme12.6-v2.dts):
 *   audio_va_micbias fixed GPIO regulator = TLMM GPIO 2 (0x0f102000), active-high
 *   lpi_pinctrl@06E80000: dmic23_clk = LPI GPIO 8, dmic23_data = LPI GPIO 9 (func 1)
 *   va-macro@06D44000: fs-gen & DMIC2/3 mux enable */
static struct {OSSharedPtr<IOMemoryMap> biasMap,lpiMap,vaMap;uintptr_t bias,lpi,va;bool mapped;} dmicHw;
extern "C" int meizu21_dmic_hw(int on){
  if(!dmicHw.mapped){
    dmicHw.bias=mapPhys(0x0f100000ULL+2u*0x1000u,0x1000u,dmicHw.biasMap);
    dmicHw.lpi=mapPhys(0x06e80000ULL,0x10000u,dmicHw.lpiMap);
    dmicHw.va=mapPhys(0x06d44000ULL,0x1000u,dmicHw.vaMap);
    if(!dmicHw.bias||!dmicHw.lpi||!dmicHw.va)return -1;
    dmicHw.mapped=true;
  }
  if(on){
    apWr(dmicHw.bias,0u,(1u<<9)|(2u<<6));
    apWr(dmicHw.bias,4u,2u);
    apWait(5);
    apWr(dmicHw.lpi,8u*0x1000u,(1u<<2)|(3u<<6));
    apWr(dmicHw.lpi,9u*0x1000u,(1u<<2)|(3u<<6)|1u);
    apWr(dmicHw.va,0x00u,apRd(dmicHw.va,0x00u)|1u);
    apWr(dmicHw.va,0x04u,(apRd(dmicHw.va,0x04u)|3u)&~2u);
    apWr(dmicHw.va,0x80u,apRd(dmicHw.va,0x80u)|2u);
    for(uint32_t r=0xd0u;r<=0xd8u;r+=4u)apWr(dmicHw.va,r,(apRd(dmicHw.va,r)&~0xeeu)|0xccu);
    apWr(dmicHw.va,0x08u,(apRd(dmicHw.va,0x08u)|3u)&~2u);
  }else{
    apWr(dmicHw.bias,4u,0u);
  }
  return 0;
}
extern "C" void meizu21_audio_smmu_poll(const char *when){auFaults(when);}
static void smmuLook(void *, wait_result_t){
  apWait(45000);
  OSSharedPtr<IOMemoryMap> keep;
  const uintptr_t base=mapPhys(0x15000000ULL,0x2000,keep);
  if(!base){IOLog("MEIZU SMMU: map failed\n");thread_terminate(current_thread());return;}
  const uint32_t idr0=apRd(base,0x20),idr1=apRd(base,0x24),idr2=apRd(base,0x28);
  const unsigned nsmr=idr0&0xff;
  IOLog("MEIZU SMMU: IDR0 %08x IDR1 %08x IDR2 %08x, %u stream match groups, CR0 %08x\n",idr0,idr1,idr2,nsmr,apRd(base,0));
  unsigned valid=0,trans=0,byp=0,flt=0,shown=0;
  for(unsigned i=0;i<nsmr && i<128;i++){
    const uint32_t smr=apRd(base,0x800+4*i),s2cr=apRd(base,0xc00+4*i);
    if(!(smr&0x80000000u))continue;
    valid++;const unsigned type=(s2cr>>16)&3;if(type==0)trans++;else if(type==1)byp++;else flt++;
    const uint32_t id=smr&0x7fff,mask=(smr>>16)&0x7fff;
    const bool audio=(((0x1001^id)&~mask&0x7fff)==0)||(((0x1061^id)&~mask&0x7fff)==0)||((id&0x7f00)==0x1000);
    if(audio && shown<16){shown++;IOLog("MEIZU SMMU: group %u SMR %08x (id %04x mask %04x) S2CR %08x type %s context bank %u\n",i,smr,id,mask,s2cr,type==0?"translate":type==1?"bypass":"fault",s2cr&0xff);}
  }
  IOLog("MEIZU SMMU: %u valid groups: %u translate, %u bypass, %u fault; %u audio-looking groups listed\n",valid,trans,byp,flt,shown);
  {uint64_t iova=0;uint8_t *va=nullptr;uint32_t bytes=0;
   const int r=-1;(void)iova;(void)va;(void)bytes; /* D315: takeover OFF - the wide SMR of D312-D314 captured every stream 0x1000-0x10ff and aborted the kernel */
   IOLog("MEIZU SMMU AUDIO: takeover %s, buffer at I/O address %llx (%u bytes, CPU %p, phys %llx), banks %u\n",r?"FAILED":"done",(unsigned long long)iova,bytes,va,(unsigned long long)au.bufP,au.nbanks);
   for(unsigned i=0;i<20;i++){apWait(500);auFaults("watch");}
   IOLog("MEIZU SMMU AUDIO: watched 10 s, %u faults\n",au.faults);}
  thread_terminate(current_thread());
}
static void meizu21AmpStart(void){
  thread_t t;if(kernel_thread_start(smmuLook,nullptr,&t)==KERN_SUCCESS)thread_deallocate(t);
}
