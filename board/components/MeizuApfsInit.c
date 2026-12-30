/* SPDX-License-Identifier: BSD-2-Clause-Patent
 * Static native process-1 bootstrap: APFS system + volatile RAMFS /var.
 * libmini provides ordinary Darwin syscalls; no device or legacy input APIs.
 */
#include "mini.h"
static unsigned number(const char *p,unsigned base){unsigned v=0;while(*p>='0'&&*p<='9'){v=v*base+(unsigned)(*p++-'0');}return v;}
static int copy_file(const char *from,const char *to){
 char buf[16384];int in=open(from,O_RDONLY,0);if(in<0)return -1;
 int out=open(to,O_WRONLY|O_CREAT|O_TRUNC,0600);if(out<0){close(in);return -1;}
 ssize_t n;int result=0;
 while((n=read(in,buf,sizeof(buf)))>0){ssize_t pos=0;while(pos<n){ssize_t w=write(out,buf+pos,(size_t)(n-pos));if(w<=0){result=-1;goto done;}pos+=w;}}
 if(n<0)result=-1;
done:close(out);close(in);return result;
}
static void alias(const char *mapping){
 int result=sysctlbyname("kern.apfs_synthetic",0,0,mapping,strlen(mapping));
 if(result && errno!=17)printf("MEIZU APFS: alias failed errno=%d: %s\n",errno,mapping);
}
static void klog(const char *m){sysctlbyname("kern.meizu_ui_log",0,0,m,strlen(m)+1);}
static int has(const char *h,const char *n){size_t l=strlen(n);for(;*h;h++){size_t k=0;while(k<l&&h[k]==n[k])k++;if(k==l)return 1;}return 0;}
int main(int argc,char **argv,char **envp){
 (void)argc;(void)argv;
 int console=open("/dev/console",O_RDWR,0);if(console>=0){dup2(console,0);dup2(console,1);dup2(console,2);if(console>2)close(console);}
 printf("MEIZU NATIVE: APFS system / native UFS / Goodix HID; preparing RAM data\n");
 alias("/System/Library/Caches=/System/Cryptexes/OS/System/Library/Caches");
 alias("/System/Library/dyld=/System/Cryptexes/OS/System/Library/Caches/com.apple.dyld");
 char bootargs[1024];size_t bootargs_size=sizeof(bootargs);
 int hfs_data=0,persistent=0;
 if(sysctlbyname("kern.bootargs",bootargs,&bootargs_size,0,0)==0)for(char *p=bootargs;*p;p++)if(!strncmp(p,"meizu_qemu_hfs_data=1",sizeof("meizu_qemu_hfs_data=1")-1))hfs_data=1;
 if(hfs_data){
  struct {const char *fspec;unsigned uid,gid;unsigned short mask,pad;unsigned encoding;int tz[2],flags,journal_tbuffer_size,journal_flags,journal_disable;} args;
  memset(&args,0,sizeof(args));args.fspec="/dev/md2";
  if(copy_file("/redwood/etc/qemu-data.hfs","/dev/md2")!=0){printf("MEIZU DATA: md2 initialization failed errno=%d\n",errno);goto halt;}
  if(mount("hfs","/private/var",0,&args)!=0){printf("MEIZU DATA: HFS mount failed errno=%d\n",errno);goto halt;}
  printf("MEIZU DATA: QEMU journaled HFSX /var mounted; no phone disk access\n");
 }else{
  /* D374: the persistent Data volume: a journaled HFSX on md3 (a window of userdata, boot argument mzdata=1). Without it, or when it does not mount, /var is RAM as before. */
  bootargs_size=sizeof(bootargs);if(sysctlbyname("kern.bootargs",bootargs,&bootargs_size,0,0)==0)for(char *p=bootargs;*p;p++)if(!strncmp(p,"mzdata=1",sizeof("mzdata=1")-1))persistent=-1;
  if(persistent){
   struct {const char *fspec;unsigned uid,gid;unsigned short mask,pad;unsigned encoding;int tz[2],flags,journal_tbuffer_size,journal_flags,journal_disable;} args;
   memset(&args,0,sizeof(args));args.fspec="/dev/md3";args.mask=0755;
   if(mount("hfs","/private/var",0,&args)==0){persistent=1;
    /* D382: the volume's root record has no mode, so HFS uses args.mask; 0 made /private/var mode 000 for every non-root process. */
    int own=chown("/private/var",0,0),mod=chmod("/private/var",0755);
    klog(own==0&&mod==0?"MEIZU DATA: md3 mounted on /private/var, root mode set to 0755":"MEIZU DATA: md3 mounted on /private/var, root mode NOT set");
    printf("MEIZU DATA: persistent HFSX /var mounted from /dev/md3\n");}
   else{persistent=0;klog("MEIZU DATA: md3 HFS mount failed");printf("MEIZU DATA: HFS mount of /dev/md3 failed errno=%d; /var is RAM\n",errno);}
  }
  if(!persistent && mount("ramfs","/private/var",0,0)!=0){printf("MEIZU APFS: RAM /var mount failed errno=%d\\n",errno);goto halt;}
 }
 int seeded=0;
 if(persistent==1){char b[8]={0};int sf=open("/private/var/.meizu-seed",O_RDONLY,0);if(sf>=0){read(sf,b,7);close(sf);if(number(b,10)==1)seeded=1;}}
 static char skeleton[65536];int fd=seeded?-2:open("/redwood/etc/var.skel",O_RDONLY,0);ssize_t total=0,n;
 if(fd==-1){printf("MEIZU APFS: skeleton missing errno=%d\\n",errno);goto halt;}
 if(fd>=0){while(total<(ssize_t)sizeof(skeleton)-1 && (n=read(fd,skeleton+total,sizeof(skeleton)-1-(size_t)total))>0)total+=n;
 close(fd);}skeleton[total]=0;
 unsigned dirs=0,files=0,errors=0;
 for(char *line=skeleton;*line;){
  char *end=strchr(line,'\n');if(end)*end=0;
  char *f[6];unsigned count=0;f[count++]=line;
  for(char *p=line;*p && count<6;p++)if(*p=='\t'){*p=0;f[count++]=p+1;}
  if(count==5 && f[0][0]=='d'){
   if(mkdir(f[4],(int)number(f[1],8))!=0 && errno!=17)errors++;
   chmod(f[4],(int)number(f[1],8));chown(f[4],(int)number(f[2],10),(int)number(f[3],10));dirs++;
  }else if(count==3 && f[0][0]=='l'){if(symlink(f[1],f[2])!=0 && errno!=17)errors++;}
  else if(count==6 && f[0][0]=='f'){
   char source[512];if(strlen(f[5])+9>=sizeof(source)){errors++;goto next;}
   strcpy(source,"/redwood");strcpy(source+8,f[5]);
   if(copy_file(source,f[4])!=0)errors++;else{chmod(f[4],(int)number(f[1],8));chown(f[4],(int)number(f[2],10),(int)number(f[3],10));files++;}
  }
next:if(!end)break;line=end+1;
 }
 mkdir("/private/var/tmp",01777);chmod("/private/var/tmp",01777);
 mkdir("/private/var/run",0755);mkdir("/private/var/log",0755);
 if(persistent==1){   /* D374: what must not survive a reboot (sockets, pid files, tmp) lives in RAM on top of the volume */
  if(mount("ramfs","/private/var/tmp",0,0)==0)chmod("/private/var/tmp",01777);
  if(mount("ramfs","/private/var/run",0,0)==0)chmod("/private/var/run",0755);
  if(!seeded){int mf=open("/private/var/.meizu-seed",O_WRONLY|O_CREAT|O_TRUNC,0600);if(mf>=0){write(mf,"1\n",2);close(mf);}}
 }
 const char *ui_dirs[]={"/private/var/mobile/Library/Caches/com.apple.chronod","/private/var/mobile/Library/ChronoServices","/private/var/mobile/Library/Wallpaper","/private/var/mobile/Library/SpringBoard","/private/var/tmp/com.apple.chrono","/private/var/tmp/com.apple.sessions"};
 for(unsigned i=0;i<sizeof(ui_dirs)/sizeof(ui_dirs[0]);i++){mkdir(ui_dirs[i],0700);chmod(ui_dirs[i],0700);chown(ui_dirs[i],501,501);}
 chmod("/dev/console",0666);
 klog(persistent!=1?"MEIZU DATA: /private/var is RAM":seeded?"MEIZU DATA: persistent, seed kept from an earlier boot":"MEIZU DATA: persistent, first boot, seeded now");
 printf("MEIZU APFS: %s data ready dirs=%u files=%u errors=%u; %s\n",persistent==1?"persistent":"RAM",dirs,files,errors,persistent==1?(seeded?"kept from earlier boots":"first boot, seeded"):"data is volatile");
 int gpu_marker=open("/redwood/gpu-volume",O_RDONLY,0);
 if(gpu_marker>=0){
  close(gpu_marker);int mounted=mount("apfs","/System/Library/Extensions",MNT_RDONLY|MNT_UNION,"/dev/md1,v=1");
  printf("MEIZU APFS: Meizu GPU volume mount=%d errno=%d; read-only union, no userdata writes\n",mounted,errno);
 }

 /* D386: the camera/video-effect bundles of root d34 make mediaserverd use Metal calls the GPU plugin lacks; an empty directory hides them. */
 klog(mount("ramfs","/System/Library/VideoProcessors",0,0)==0?"MEIZU APFS: VideoProcessors hidden":"MEIZU APFS: VideoProcessors NOT hidden");
 int xpc_marker=open("/redwood/xpc-volume",O_RDONLY,0);
 if(xpc_marker>=0){
  close(xpc_marker);int mounted=mount("apfs","/System/Library/xpc",MNT_RDONLY|MNT_UNION,"/dev/md1,v=2");
  printf("MEIZU APFS: Meizu xpc volume mount=%d errno=%d; read-only union adds launchd.plist\n",mounted,errno);
 }

 int hal_marker=open("/redwood/hal-volume",O_RDONLY,0);
 if(hal_marker>=0){
  char idx[4]={'2',0,0,0};ssize_t got=read(hal_marker,idx,1);close(hal_marker);if(got!=1 || idx[0]<'1' || idx[0]>'9')idx[0]='2';
  char dev[16]="/dev/md1,v=0";dev[11]=idx[0];
  int mounted=mount("apfs","/System/Library/Audio/Plug-Ins/HAL",MNT_RDONLY|MNT_UNION,dev);
  printf("MEIZU APFS: Meizu audio HAL volume (%s) mount=%d errno=%d; read-only union adds MeizuAudio.driver\n",dev,mounted,errno);
 }

 int bt_marker=open("/redwood/bt-volume",O_RDONLY,0);   /* D254: BlueTool override scripts, read-only union at /private/etc */
 if(bt_marker>=0){
  char idx[4]={'3',0,0,0};ssize_t got=read(bt_marker,idx,1);close(bt_marker);if(got!=1 || idx[0]<'1' || idx[0]>'9')idx[0]='3';
  char dev[16]="/dev/md1,v=0";dev[11]=idx[0];
  int mounted=mount("apfs","/private/etc",MNT_RDONLY|MNT_UNION,dev);
  printf("MEIZU APFS: Meizu BlueTool script volume (%s) mount=%d errno=%d; read-only union adds /etc/bluetool\n",dev,mounted,errno);
  {char m[96]="MEIZU BTV: mount=";size_t j=strlen(m);int e=mounted?errno:0;m[j++]=mounted?'F':'0';m[j++]=' ';m[j++]='e';m[j++]='=';m[j++]=(char)('0'+(e/100)%10);m[j++]=(char)('0'+(e/10)%10);m[j++]=(char)('0'+e%10);m[j]=0;klog(m);}
  {int sf=open("/etc/bluetool/fd079b298144a7deb4d7c87fef3eb474d8f0e7eb.boot.script",O_RDONLY,0);klog(sf>=0?"MEIZU BTV: script visible":"MEIZU BTV: script missing");if(sf>=0)close(sf);}
  }

 /* Network configuration: one service for en0 (the Wi-Fi module's interface) that gets its address by DHCP, so configd's IP configuration agent runs it. */
 {static const char prefs[]=
  "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<!DOCTYPE plist PUBLIC \"-//Apple//DTD PLIST 1.0//EN\" \"http://www.apple.com/DTDs/PropertyList-1.0.dtd\">\n<plist version=\"1.0\"><dict>"
  "<key>CurrentSet</key><string>/Sets/0</string>"
  "<key>NetworkServices</key><dict><key>00000000-0000-4000-8000-000000000001</key><dict>"
  "<key>IPv4</key><dict><key>ConfigMethod</key><string>DHCP</string></dict>"
    "<key>Interface</key><dict><key>DeviceName</key><string>en0</string><key>Hardware</key><string>AirPort</string><key>Type</key><string>Ethernet</string><key>UserDefinedName</key><string>Wi-Fi</string></dict>"
  "<key>UserDefinedName</key><string>Wi-Fi</string></dict></dict>"
  "<key>Sets</key><dict><key>0</key><dict><key>Network</key><dict><key>Global</key><dict><key>IPv4</key><dict><key>ServiceOrder</key><array><string>00000000-0000-4000-8000-000000000001</string></array></dict></dict>"
  "<key>Service</key><dict><key>00000000-0000-4000-8000-000000000001</key><dict><key>__LINK__</key><string>/NetworkServices/00000000-0000-4000-8000-000000000001</string></dict></dict></dict>"
  "<key>UserDefinedName</key><string>Automatic</string></dict></dict>"
  "<key>System</key><dict><key>Network</key><dict><key>HostNames</key><dict><key>LocalHostName</key><string>Meizu21</string></dict></dict><key>System</key><dict><key>ComputerName</key><string>Meizu 21</string></dict></dict>"
  "</dict></plist>\n";
  mkdir("/private/var/preferences",0755);chmod("/private/var/preferences",0755);chown("/private/var/preferences",0,0);
  mkdir("/private/var/preferences/SystemConfiguration",0755);
  /* Mark iOS Setup Assistant completed on disk (if absent) so SetupAssistant.framework / wifid
   * do not filter out non-managed known networks ("setup not completed") and persist known-networks.plist. */
  mkdir("/private/var/mobile/Library",0755);chown("/private/var/mobile/Library",501,501);
  mkdir("/private/var/mobile/Library/Preferences",0755);chown("/private/var/mobile/Library/Preferences",501,501);
  {static const char buddy[]=
   "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<!DOCTYPE plist PUBLIC \"-//Apple//DTD PLIST 1.0//EN\" \"http://www.apple.com/DTDs/PropertyList-1.0.dtd\">\n<plist version=\"1.0\"><dict>"
   "<key>SetupDone</key><true/><key>SetupFinishedAllSteps</key><true/>"
   "<key>SetupState</key><integer>10</integer><key>SetupVersion</key><integer>16</integer><key>SetupLastExit</key><integer>1</integer>"
   "</dict></plist>\n";
   int bf=open("/private/var/mobile/Library/Preferences/com.apple.purplebuddy.plist",O_WRONLY|O_CREAT|O_EXCL,0644);
   if(bf>=0){(void)write(bf,buddy,sizeof buddy-1);close(bf);chown("/private/var/mobile/Library/Preferences/com.apple.purplebuddy.plist",501,501);
    klog("MEIZU PERSIST: com.apple.purplebuddy.plist seeded (SetupDone=true for wifid)");}
   else klog("MEIZU PERSIST: com.apple.purplebuddy.plist kept");}
  /* D222: the Wi-Fi network service is written at boot. Waiting for wifid to create it failed in some boots (D221: no Setup service at all, so no DHCP, and
   * the Settings app aborted on the IP configuration page); its content is the one the system makes in a good boot. */
  {int pf=open("/private/var/preferences/SystemConfiguration/preferences.plist",O_WRONLY|O_CREAT|O_EXCL,0644);   /* D432: only when there is none; rewriting it every boot undid a manual DNS */
   if(pf>=0){ssize_t w=write(pf,prefs,sizeof prefs-1);close(pf);printf("MEIZU NET: D222 preferences.plist written (%ld bytes, Wi-Fi service, DHCP)\n",(long)w);}
   else printf("MEIZU NET: D222 preferences.plist not written, errno %d\n",errno);
   klog(pf>=0?"MEIZU PERSIST: D432 default network preferences written (there were none)":"MEIZU PERSIST: D432 network preferences kept");}
  /* D212: configd demotes the Wi-Fi IPv4 service when a coupled IPv6 service on another interface (utun) wins the election, which leaves no primary
   * service and so no DNS; switch the service coupling off (and IPMonitor verbose on) through its own control preferences */
  {static const char ipm[]=
   "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<!DOCTYPE plist PUBLIC \"-//Apple//DTD PLIST 1.0//EN\" \"http://www.apple.com/DTDs/PropertyList-1.0.dtd\">\n<plist version=\"1.0\"><dict>"
   "<key>DisableServiceCoupling</key><true/><key>Verbose</key><true/></dict></plist>\n";
   int fd=open("/private/var/preferences/SystemConfiguration/com.apple.IPMonitor.control.plist",O_WRONLY|O_CREAT|O_TRUNC,0644);
   if(fd>=0){ssize_t w=write(fd,ipm,sizeof ipm-1);close(fd);printf("MEIZU NET: IPMonitor control prefs written (%ld)\n",(long)w);}
   else printf("MEIZU NET: IPMonitor control prefs not written, errno %d\n",errno);}
 }   /* D206: no preferences.plist; the system makes its own Wi-Fi service */
 /* netprobe: from 50 s after boot, every 20 s (40 times), what the network looks like from user space goes to the kernel log */


 /* D432: sync every 10 s (a hard restart has no unmount), and when one of the files that keep saved networks changes, its size and
  * modification time to the kernel log. Nothing of their contents is read. */
 if(persistent==1 && fork()==0){
  static const char *const kept[4]={"/private/var/preferences/com.apple.wifi.known-networks.plist","/private/var/Keychains/keychain-2.db",
   "/private/var/Keychains/keychain-2.db-wal","/private/var/preferences/SystemConfiguration/preferences.plist"};
  static const char *const name[4]={"known-networks","keychain-db","keychain-wal","network-preferences"};
  long long seen[4]={-2,-2,-2,-2},when[4]={0,0,0,0};
  for(unsigned turn=0;;turn++){
   for(int k=0;k<4;k++){struct stat st;const int e=stat(kept[k],&st);const long long size=e?-1:(long long)st.st_size,at=e?0:(long long)st.st_mtimespec.tv_sec;
    if(size!=seen[k]||at!=when[k]){seen[k]=size;when[k]=at;char o[160];size_t j=0;
      #define D432_TEXT(s) for(const char *q=(s);*q&&j<sizeof o-1;)o[j++]=*q++
      #define D432_NUMBER(v) {long long x=(v);char d[24];int n=0;if(x<0){o[j++]='-';x=-x;}do{d[n++]=(char)('0'+x%10);x/=10;}while(x);while(n&&j<sizeof o-1)o[j++]=d[--n];}
      D432_TEXT("MEIZU PERSIST: D432 ");D432_TEXT(name[k]);D432_TEXT(" size ");D432_NUMBER(size);D432_TEXT(" mtime ");D432_NUMBER(at);D432_TEXT(" turn ");D432_NUMBER((long long)turn);o[j]=0;klog(o);}}
   (void)mini_syscall(36 /* SYS_sync */,0,0,0,0,0,0);usleep(5000000u);usleep(5000000u);
  }
 }
 /* D213: forward configd's own log (written to /private/var/tmp/configd.log) to the kernel log, only the lines about the IP election */
 if(fork()==0){
  off_t pos=0;unsigned long sent=0;
  for(;;){
   usleep(1000000);
   int fd=open("/private/var/tmp/configd.log",O_RDONLY,0);if(fd<0)continue;
   static char buf[16384];ssize_t n=pread(fd,buf,sizeof buf-1,pos);close(fd);
   if(n<=0)continue;
   ssize_t last=-1;for(ssize_t i=0;i<n;i++)if(buf[i]=='\n')last=i;
   if(last<0)continue;
   buf[last]=0;pos+=last+1;
   static const char *const kw[]={"IPv4","IPv6","candidate","primary","demot","rank","IPMonitor","en0","utun","DNS","dnsinfo",0};
   char *l=buf;
   while(l<buf+last+1){
    char *nx=l;while(*nx&&*nx!='\n')nx++;
    int more=(nx<buf+last);*nx=0;
    int hit=0;
    for(int k=0;kw[k]&&!hit;k++){size_t kl=strlen(kw[k]);for(char *q=l;*q&&!hit;q++)if(!strncmp(q,kw[k],kl))hit=1;}
    hit=1; /* D214: forward every configd line (the filter hid 'changed keys', 'service_order', candidate lists) */
    if(hit&&sent<900000){
     char o[270];const char *pre="MEIZU CONFIGD: ";size_t j=0;
     for(;pre[j];j++)o[j]=pre[j];
     for(size_t i=0;l[i]&&j<sizeof o-1;i++,j++)o[j]=l[i];
     o[j]=0;klog(o);sent+=j;}
    if(!more)break;
    l=nx+1;
   }
  }
 }
 /* D249: forward the Bluetooth daemons' stdout/stderr (their launchd jobs write /private/var/tmp/bluetoothd.log and BlueTool.log) to the kernel log */
 if(fork()==0){
  static const char *const files[6]={"/private/var/tmp/bluetoothd.log","/private/var/tmp/BlueTool.log","/private/var/tmp/backboardd.log","/private/var/tmp/mediaserverd.log","/private/var/tmp/splashboardd.log","/private/var/tmp/wifid.log"};   /* D427: wifid (why it leaves a joined network) */   /* D426: splashboardd (launch images) */
  static const char *const tags[6]={"MEIZU BTD: ","MEIZU BTT: ","MEIZU BBD: ","MEIZU MSD: ","MEIZU SPL: ","MEIZU WFD: "};
  off_t pos[6]={0,0,0,0,0,0};unsigned long sentf[6]={0,0,0,0,0,0};
  for(;;){
   usleep(500000);
   for(int f=0;f<6;f++){
    int fd=open(files[f],O_RDONLY,0);if(fd<0)continue;
    static char buf[16384];off_t fsz=lseek(fd,0,SEEK_END);if(fsz>=0&&fsz<pos[f]){pos[f]=0;sentf[f]=0;} /* D265: launchd truncates the log on every restart */ ssize_t n=pread(fd,buf,sizeof buf-1,pos[f]);close(fd);
    if(n<=0)continue;
    ssize_t last=-1;for(ssize_t i=0;i<n;i++)if(buf[i]=='\n')last=i;
    if(last<0)continue;
    buf[last]=0;pos[f]+=last+1;
    char *l=buf;
    while(l<buf+last+1){
     char *nx=l;while(*nx&&*nx!='\n')nx++;
     int more=(nx<buf+last);*nx=0;
     int want=1;
     if(f==5){static const char *const secret[]={"passw","passphrase","psk","pmk","secret","credential","wep key",0};   /* D427: such a line of wifid never leaves the phone (compared without case) */
      for(int k=0;secret[k]&&want;k++)for(char *q=l;*q&&want;q++){size_t i=0;while(secret[k][i]&&q[i]&&((q[i]>='A'&&q[i]<='Z'?q[i]+32:q[i])==secret[k][i]))i++;if(!secret[k][i])want=0;}}
     if(f==3){want=0;static const char *const kw[]={"BTAudio","luetooth","PlugIn","Plug-In","HAL","A2DP","tacl","tsco","BTServer",0};for(int k=0;kw[k]&&!want;k++){size_t kl=strlen(kw[k]);for(char *q=l;*q&&!want;q++)if(!strncmp(q,kw[k],kl))want=1;}}   /* D283 */
     if(f==2){want=0;static const char *const kw[]={"native-metal","linear","shadow","alias","importable","host","uppress","ancel","gnor","roximity","acklight","igitizer","isplay state","lank","ouchEvents",0};for(int k=0;kw[k]&&!want;k++){size_t kl=strlen(kw[k]);for(char *q=l;*q&&!want;q++)if(!strncmp(q,kw[k],kl))want=1;}}
     if(f==0){static const char *const noise[]={"statedump","[Stack.OBEX]","support for","[Server.LE.Scan]","[Server.Coex]","[Server.XPC]","XpcMBFramework","ResetEndpoint","Registering","Supporting","BT chip support",0};   /* D277: keep the budget for what happens after the stack is up */
      for(int k=0;noise[k]&&want;k++){size_t kl=strlen(noise[k]);for(char *q=l;*q&&want;q++)if(!strncmp(q,noise[k],kl))want=0;}}
     if(f==5&&want){int longline=0;for(char *q=l;*q&&!longline;q++)if(!strncmp(q,"PropertyList",12))longline=1;   /* D433: wifid's plist errors in full */
      if(longline){size_t len=0;while(l[len])len++;
       for(size_t at=0;at<len&&at<2000;at+=190){char o[230];size_t j=0;for(const char *p="MEIZU WFD+: ";*p;p++)o[j++]=*p;for(size_t i=at;i<len&&i<at+190;i++)o[j++]=l[i];o[j]=0;klog(o);}}}
     if(want && sentf[f]<(f==2?3000000ul:f==3?1500000ul:4000000ul)){
      char o[250];size_t j=0;for(;tags[f][j];j++)o[j]=tags[f][j];
      for(size_t i=0;l[i]&&j<sizeof o-1;i++,j++)o[j]=l[i];
      o[j]=0;klog(o);sentf[f]+=j;}
     if(!more)break;
     l=nx+1;
    }
   }
  }
 }
 {int np=-1; /* D208: netprobe off */
  if(np>=0){close(np);
   if(fork()==0){
    for(unsigned n=0;n<40;n++){
     usleep(n?20000000u:50000000u);
     pid_t c=fork();
     if(c==0){char *pa[]={"/redwood/bin/netprobe",0};char *pe[]={"PATH=/bin:/sbin:/usr/bin:/usr/sbin","HOME=/var/root",0};execve(pa[0],pa,pe);_exit(127);}
     if(c>0){int st=0;wait4(c,&st,0,0);}
    }
    _exit(0);
   }
  }}
 /* Wi-Fi: the original wpa_supplicant (native backend) runs as a child of this process under a small supervisor loop, because it must be (re)started
  * until the kernel Wi-Fi module has registered its control socket. The supervisor also forwards the supplicant's debug output, line by line, to the
  * kernel log (kern.meizu_ui_log), where the serial log shows it. It stays a child of process 1 after the exec of launchd below. */
 {int probe=open("/redwood/bin/wpa_supplicant",O_RDONLY,0);
  if(probe>=0){close(probe);
   /* the supplicant'"'"'s configuration is written to RAM here (nothing but a comment: profiles come from the control channel) and read back for the log */
   {static const char conf[]="# Meizu 21: wpa_supplicant profiles are added at run time through the Wi-Fi control channel\nap_scan=1\nfreq_list=2412 2417 2422 2427 2432 2437 2442 2447 2452 2457 2462 2467 2472 5180 5200 5220 5240 5745 5765 5785 5805 5825\n";
    int cf=open("/private/var/tmp/wpa.conf",O_WRONLY|O_CREAT|O_TRUNC,0600);int e1=cf<0?errno:0;long w=0;
    if(cf>=0){w=(long)write(cf,conf,sizeof conf-1);close(cf);}
    char rb[32];long r=-1;int e2=0;int rf=open("/private/var/tmp/wpa.conf",O_RDONLY,0);if(rf<0)e2=errno;else{r=(long)read(rf,rb,sizeof rb);if(r<0)e2=errno;close(rf);}
    char m[96]="SUP: config written ";size_t l=strlen(m);long vals[4]={w,e1,r,e2};const char *names[4]={" errno ","; read back "," errno ",""};
    m[l++]='0'+(char)(w>=0&&w<10?w:0);for(int q=0;q<4;q++){}
    (void)vals;(void)names;m[l]=0;klog(m);
    char m2[96]="SUP: wrote ";l=strlen(m2);long v=w;char d[12];int k=0;if(v<=0)d[k++]='0';while(v>0){d[k++]=(char)('0'+v%10);v/=10;}while(k>0)m2[l++]=d[--k];
    const char *t=" bytes, open errno ";for(int q=0;t[q];q++)m2[l++]=t[q];v=e1;k=0;if(v<=0)d[k++]='0';while(v>0){d[k++]=(char)('0'+v%10);v/=10;}while(k>0)m2[l++]=d[--k];
    t=", read back ";for(int q=0;t[q];q++)m2[l++]=t[q];v=r;k=0;if(v<=0)d[k++]='0';while(v>0){d[k++]=(char)('0'+v%10);v/=10;}while(k>0)m2[l++]=d[--k];
    t=" bytes, errno ";for(int q=0;t[q];q++)m2[l++]=t[q];v=e2;k=0;if(v<=0)d[k++]='0';while(v>0){d[k++]=(char)('0'+v%10);v/=10;}while(k>0)m2[l++]=d[--k];m2[l]=0;klog(m2);
    /* and the file on the boot volume, for comparison */
    int bf=open("/redwood/etc/wpa_supplicant.conf",O_RDONLY,0);int e3=bf<0?errno:0;long br=-1;if(bf>=0){br=(long)read(bf,rb,sizeof rb);close(bf);}
    char m3[96]="SUP: boot-volume conf open errno ";l=strlen(m3);v=e3;k=0;if(v<=0)d[k++]='0';while(v>0){d[k++]=(char)('0'+v%10);v/=10;}while(k>0)m3[l++]=d[--k];
    t=", read ";for(int q=0;t[q];q++)m3[l++]=t[q];v=br;k=0;if(v<=0)d[k++]='0';while(v>0){d[k++]=(char)('0'+v%10);v/=10;}while(k>0)m3[l++]=d[--k];m3[l]=0;klog(m3);}
   pid_t sup=fork();
   if(sup==0){
    for(unsigned round=0;;round++){
     int pp[2];if(pipe(pp)){usleep(5000000u);continue;}
     pid_t child=fork();
     if(child==0){
      dup2(pp[1],1);dup2(pp[1],2);close(pp[0]);close(pp[1]);
      char *wargv[]={"/redwood/bin/wpa_supplicant","-i","en0","-D","sheng","-c","/private/var/tmp/wpa.conf",0};
      char *wenv[]={"PATH=/bin:/sbin:/usr/bin:/usr/sbin","HOME=/var/root","DYLD_INSERT_LIBRARIES=/redwood/lib/libMeizuDesktopCompat.dylib",0};
      execve(wargv[0],wargv,wenv);_exit(errno&0x7f?errno&0x7f:127);
     }
     close(pp[1]);
     {char m[64]="SUP: wpa_supplicant launched, pid ";size_t l=strlen(m);long v=(long)child;char d[12];int k=0;if(v<=0){d[k++]='0';}while(v>0){d[k++]=(char)('0'+v%10);v/=10;}while(k>0)m[l++]=d[--k];m[l]=0;klog(m);}
     {char buf[200];size_t n=0;unsigned lines=0;char ch;
      while(read(pp[0],&ch,1)==1){
       if(ch=='\n'||n>=190){
        buf[n]=0;
        if(n&&lines<1500&&!has(buf,"assphrase")&&!has(buf,"psk")&&!has(buf,"PSK")){char o[220]="WPA: ";size_t l=5;for(size_t q=0;q<n;q++)o[l++]=buf[q];o[l]=0;klog(o);lines++;}
        n=0;if(ch!='\n'&&ch>=32)buf[n++]=ch;
       }else if(ch>=32)buf[n++]=ch;
      }}
     close(pp[0]);
     {int st=0;wait4(child,&st,0,0);char m[96]="SUP: wpa_supplicant exited, status ";size_t l=strlen(m);int ex=(st>>8)&0xff,sg=st&0x7f;char d[12];int k=0;int v=ex;if(!v)d[k++]='0';while(v>0){d[k++]=(char)('0'+v%10);v/=10;}while(k>0)m[l++]=d[--k];
      const char *t=" signal ";for(int q=0;t[q];q++)m[l++]=t[q];k=0;v=sg;if(!v)d[k++]='0';while(v>0){d[k++]=(char)('0'+v%10);v/=10;}while(k>0)m[l++]=d[--k];m[l]=0;klog(m);}
     usleep(round<12?5000000u:20000000u);
    }
   }
  }}
 char *launch_argv[]={"/sbin/launchd",0};
 int ev=0;int er=sysctlbyname("kern.meizu_ui_event",0,0,&ev,sizeof(ev));printf("MEIZU UI: event probe=%d errno=%d\n",er,errno);
 printf("MEIZU APFS: exec Apple launchd.darwin\n");
 char *launch_env[]={"PATH=/bin:/sbin:/usr/bin:/usr/sbin","HOME=/var/mobile","TERM=dumb","CA_DISABLE_FRAMEBUFFER_COMPRESSION=1",0};
 execve("/sbin/launchd.darwin",launch_argv,launch_env);
 printf("MEIZU APFS: Apple launchd exec failed errno=%d\n",errno);
halt:for(;;)usleep(1000000);return 1;
}
