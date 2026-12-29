#!/usr/bin/env python3
"""Production mute ownership/IRQ/mode tables with register and spinlock doubles.
No hardware or physical scanout claims. --baseline REGREV checks older register code.
"""
from pathlib import Path
import argparse,re,subprocess,tempfile

def function(s,marker):
    a=s.index(marker);i=s.index('{',a);depth=1;i+=1
    while depth:
        depth+=(s[i]=='{')-(s[i]=='}');i+=1
    return s[a:i]

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--root',type=Path,default=Path.cwd());ap.add_argument('--baseline');ap.add_argument('--negative-controls',action='store_true');args=ap.parse_args()
    root=args.root;rel='drivers/amlogic/media/vout/hdmitx/hdmi_tx_20/'
    def read(name,baseline=False):
        if args.baseline and baseline:return subprocess.check_output(['git','show',args.baseline+':'+rel+name],cwd=root,text=True)
        return (root/rel/name).read_text()
    enc=read('hw/enc_cfg_hw.c',True);hw=read('hw/hdmi_tx_hw.c',True)
    enc=enc[enc.index('#define MREG_END_MARKER'):]
    mute=hw[hw.index('\tcase CONF_VIDEO_MUTE_OP:'):hw.index('\tcase CONF_CLR_AVI_PACKET:')]
    avi=hw[hw.index('\tcase CONF_CLR_DV_VS10_SIG:'):hw.index('\tcase CONF_CT_MODE:')]
    vinfo=(root/'include/linux/amlogic/media/vout/vinfo.h').read_text()
    irq=function(hw,'static irqreturn_t vsync_intr_handler(')
    ownership=read('hdmi_tx_video_mute.h').replace('#include <linux/spinlock.h>','')
    regs=sorted(set(re.findall(r'\bP_[A-Z0-9_]+\b',enc+mute)))
    vics=sorted(set(re.findall(r'\bHDMIV?_[A-Za-z0-9_]+\b',enc)))
    pre=r'''
#include <assert.h>
#include <stdio.h>
#include <stdbool.h>
#include <stddef.h>
#include <sys/types.h>
#include <pthread.h>
#include <errno.h>
#include <string.h>
#define ARRAY_SIZE(x) (sizeof(x)/sizeof((x)[0]))
#define pr_info(...) ((void)0)
#define MESON_CPU_ID_SC2 100
#define VIDEO_NONE_OP 0
#define VIDEO_MUTE 1
#define VIDEO_UNMUTE 2
#define CONF_VIDEO_MUTE_OP 0
#define IRQ_HANDLED 1
typedef int irqreturn_t;
#define xchg(p,v) __atomic_exchange_n(p,v,__ATOMIC_SEQ_CST)
#define READ_ONCE(p) __atomic_load_n(&(p),__ATOMIC_SEQ_CST)
#define PAGE_SIZE 4096
#define WRITE_ONCE(p,v) __atomic_store_n(&(p),v,__ATOMIC_SEQ_CST)
static __thread int lock_depth;static bool check_selector_lock;
#define DEFINE_SPINLOCK(n) pthread_mutex_t n=PTHREAD_MUTEX_INITIALIZER
#define spin_lock_irqsave(p,f) do { (f)=0; assert(pthread_mutex_lock(p)==0); ++lock_depth; } while(0)
#define spin_unlock_irqrestore(p,f) do { (void)(f); --lock_depth; assert(pthread_mutex_unlock(p)==0); } while(0)
typedef struct {int counter;} atomic_t;
#define atomic_read(p) __atomic_load_n(&(p)->counter,__ATOMIC_SEQ_CST)
#define atomic_inc(p) __atomic_add_fetch(&(p)->counter,1,__ATOMIC_SEQ_CST)
#define atomic_dec(p) __atomic_sub_fetch(&(p)->counter,1,__ATOMIC_SEQ_CST)
struct device {};struct device_attribute {};
'''
    pre+='enum {'+','.join(regs)+'};\nenum hdmi_vic {'+','.join(vics)+'};\n'
    pre+=r'''
#include <stdint.h>
'''+vinfo[vinfo.index('enum eotf_type {'):vinfo.index('struct cuva_hdr_vsif_para {')]+r'''
enum hdmi_tf_type { HDMI_NONE, HDMI_HDR_SDR };
enum { CONF_AVI_RGBYCC_INDIC=10, CONF_AVI_Q01, CONF_AVI_YQ01, CONF_AVI_BT2020,
 COLORSPACE_RGB444, COLORSPACE_YUV422, COLORSPACE_YUV444, RGB_RANGE_DEFAULT,
 RGB_RANGE_LIM, RGB_RANGE_FUL, YCC_RANGE_LIM, YCC_RANGE_FUL, HDMI_PACKET_DRM,
 HDMI_PACKET_VEND, SET_AVI_BT2020, CLR_AVI_BT2020, SET_AVI_NO_CM, C_BT709, T_BT709,
 MESON_CPU_ID_GXL };
enum { CONF_CLR_DV_VS10_SIG=30, HDMITX_DWC_FC_AVICONF0, HDMITX_DWC_FC_AVICONF2,
 HDMITX_DWC_FC_AVICONF3, HDMITX_DWC_FC_VSDPAYLOAD0 };
#define DOVI_IEEEOUI DV_IEEE_OUI
#define GET_IEEEOUI() DV_IEEE_OUI
static unsigned avi_space,avi_range;
static void hdmitx_set_reg_bits(unsigned reg,unsigned val,unsigned start,unsigned len){
 if(reg==HDMITX_DWC_FC_AVICONF0&&start==0)avi_space=val;
 if(reg==HDMITX_DWC_FC_AVICONF2&&start==2)avi_range=val;
}
#define hdmi_debug() ((void)0)
#define hdmitx_get_cur_hdr_st() HDMI_NONE
#define hdmitx_fit_dv_tunnel(h,t) (t)
#define hdmitx_queue_dv_reconnect(h) ((void)0)
#define schedule_work(w) ((void)0)
#define update_current_para(h) ((void)0)
#define dovi_tv_led_no_colorimetry false
#define dovi_tv_led_bt2020 false
static unsigned hdr_status_pos,hsty_vsif_config_loc,hsty_vsif_config_num;
static struct vsif_debug_save {struct dv_vsif_para data;int type,tunnel_mode,signal_sdr;}
 vsif_debug_info,hsty_vsif_config_data[8];
static struct {unsigned cs;} output={COLORSPACE_YUV444};
static void packet(int id, unsigned char *body, unsigned char *header){}
struct reg_s {unsigned reg,val;};
struct video_param {enum hdmi_vic VIC;};
struct hdmitx_dev {struct video_param* cur_video_param; int flag_3dfp,bist_lock,chip_type,hdmi_init;
 pthread_mutex_t edid_spinlock;
 int ready, cur_VIC, hdmi_current_signal_sdr, hdr_transfer_feature, hdr_color_feature, colormetry, dv_src_feature;
 enum eotf_type hdmi_current_eotf_type;
 enum mode_type hdmi_current_tunnel_mode;
 struct {struct {int ieeeoui,ver,length,low_latency;} dv_info; int colorimetry_data;} rxcap;
 typeof(output) *para;
 unsigned char vid_mute_op; atomic_t kref_video_mute;
 struct {int (*cntlconfig)(struct hdmitx_dev*,unsigned,unsigned);typeof(packet) *setpacket;} hwop;};
static unsigned regfile[2048];static bool forbid_normal;
static unsigned writes;
static bool repaint_only;
static void hd_write_reg(unsigned reg,unsigned val){
 if(repaint_only){
  assert(reg==P_VENC_VIDEO_TST_CB||reg==P_VENC_VIDEO_TST_CR);
  assert(lock_depth>0);
  ++writes;
 }
 assert(reg<2048);
 if(check_selector_lock && reg==P_ENCP_VIDEO_MODE_ADV)assert(lock_depth>0);
 if(forbid_normal&&reg==P_ENCP_VIDEO_MODE_ADV)assert(!(val&8));
 regfile[reg]=val;
}
static void hd_set_reg_bits(unsigned reg,unsigned val,unsigned start,unsigned len){
 unsigned mask=((1u<<len)-1)<<start;hd_write_reg(reg,(regfile[reg]&~mask)|((val<<start)&mask));}
'''
    source=pre+enc+r'''
static bool inject_request;
static int configure(struct hdmitx_dev* hdev,unsigned cmd,unsigned argv){unsigned ieee_code;switch(cmd){
'''+mute+avi+r'''}
 if(inject_request){inject_request=false;WRITE_ONCE(hdev->vid_mute_op,VIDEO_UNMUTE);}
 return 0;}
'''+irq+ownership+'\nstatic struct hdmitx_dev hdmitx_device;\n'
    tests=r'''
static void drain(void){vsync_intr_handler(0,&hdmitx_device);}
static bool muted(void){return !(regfile[P_ENCP_VIDEO_MODE_ADV]&8)&&regfile[P_VENC_VIDEO_TST_EN]==1;}
static void user(bool on){assert(store_vid_mute(NULL,NULL,on?"1":"0",1)==1);drain();}
static void kodi(bool on){assert(store_vid_mute_kodi(NULL,NULL,on?"1":"0",1)==1);drain();}
static void internal(bool on){hdmitx_video_mute_op(on?0:1);drain();}
static void reset(void){
 hdmitx_device=(struct hdmitx_dev){.hwop={configure,packet},.hdmi_init=1,.ready=1,
 .chip_type=MESON_CPU_ID_GXL,.para=&output,.edid_spinlock=PTHREAD_MUTEX_INITIALIZER,
 .rxcap.dv_info={.ieeeoui=DV_IEEE_OUI,.ver=2}};
 internal(false);kodi(false);assert(!muted());
}
static void* add_users(void* unused){for(int i=0;i<10000;i++)store_vid_mute(NULL,NULL,"1",1);return NULL;}
static void* remove_users(void* unused){for(int i=0;i<10000;i++)store_vid_mute(NULL,NULL,"0",1);return NULL;}
static void test_owners(void){
 reset();user(true);internal(true);internal(false);assert(muted());
 user(true);user(false);assert(muted());user(false);assert(!muted());
 internal(true);user(true);user(false);assert(muted());internal(false);assert(!muted());
 user(false);assert(atomic_read(&hdmitx_device.kref_video_mute)==0);
 assert(store_vid_mute(NULL,NULL,"x",1)==1);assert(store_vid_mute(NULL,NULL,"",0)==0);
 pthread_t a,b;pthread_create(&a,NULL,add_users,NULL);pthread_create(&b,NULL,add_users,NULL);
 pthread_join(a,NULL);pthread_join(b,NULL);assert(atomic_read(&hdmitx_device.kref_video_mute)==20000);drain();assert(muted());
 pthread_create(&a,NULL,remove_users,NULL);pthread_create(&b,NULL,remove_users,NULL);
 pthread_join(a,NULL);pthread_join(b,NULL);assert(atomic_read(&hdmitx_device.kref_video_mute)==0);drain();assert(!muted());
}
static void test_kodi_slot(void){
 char buf[PAGE_SIZE];reset();
 kodi(true);assert(muted());assert(atomic_read(&hdmitx_device.kref_video_mute)==0);
 kodi(true);assert(show_vid_mute_kodi(NULL,NULL,buf)==2 && !strcmp(buf,"1\n"));
 kodi(false);assert(!muted()); // repeated true is not a second reference
 kodi(true);user(true);user(true);internal(true);
 kodi(false);assert(muted()&&atomic_read(&hdmitx_device.kref_video_mute)==2);
 internal(false);assert(muted());user(false);assert(muted());user(false);assert(!muted());
 kodi(true);internal(true);kodi(false);assert(muted());internal(false);assert(!muted());
 kodi(true);internal(true);internal(false);assert(muted());
 user(true);user(false);assert(muted());
 kodi(false);assert(!muted()); // a new process can clear only its predecessor's slot
 assert(store_vid_mute_kodi(NULL,NULL,"1\n",2)==2);drain();assert(muted());
 for(unsigned i=0;i<4;i++) {
  const char* bad[]={"", "x", "10", "1\n0"};
  assert(store_vid_mute_kodi(NULL,NULL,bad[i],strlen(bad[i]))==-EINVAL);drain();assert(muted());
 }
 kodi(false);assert(show_vid_mute_kodi(NULL,NULL,buf)==2 && !strcmp(buf,"0\n"));
}
static void* toggle_mute(void* unused){for(int i=0;i<10000;i++)configure(&hdmitx_device,CONF_VIDEO_MUTE_OP,i%2?VIDEO_MUTE:VIDEO_UNMUTE);return NULL;}
static void* write_selector(void* unused){struct reg_s r={P_ENCP_VIDEO_MODE_ADV,0x18};for(int i=0;i<10000;i++)setreg(&r);return NULL;}
static void test_selector_race(void){
 reset();pthread_t a,b;check_selector_lock=true;
 pthread_create(&a,NULL,toggle_mute,NULL);pthread_create(&b,NULL,write_selector,NULL);
 pthread_join(a,NULL);pthread_join(b,NULL);check_selector_lock=false;
 assert(muted());configure(&hdmitx_device,CONF_VIDEO_MUTE_OP,VIDEO_UNMUTE);assert(!muted());
}
static void test_mode(enum hdmi_vic mode, bool framepacking){
 reset();struct video_param param={mode};hdmitx_device.cur_video_param=&param;hdmitx_device.flag_3dfp=framepacking;
 set_vmode_enc_hw(&hdmitx_device);user(true);assert(muted());
 forbid_normal=true;set_vmode_enc_hw(&hdmitx_device);forbid_normal=false;assert(muted());
 drain();assert(muted());user(false);assert(!muted());
 set_vmode_enc_hw(&hdmitx_device);assert(regfile[P_ENCP_VIDEO_MODE_ADV]&8);
 hdmitx_device.bist_lock=1;set_vmode_enc_hw(&hdmitx_device);assert(!(regfile[P_ENCP_VIDEO_MODE_ADV]&8));
 hdmitx_device.bist_lock=0;set_vmode_enc_hw(&hdmitx_device);assert(regfile[P_ENCP_VIDEO_MODE_ADV]&8);
}
static void black(unsigned chroma){
 assert(muted() && regfile[P_VENC_VIDEO_TST_MDSEL]==0 && regfile[P_VENC_VIDEO_TST_Y]==0);
 assert(regfile[P_VENC_VIDEO_TST_CB]==chroma && regfile[P_VENC_VIDEO_TST_CR]==chroma);
}
static void signal(enum eotf_type type,enum mode_type tunnel,bool sdr,unsigned expected_writes){
 writes=0;repaint_only=true;
 hdmitx_set_vsif_pkt(type,tunnel,NULL,sdr);
 repaint_only=false;assert(writes==expected_writes);
}
static void test_dv(enum hdmi_vic start, int version){
 reset();
 struct video_param param={start};
 hdmitx_device.cur_video_param=&param;
 hdmitx_device.rxcap.dv_info.ver=version;
 set_vmode_enc_hw(&hdmitx_device);
 kodi(true);black(0x200);
 hdmitx_device.ready=0;signal(EOTF_T_DOLBYVISION,RGB_8BIT,false,0);
 hdmitx_device.ready=1;hdmitx_device.bist_lock=1;signal(EOTF_T_DOLBYVISION,RGB_8BIT,false,0);
 hdmitx_device.bist_lock=0;signal(EOTF_T_DV_AHEAD,RGB_8BIT,false,0);black(0x200);
 hdmitx_set_vsif_pkt(EOTF_T_DOLBYVISION,RGB_8BIT,NULL,false);
 assert(avi_space==COLORSPACE_RGB444&&avi_range==RGB_RANGE_FUL);black(0);
 signal(EOTF_T_DOLBYVISION,RGB_8BIT,false,0);
 param.VIC=HDMI_3840x2160p24_16x9;
 forbid_normal=true;set_vmode_enc_hw(&hdmitx_device);forbid_normal=false;black(0);
 reset_avi(&hdmitx_device);black(0x200);
 signal(EOTF_T_DOLBYVISION,RGB_8BIT,false,2);black(0);
 internal(true);kodi(false);black(0);
 signal(EOTF_T_NULL,YUV422_BIT12,false,0);black(0);
 signal(EOTF_T_NULL,YUV422_BIT12,true,2);black(0x200);
 internal(false);assert(!muted());
 signal(EOTF_T_DOLBYVISION,RGB_8BIT,false,0);
 user(true);black(0);
 signal(EOTF_T_DOLBYVISION,YUV422_BIT12,false,2);black(0x200);
 signal(EOTF_T_DOLBYVISION,RGB_8BIT,false,2);
 // HDR restoration may bypass the SDR VSIF and leave stale DV fields.
 configure(&hdmitx_device,CONF_CLR_DV_VS10_SIG,0);black(0x200);
 if(version==2){
  for(int mode=0;mode<3;mode++){
   enum mode_type ll[]={YUV422_BIT12,RGB_10_12BIT,YUV444_10_12BIT};
   signal(EOTF_T_DOLBYVISION,RGB_8BIT,false,2);
   signal(EOTF_T_LL_MODE,ll[mode],false,2);black(0x200);
   if(mode==1)assert(avi_space==COLORSPACE_RGB444&&avi_range==RGB_RANGE_LIM);
  }
 }
 hdmitx_device.vid_mute_op=VIDEO_UNMUTE;
 signal(EOTF_T_DOLBYVISION,RGB_8BIT,false,2);
 assert(hdmitx_device.vid_mute_op==VIDEO_UNMUTE);
 user(false);assert(!muted());
 signal(EOTF_T_NULL,YUV422_BIT12,true,0);
}
int main(void){
 test_owners();test_kodi_slot();
 @MODES@
 test_dv(HDMI_1920x1080p60_16x9,0);
 test_dv(HDMI_3840x2160p60_16x9,2);
 test_selector_race();
 reset();hdmitx_device.vid_mute_op=VIDEO_MUTE;inject_request=true;drain();
 assert(hdmitx_device.vid_mute_op==VIDEO_UNMUTE);drain();assert(!muted());
 puts("PASS: DV blackout transitions, complete production mode tables, mute/IRQ ordering, HDR/userspace/Kodi ownership, restart recovery and concurrent references");
}
'''
    # Exercise every progressive encoder table through its actual VIC selection.
    modes=re.findall(r'\{(HDMI_[A-Za-z0-9_]+), tvregs_',enc)
    tests=tests.replace('@MODES@','\n'.join('test_mode('+v+',false);' for v in sorted(set(modes)) if 'p' in v)+'\n'+ '\n'.join('test_mode('+v+',true);' for v in re.findall(r'\{(HDMI_[A-Za-z0-9_]+), tvregs_', enc[enc.index('static struct vic_tvregs_set tvregsTab_3dfp'):enc.index('static inline void setreg')])) )
    def run(src,fail=False):
        with tempfile.TemporaryDirectory(prefix='hdmitx-mute-') as tmp:
            p=Path(tmp);(p/'test.c').write_text(src)
            subprocess.run(['cc','-std=gnu99','-Wall','-Wextra','-Werror','-Wno-sign-compare','-Wno-unused-parameter','-pthread','-fsanitize=undefined','-fno-sanitize-recover=all',str(p/'test.c'),'-o',str(p/'test')],check=True)
            r=subprocess.run([str(p/'test')],capture_output=True,text=True)
            if fail:assert r.returncode!=0,r.stdout
            else:assert r.returncode==0,r.stdout+r.stderr;print(r.stdout.strip())
    for main in ['hdmi_tx_main.c','hdmi_tx_main_drm.c']:
        s=read(main)
        vsif=function(s,'void hdmitx_set_vsif_pkt(enum eotf_type type,'+(' ' if 'drm' in main else '\n'))
        # The driver keeps two debug-only static variables.
        vsif=vsif.replace('hdmi_debug();','hdmi_debug(); (void)ltype; (void)ltmode;')
        # Keep the pre-fix register and selector baselines executable too.
        reset=hw.split('hdmitx_wr_reg(HDMITX_DWC_CSC_CFG, data32);',1)[1].split('hdmitx_csc_config(',1)[0]
        events=vsif+'\nstatic void reset_avi(struct hdmitx_dev* hdev){'+reset+'}\n'
        full=source+events+function(s,'void hdmitx_video_mute_op(')+function(s,'static ssize_t store_vid_mute(')+function(s,'static ssize_t store_vid_mute_kodi(')+function(s,'static ssize_t show_vid_mute_kodi(')+tests
        print(main,flush=True);run(full)
        if args.negative_controls:
            unlocked=full.replace('spin_lock_irqsave(&video_mute_lock, flags);','flags=0;').replace('spin_unlock_irqrestore(&video_mute_lock, flags);','(void)flags;')
            # Keep the declaration used; no synchronization remains in production paths.
            unlocked=unlocked.replace('static DEFINE_SPINLOCK(video_mute_lock);','')
            run(unlocked,True);print('REJECTED: unserialized selector',flush=True)
            for label,old,new in [
                ('YCC black in RGB8','video_mute_rgb ? 0 : 0x200','0x200'),
                ('RGB black in YCC','video_mute_rgb ? 0 : 0x200','0'),
                ('ignore AVI reset',events,'\n'+vsif+'\nstatic void reset_avi(struct hdmitx_dev* hdev){}\n'),
                ('stale held colour','if (video_mute_applied)\n\t\t\tvideo_mute_chroma_locked();',''),
                ('write when unmuted','if (video_mute_applied)\n\t\t\tvideo_mute_chroma_locked();','video_mute_chroma_locked();'),
                ('ignore Kodi owner','video_mute_internal || video_mute_kodi ||','video_mute_internal ||'),
                ('Kodi reset releases HDR','WRITE_ONCE(video_mute_kodi, mute);','WRITE_ONCE(video_mute_kodi, mute); if(!mute) video_mute_internal=false;'),
                ('Kodi reset drains others','WRITE_ONCE(video_mute_kodi, mute);','WRITE_ONCE(video_mute_kodi, mute); if(!mute) hdev->kref_video_mute.counter=0;'),
                ('Kodi writes refcounted','WRITE_ONCE(video_mute_kodi, mute);','WRITE_ONCE(video_mute_kodi, mute); if(mute) atomic_inc(&hdev->kref_video_mute);'),
                ('overwrite selector','value &= ~(1U << 3);','value |= (1U << 3);'),
                ('HDR overrides userspace','video_mute_internal || video_mute_kodi ||\n\t\tatomic_read(&hdev->kref_video_mute) > 0','video_mute_internal'),
                ('userspace overrides HDR','video_mute_internal || video_mute_kodi ||\n\t\tatomic_read(&hdev->kref_video_mute) > 0','atomic_read(&hdev->kref_video_mute) > 0'),
                ('allow underflow','else if (atomic_read(&hdev->kref_video_mute) > 0)','else'),
                ('lose IRQ request','hdev->hwop.cntlconfig(hdev, CONF_VIDEO_MUTE_OP, mute_op);','{ hdev->hwop.cntlconfig(hdev, CONF_VIDEO_MUTE_OP, mute_op); hdev->vid_mute_op=VIDEO_NONE_OP; }')]:
                assert old in full,label
                run(full.replace(old,new),True);print('REJECTED:',label,flush=True)
if __name__=='__main__':main()
