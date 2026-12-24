#!/usr/bin/env python3
"""Exercise the actual G12 mode, encoder, reset and PHY code on a register recorder.

PLL, DDC, format lookup and unrelated controller setup are stubbed. Only
software ordering is tested. No physical timing or receiver behavior is inferred.
"""
from pathlib import Path
import os
import re
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
hw = root / 'drivers/amlogic/media/vout/hdmitx/hdmi_tx_20/hw'
inc = root / 'include/linux/amlogic/media/vout/hdmi_tx'
tx = (hw / 'hdmi_tx_hw.c').read_text()
phy = (hw / 'hw_g12a.c').read_text()
enc = (hw / 'enc_cfg_hw.c').read_text()
common = (inc / 'hdmi_common.h').read_text()


def section(source, first, after):
    start = source.index(first)
    return source[start:source.index(after, start)]


types = section(common, '#define HDMITX_VIC420_OFFSET', '/* Refer to http')
types += section(common, 'enum hdmi_vic {', 'enum hdmi_color_range')
types += '\n'.join(re.findall('^#define MESON_CPU_ID_.*',
                              (inc / 'hdmi_tx_module.h').read_text(), re.M)) + '\n'
code = enc[enc.index('#define MREG_END_MARKER'):]
code += section(phy, 'static unsigned int g12_phy_array', '\n}\n') + '\n}\n'
code += section(tx, 'static void hdmi_phy_suspend(void)\n{', 'static void hdmi_phy_wakeup')
code += section(tx, 'static unsigned long modulo(', 'void phy_pll_off(')
code += section(tx, 'static void set_phy_by_mode(unsigned int mode)\n{',
                'static void set_tmds_clk_div40(')
code += section(tx, 'static void hdmitx_set_scdc(', 'enum hdmi_tf_type hdmitx_get_cur_hdr_st')
# Use the reset tail verbatim, including the final encoder write if present.
code += 'static void hdmitx_set_hw(struct hdmitx_dev *hdev) { unsigned data32;\n'
code += section(tx, '/* Reset pulse */', '} /* config_hdmi20_tx */') + '}\n'

fixture = r"""
#include <assert.h>
#include <stdio.h>
#include <stdbool.h>
#include <string.h>
#define ARRAY_SIZE(x) (sizeof(x)/sizeof((x)[0]))
#define DEFINE_SPINLOCK(x) int x
#define spin_lock_irqsave(x,f) do { (f)=0; (void)(x); } while (0)
#define spin_unlock_irqrestore(x,f) ((void)(f))
#define pr_info(...) ((void)0)
#define VIDEO_MUTE 1
#define VIDEO_UNMUTE 2
#define HSYNC_POLARITY 1
#define VSYNC_POLARITY 1
#define TX_INPUT_COLOR_FORMAT COLORSPACE_YUV444
struct reg_s {unsigned reg,val;};
struct hdmi_format_para {int cs,cd,tmds_clk_div40; struct hdmi_cea_timing timing;};
struct hdmitx_vidpara {int VIC,color_depth;};
struct hdmitx_dev {
    int chip_type,phy_idx,cur_VIC,div40,flag_3dfp,flag_3dtb,flag_3dss,bist_lock;
    struct hdmitx_vidpara *cur_video_param;
    struct hdmi_format_para *para;
};
static struct hdmitx_dev dev;
static struct hdmitx_dev *get_hdmitx_device(void) {return &dev;}
#define hdmi_get_fmt_paras(v) dev.para
#define is_hdmi4k_420(v) ((v)>=256 && (v)<512)
static unsigned regs[REG_COUNT], driven, pulses, ip_done, reset, connected, scdc;
static unsigned phy_order, cases;
static bool g12b, is3d;
static unsigned mux;

static void hd_write_reg(unsigned r, unsigned v)
{
    assert(r<REG_COUNT);
    if (r==P_VPU_HDMI_SETTING && (v&3)) {
        if (g12b) {
            assert(ip_done && !connected && (v&3)==mux);
            assert(!regs[P_ENCP_VIDEO_EN] && !regs[P_ENCI_VIDEO_EN]);
        }
        connected++;
    }
    if (r==P_ENCP_VIDEO_EN && v && g12b)
        assert(ip_done && connected && mux==2);
    if (r==HDMITX_DWC_MC_SWRSTZREQ && !v) {
        assert(!reset++ && scdc==1);
        if (g12b)
            assert(!connected && !(regs[P_VPU_HDMI_SETTING]&3) && !driven);
        else
            assert(connected && driven==!is3d);
    }
    if (r==HDMITX_DWC_MC_CLKDIS && !v) {
        assert(reset==1 && regs[HDMITX_DWC_MC_SWRSTZREQ]);
        ip_done++;
    }
    if (r==P_HHI_HDMI_PHY_CNTL0 && v) {
        assert(!driven++ && !is3d && pulses==3);
        assert(ip_done==g12b && (regs[P_VPU_HDMI_SETTING]&3)==mux);
        if (g12b) {
            assert(regs[mux==2 ? P_ENCP_VIDEO_EN : P_ENCI_VIDEO_EN]);
            assert(regs[P_HHI_HDMI_PHY_CNTL5]==(dev.div40 ? 0x80b : 3));
        }
    }
    if (pulses==3) {
        if (r==P_HHI_HDMI_PHY_CNTL0) phy_order=phy_order*10+1;
        if (r==P_HHI_HDMI_PHY_CNTL3) phy_order=phy_order*10+3;
        if (r==P_HHI_HDMI_PHY_CNTL5) phy_order=phy_order*10+5;
    }
    regs[r]=v;
}
#define hdmitx_wr_reg hd_write_reg
#define hd_read_reg(r) regs[(r)]
#define hdmitx_rd_reg hd_read_reg
#define hdmitx_rd_check_reg(...) ((void)0)
static void hd_set_reg_bits(unsigned r,unsigned v,unsigned s,unsigned n)
{
    unsigned mask=((1u<<n)-1)<<s;
    if(r==P_HHI_HDMI_PHY_CNTL1 && s==0 && v==15) pulses++;
    hd_write_reg(r,(regs[r]&~mask)|((v<<s)&mask));
}
static void check_scdc(void)
{
    assert(!scdc++);
    if (g12b) {
        assert(!regs[P_ENCP_VIDEO_EN] && !regs[P_ENCI_VIDEO_EN]);
        assert(!(regs[P_VPU_HDMI_SETTING]&3));
        if (!is3d) assert(!regs[P_HHI_HDMI_PHY_CNTL0]);
    }
}
#define usleep_range(a,b) ((void)0)
#define mdelay(n) ((void)0)
#define msleep(n) ((void)0)
#define hdmitx_edid_VIC_support(v) ((v)!=0)
#define hdmitx_set_pll(h) assert(scdc==1)
#define set_tmds_clk_div40(x) ((void)0)
#define scdc_config(h) check_scdc()
#define set_phy_by_mode_gxl(x) assert(0)
#define set_phy_by_mode_gxbb(x) assert(0)
#define set_phy_by_mode_sc2(x) assert(0)
#define set_phy_by_mode_sm1(x) assert(0)
#define set_phy_by_mode_tm2(x) assert(0)
static void hdmitx_set_hw(struct hdmitx_dev *hdev);
"""
tests = r"""
static void run(int chip, int vic, int flags, int cs, int cd, int idx, bool direct)
{
    struct hdmi_format_para p={.cs=cs,.cd=cd,
        .timing={.h_active=1920,.h_front=88,.h_sync=44,.h_back=148,
                 .v_active=1080,.v_total=1125,.v_front=4,.v_sync=5,.v_back=36}};
    struct hdmitx_vidpara v={vic,cd};
    dev=(struct hdmitx_dev){.chip_type=chip,.phy_idx=idx,.flag_3dfp=flags&1,
        .flag_3dtb=flags&2,.flag_3dss=flags&4,.cur_video_param=&v,.para=&p};
    memset(regs,0,sizeof(regs));
    driven=pulses=ip_done=reset=connected=scdc=phy_order=0;
    g12b=chip==MESON_CPU_ID_G12B;
    is3d=flags!=0;
    mux=(vic==6 || vic==7 || vic==21 || vic==22 ||
         vic==HDMI_480i60_16x9_rpt || vic==HDMI_576i50_16x9_rpt) ? 1 : 2;
    regs[P_ENCP_VIDEO_EN]=1;
    regs[P_VPU_HDMI_SETTING]=2;
    regs[P_HHI_HDMI_PHY_CNTL0]=0x37eb76d4;
    if (!direct) hdmi_phy_suspend();
    assert(hdmitx_set_dispmode(&dev)==0);
    assert(ip_done==1 && driven==!flags && pulses==(flags ? 0 : 3));
    assert((regs[P_VPU_HDMI_SETTING]&3)==mux);
    if (!flags) {
        assert(phy_order==(g12b ? 513 : 135));
        assert(regs[P_HHI_HDMI_PHY_CNTL3]==0x2ab0ff3b);
        assert(regs[P_HHI_HDMI_PHY_CNTL5]==(dev.div40 ? 0x80b : 3));
        if (vic==97 && cs==COLORSPACE_YUV422)
            assert(regs[P_HHI_HDMI_PHY_CNTL0]==g12_phy_array[idx]);
        if (vic==94 && cs==COLORSPACE_YUV422)
            assert(regs[P_HHI_HDMI_PHY_CNTL0]==0x33eb6272);
    }
    cases++;
}
int main(void)
{
    for (int chip=MESON_CPU_ID_G12A;chip<=MESON_CPU_ID_G12B;chip++) {
        for (size_t i=0;i<ARRAY_SIZE(tvregsTab);i++)
            run(chip,tvregsTab[i].vic,0,COLORSPACE_YUV422,COLORDEPTH_36B,0,false);
        for (size_t i=0;i<ARRAY_SIZE(tvregsTab_3dfp);i++)
            run(chip,tvregsTab_3dfp[i].vic,1,COLORSPACE_YUV422,COLORDEPTH_24B,0,false);
        for (int flags=2;flags<=4;flags+=2)
            run(chip,HDMI_1080p60,flags,1,4,0,false);
        for (int idx=0;idx<3;idx++)
            for (int vic=94;vic<=97;vic+=3)
                for (int cs=0;cs<4;cs++)
                    for (int cd=4;cd<=6;cd++)
                        run(chip,vic,0,cs,cd,idx,true);
        struct hdmitx_vidpara bad={0};
        dev.cur_video_param=&bad;
        scdc=0;
        assert(hdmitx_set_dispmode(&dev)==-1 && !scdc);
        dev.cur_video_param=NULL;
        assert(hdmitx_set_dispmode(&dev)==0 && !scdc);
    }
    printf("PASS %u G12A/B mode sequences, mux gating, PHY order and 3D ownership\n",cases);
}
"""
regs = sorted(set(re.findall(r'\b(?:P_|HDMITX_DWC_)[A-Z0-9_]+', code + fixture + tests)))
source = types + 'enum {' + ','.join(regs) + ',REG_COUNT};\n' + fixture + code + tests
with tempfile.TemporaryDirectory() as work:
    path = Path(work) / 'order.c'
    path.write_text(source)
    binary = path.with_suffix('')
    subprocess.run([os.environ.get('HOSTCC', 'cc'), '-std=gnu11', '-O2', '-Wall',
                    '-Werror', '-Wno-unused-but-set-variable', str(path), '-o', str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
