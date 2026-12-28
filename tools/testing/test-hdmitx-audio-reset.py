#!/usr/bin/env python3
"""Exercise the hdmitx sampler reset and audio mute paths against a register model."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
TX = ROOT / "drivers/amlogic/media/vout/hdmitx/hdmi_tx_20"
HW = (TX / "hw/hdmi_tx_hw.c").read_text()


def section(start, end):
    i = HW.index(start)
    return HW[i:HW.index(end, i)]


for filename in ("hdmi_tx_main.c", "hdmi_tx_main_drm.c"):
    source = (TX / filename).read_text()
    assert source.count("tx_aud_cfg = 1;") == 1
    assert (source.index("static int amhdmitx_device_init(")
            < source.index("hdmi_dev->tx_aud_cfg = 1;")
            < source.index("aout_register_client(&hdmitx_notifier_nb_a)"))
    notify = source[source.index("static int hdmitx_notify_callback_a("):]
    assert "struct aud_para *aud_param" in notify
    assert notify.index("if (aud_param->fifo_rst)") < notify.index("MISC_AUDIO_RESET")

# The HDR paths leave the requested state alone, and both ways through the work end the mute.
MAIN = (TX / "hdmi_tx_main.c").read_text()
work = MAIN[MAIN.index("static void hdr_work_func("):MAIN.index("#define hdmi_debug()")]
sdr, hdr = work.split("\t} else {\n\t\tif (hdr_mute_frame)")
assert "hdmitx_audio_hdr_mute(false)" in sdr and "hdmitx_audio_hdr_mute(false)" in hdr
assert MAIN.count("hdmitx_audio_hdr_mute(true)") == 1
assert MAIN.count("hdmitx_audio_mute_op(") == 2  # its definition and the mixer switch

PREAMBLE = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#define DEFINE_SPINLOCK(name) int name
#define spin_lock_irqsave(lock, flags) do { (flags)=0; assert(!*(lock)); *(lock)=1; } while (0)
#define spin_unlock_irqrestore(lock, flags) do { assert(*(lock) && !(flags)); *(lock)=0; } while (0)
#define raw_local_save_flags(flags) ((flags)=0)
#define local_fiq_disable() ((void)0)
#define raw_local_irq_restore(flags) assert(!(flags))
#define READ_ONCE(v) (v)
#define WRITE_ONCE(v, x) ((v)=(x))
#define WARN_ON_ONCE(v) assert(!(v))
#define pr_info(...) ((void)0)
struct hdmitx_dev { unsigned int tx_aud_cfg; };
enum { HDMITX_TOP_CLK_CNTL, HDMITX_DWC_FC_PACKET_TX_EN, HDMITX_DWC_MC_SWRSTZREQ,
       HDMITX_DWC_AUD_SPDIF0, HDMITX_DWC_AUD_CONF0, HDMITX_DWC_AUD_N1, MISC_AUDIO_RESET };
static unsigned int reg[6], resets, latches, writes;
static unsigned int clocks(void) { return (reg[HDMITX_TOP_CLK_CNTL] >> 2) & 3; }
static unsigned int packets(void) { return reg[HDMITX_DWC_FC_PACKET_TX_EN] & 9; }
static unsigned int hdmitx_rd_reg(int addr) { return reg[addr]; }
static void hdmitx_wr_reg(int addr, unsigned int value)
{
  if (addr == HDMITX_DWC_MC_SWRSTZREQ) { assert(clocks()==3); resets++; }
  if (addr == HDMITX_DWC_AUD_N1) { assert(clocks()==3); latches++; }
  if (addr == HDMITX_TOP_CLK_CNTL) writes++;
  reg[addr]=value;
}
static void hdmitx_set_reg_bits(int addr, unsigned int value, int shift, int len)
{
  unsigned int mask=((1u << len)-1) << shift;
  hdmitx_wr_reg(addr, (reg[addr] & ~mask) | ((value << shift) & mask));
}
static void udelay(int us) { assert(clocks()==3 && (us==1 || us==10)); }
"""

TEST = r"""
int main(void)
{
  struct hdmitx_dev dev={1};
  for (unsigned int boot=0; boot<4; ++boot) {
    reg[HDMITX_TOP_CLK_CNTL]=0x81 | boot << 2;
    reg[HDMITX_DWC_FC_PACKET_TX_EN]=0x10;
    standalone();
    assert(clocks()==boot && !packets());
    assert(reg[HDMITX_TOP_CLK_CNTL]==(0x81 | boot << 2));
  }
  assert(resets==8 && latches==8);
  audio_mute_op(&dev, AUDIO_MUTE_PUBLISH, 0);
  assert(!dev.tx_aud_cfg && !clocks() && !packets());
  format_change();
  standalone();
  assert(!clocks() && !packets() && resets==11 && latches==11);
  bool a=audio_cfg_clk_borrow(true, false);
  bool b=audio_cfg_clk_borrow(true, false);
  audio_cfg_clk_borrow(false, a);
  assert(clocks()==3 && !packets());
  audio_mute_op(&dev, AUDIO_MUTE_PUBLISH, 1);
  audio_cfg_clk_borrow(false, b);
  assert(clocks()==3 && packets()==9);
  unsigned int before=writes;
  standalone();
  format_change();
  assert(writes==before && clocks()==3 && packets()==9);
  a=audio_cfg_clk_borrow(true, false);
  audio_mute_op(&dev, AUDIO_MUTE_APPLY, 0);
  assert(clocks()==3 && !packets() && dev.tx_aud_cfg==1);
  audio_cfg_clk_borrow(false, a);
  assert(!clocks() && !packets());
  audio_mute_op(&dev, AUDIO_MUTE_CURRENT, 0);
  assert(clocks()==3 && packets()==9 && !audio_cfg_clk_borrowers);
  /* The mute of an HDR change ends in the state that was asked for. */
  for (unsigned int asked=0; asked<3; ++asked) {
    audio_mute_op(&dev, AUDIO_MUTE_PUBLISH, asked);
    audio_mute_op(&dev, AUDIO_MUTE_HDR, 1);
    assert(!clocks() && !packets() && dev.tx_aud_cfg==asked);
    audio_mute_op(&dev, AUDIO_MUTE_CURRENT, 0);
    assert(!clocks() && !packets());
    audio_mute_op(&dev, AUDIO_MUTE_HDR, 0);
    assert(clocks()==(asked ? 3 : 0) && packets()==(asked ? 9 : 0) && dev.tx_aud_cfg==asked);
    audio_mute_op(&dev, AUDIO_MUTE_HDR, 0);
    assert(packets()==(asked ? 9 : 0));
  }
  /* The mute of a video mode change stays when there is no HDR mute to end. */
  audio_mute_op(&dev, AUDIO_MUTE_PUBLISH, 1);
  audio_mute_op(&dev, AUDIO_MUTE_APPLY, 0);
  audio_mute_op(&dev, AUDIO_MUTE_HDR, 0);
  assert(!clocks() && !packets());
  audio_mute_op(&dev, AUDIO_MUTE_CURRENT, 0);
  assert(packets()==9);
  /* A state asked for during the HDR mute takes effect at its end. */
  for (unsigned int asked=0; asked<2; ++asked) {
    audio_mute_op(&dev, AUDIO_MUTE_PUBLISH, !asked);
    audio_mute_op(&dev, AUDIO_MUTE_HDR, 1);
    audio_mute_op(&dev, AUDIO_MUTE_PUBLISH, asked);
    assert(!packets() && dev.tx_aud_cfg==asked);
    audio_mute_op(&dev, AUDIO_MUTE_HDR, 0);
    assert(packets()==(asked ? 9 : 0));
  }
  puts("PASS cold, muted, repeated, nested and concurrent mute transitions");
}
"""

code = (PREAMBLE
        + section("static DEFINE_SPINLOCK(audio_acr_lock)", "static void set_aud_acr_pkt(")
        + section("static void set_aud_fifo_rst(", "static void set_aud_samp_pkt(")
        + section("static int amute_flag =", "struct hdmitx_audpara hdmiaud_config_data;")
        + "static void standalone(void) { switch (MISC_AUDIO_RESET) {\n"
        + section("case MISC_AUDIO_RESET:", "default:") + "} }\n"
        + "static void format_change(void) { bool clk_muted;\n"
        + section("\n\tclk_muted = audio_cfg_clk_borrow(true", "/* double confirm")
        + "audio_acr_confirm(); }\n" + TEST)
with tempfile.TemporaryDirectory() as tmp:
    exe = Path(tmp) / "reset"
    subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-x", "c",
                    "-", "-o", str(exe)], input=code, text=True, check=True)
    subprocess.run([exe], check=True)
