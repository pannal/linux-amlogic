#!/usr/bin/env python3
"""Exercise production AFBC completion, RDMA append, rebuild and backup replay.

MMIO executes the published table once per modeled vsync with the G12B AFBC
backup enabled. Use the actual register tables, recovery and reset policy for
both continuous flips and the return to linear scanout. IRQ timing, GPU behavior
and physical scanout remain device checks.
"""
import argparse
import os
from pathlib import Path
import runpy
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
OSD = ROOT / "drivers/amlogic/media/osd"
function = runpy.run_path(str(ROOT / "tools/test-osd-rdma-recovery.py"))["function"]

PRELUDE = r"""

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint32_t u32;
typedef int32_t s32;
typedef uint8_t u8;
typedef uint16_t u16;
#include "osd_backup.h"
#define module_param(...)
#define module_param_array(...)
#define MODULE_PARM_DESC(...)
#define OSD1 0
#define VIU1 0
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define rmb() ((void)0)
#define smp_rmb() ((void)0)
#define wmb() ((void)0)
#define pr_info(...) ((void)0)
#define pr_debug(...) ((void)0)
#define WARN_ON(x) assert(!(x))
#define pr_err(...) ((void)0)
#define EXPORT_SYMBOL(x)
#define spin_lock_irqsave(l, f) ((f) = 0)
#define spin_unlock_irqrestore(l, f) ((void)(f))
#define OSD_RDMA_CHANNEL_INDEX 3
#define DONE (1U << (24 + OSD_RDMA_CHANNEL_INDEX))
#define OSD_RDMA_UPDATE_RETRY_COUNT 3
#define RDMA_TEMP_TBL_SIZE (512 * 8)
#define OSD_RDMA_FLAG_REG 99
#define OSD_RDMA_STATUS_IS_REJECT false
#define OSD_RDMA_STATUS_CLEAR_REJECT ((void)0)
#define OSD_RDMA_STATUS_MARK_TBL_RST 0x99
#define OSD_RDMA_STATUS_MARK_TBL_DONE 0
#define END_ADDR 3
struct rdma_table_item
{
  u32 addr, val;
};
static struct rdma_table_item rdma_table[512], storage[512], *rdma_temp_tbl = storage;
static u32 item_count, table_paddr = 0x1000, end, done, address;
static unsigned int reset_writes;
static u32 osd_rdma_done_seq[1], osd_rdma_done_jiffies[1], jiffies;
static int rdma_enable = 1, osd_rdma_handle = 3, rdma_reset_tigger_flag, disable_osd_rdma_reset;
static u32 vsync_irq_count, rdma_irq_count, rdma_recovery_count, debug_rdma_status,
    dump_reg_trigger;
static u32 rdma_table_resets, osd_afbc_scanout_replayed, osd_afbc_scanout_replay_seq;
static bool osd_rdma_done;
static struct
{
  bool used;
} osd_afbc_scanout[1] = {{true}};
static struct
{
  struct { bool enable; } osd_afbcd[3];
  bool afbc_force_reset, afbc_status_err_reset;
  int rdma_trace_enable, rdma_trace_num, rdma_trace_reg[4], hw_rdma_en, afbc_regs_backup;
  struct
  {
    int cpu_id, afbc_type, osd_ver, osd_count;
  } osd_meson_dev;
} osd_hw = {.hw_rdma_en = 1, .afbc_regs_backup = 1, .afbc_force_reset = true,
            .osd_meson_dev = {__MESON_CPU_MAJOR_ID_G12B, MALI_AFBC, OSD_HIGH_ONE, 3}};
static struct
{
  u32 osd_ctrl_stat;
} hw_osd_reg_array[1];
static int enable_vd_zorder;
static u32 surface;
static bool mali_afbc_get_error(void)
{
  return false;
}
static u32 osd_reg_read(u32 reg)
{
  if (reg == VPU_MAFBC_SURFACE_CFG)
    return surface;
  if (reg == RDMA_STATUS)
    return done;
  if (reg == END_ADDR)
    return end;
  return 0;
}
static void osd_reg_write(u32 reg, u32 val)
{
  if (reg == VPU_MAFBC_SURFACE_CFG)
    surface = val;
  if (reg == RDMA_CTRL)
    done &= ~val;
  if (reg == END_ADDR)
    end = val;
  if (reg == VPU_MAFBC_HEADER_BUF_ADDR_LOW_S0)
    address = val;
  if (reg == VIU_SW_RESET && val)
    ++reset_writes;
}
#define viu2_osd_reg_read(addr) (assert(false), 0)
#define viu2_osd_reg_set_bits(...) assert(false)
#define osd_reg_set_bits(...) assert(false)
static void osd_rdma_mem_cpy(struct rdma_table_item *dst, struct rdma_table_item *src, u32 len)
{
  memcpy(dst, src, len);
}
static bool is_rdma_reg(u32 addr)
{
  return true;
}
static void viu2_osd_reg_set(u32 addr, u32 val)
{
  assert(false);
}
static void osd_update_scan_mode(void);
static void osd_update_3d_mode(void)
{
}
static u32 get_output_device_id(int index)
{
  return VIU1;
}
static void wait_rdma_done_wakeup(void);
static void osd_hw_reset(void);
"""

TESTS = r"""
enum QueuePoint
{
  NONE,
  BEFORE_IRQ,
  WAKE,
  AFTER_REBUILD,
  AFTER_IRQ
};
static enum QueuePoint queue_point;
static u32 queued_sequence;
static u32 next_header;
static unsigned int frames_to_queue;
static unsigned int frames_completed;
static bool pending_frame;
static bool disable_pending, reenable;

static void queue_flip(void)
{
  assert(!pending_frame);
  assert(update_table_item(VPU_MAFBC_HEADER_BUF_ADDR_LOW_S0, next_header, 0) == 0);
  assert(update_table_item(VPU_MAFBC_COMMAND, 1, 0) == 0);
  queued_sequence = osd_afbc_scanout_seq_queued(OSD1);
  pending_frame = true;
}

static void queue_at(enum QueuePoint point)
{
  if (queue_point == point && disable_pending)
  {
    disable_pending = false;
    osd_hw.osd_afbcd[OSD1].enable = false;
    assert(VSYNCOSD_WR_MPEG_REG_BITS(VPU_MAFBC_SURFACE_CFG, 0, OSD1, 1) == 0);
    if (reenable)
    {
      osd_hw.osd_afbcd[OSD1].enable = true;
      assert(VSYNCOSD_WR_MPEG_REG_BITS(VPU_MAFBC_SURFACE_CFG, 1, OSD1, 1) == 0);
    }
    queued_sequence = osd_afbc_scanout_seq_queued(OSD1);
  }
  if (queue_point == point && frames_to_queue)
  {
    --frames_to_queue;
    queue_flip();
  }
}

static void check_completion(void)
{
  if (!pending_frame || !osd_afbc_scanout_settled(OSD1, queued_sequence, 1))
    return;
  assert(address == next_header);
  pending_frame = false;
  ++frames_completed;
  ++next_header;
}

static void wait_rdma_done_wakeup(void)
{
  check_completion();
  queue_at(WAKE);
}

static void osd_update_scan_mode(void)
{
  queue_at(AFTER_REBUILD);
}

static void osd_hw_reset(void)
{
  u32 flags = osd_get_hw_reset_flag();
  if (flags)
    osd_rdma_reset_and_flush(flags);
}

static void tick(void)
{
  u32 count = (end + 1 - table_paddr) / sizeof(struct rdma_table_item);
  for (u32 i = 0; i < count; ++i)
    osd_reg_write(rdma_table[i].addr, rdma_table[i].val);
  done = DONE;
  ++jiffies;
  queue_at(BEFORE_IRQ);
  osd_rdma_irq(NULL);
  done = 0; /* The RDMA manager also acknowledges after the callback. */
  queue_at(AFTER_IRQ);
  check_completion();
}

static void setup(bool disable_reset, enum QueuePoint point, unsigned int frames)
{
  memset(rdma_table, 0, sizeof(rdma_table));
  memset(storage, 0, sizeof(storage));
  item_count = 2;
  rdma_table[0].addr = rdma_table[1].addr = OSD_RDMA_FLAG_REG;
  end = table_paddr + 15;
  done = jiffies = reset_writes = 0;
  disable_pending = reenable = false;
  osd_hw.osd_afbcd[0].enable = true;
  osd_hw.osd_afbcd[1].enable = false;
  surface = 1;
  update_backup_reg(VPU_MAFBC_SURFACE_CFG, surface);
  address = 0xa;
  next_header = 0xb;
  osd_rdma_done_seq[0] = 0;
  rdma_table_resets = osd_afbc_scanout_replayed = osd_afbc_scanout_replay_seq = 0;
  mali_afbc_backup[VPU_MAFBC_HEADER_BUF_ADDR_LOW_S0 - VPU_MAFBC_IRQ_MASK] = address;
  disable_osd_rdma_reset = disable_reset;
  queue_point = point;
  frames_to_queue = frames;
  frames_completed = 0;
  pending_frame = false;
}

static void first_flip(bool disable_reset, enum QueuePoint point)
{
  setup(disable_reset, point, 1);
  tick();
  /* The preceding table could not contain this newly appended header. */
  assert(address == 0xa);
  assert(frames_completed == 0 && pending_frame);
  assert(!osd_afbc_scanout_settled(OSD1, queued_sequence, 1));
  tick();
  assert(address == 0xb);
  /* Appending during the IRQ after its count but before its final ACK may
   * conservatively count one extra vsync. It must never certify early. */
  if (pending_frame)
    tick();
  assert(frames_completed == 1 && !pending_frame);
  if (disable_reset)
    assert(reset_writes == 0);
  else
    assert(reset_writes > 0);
}

static void queued_cadence(bool disable_reset)
{
  setup(disable_reset, WAKE, 40);
  tick(); /* The first wake supplies the first queued frame. */
  assert(queued_sequence == 1);
  for (unsigned int i = 1; i <= 40; ++i)
  {
    tick();
    assert(frames_completed == i);
    assert(address == 0xa + i);
  }
  assert(!pending_frame && frames_to_queue == 0);
  if (disable_reset)
    assert(reset_writes == 0);
}

static void surface_disable(bool disable_reset, enum QueuePoint point, u32 config,
                            bool other_plane, bool immediate_reenable)
{
  setup(disable_reset, point, 0);
  osd_hw.osd_afbcd[1].enable = other_plane;
  surface = config | 1 | (other_plane ? 2 : 0);
  update_backup_reg(VPU_MAFBC_SURFACE_CFG, surface);
  tick(); /* Publish an active AFBC table before the return to linear. */
  disable_pending = true;
  reenable = immediate_reenable;
  tick();
  assert(!disable_pending);
  assert(!osd_afbc_scanout_settled(OSD1, queued_sequence, 1));

  /* Active surfaces must stay in the normal backup replay. A second
   * recovery write could enable them before the reset and header replay. */
  if ((other_plane || reenable) && (point == BEFORE_IRQ || point == WAKE))
  {
    unsigned int writes = 0;
    for (u32 i = 0; i < item_count; ++i)
      writes += rdma_table[i].addr == VPU_MAFBC_SURFACE_CFG;
    assert(writes == 1);
  }

  /* Read modeled hardware at completion and again when the previous
   * buffer becomes eligible for release. */
  const u32 expected = config | (other_plane ? 2 : 0) | (reenable ? 1 : 0);
  for (u32 count = 1; count <= 2; ++count)
  {
    tick();
    assert(osd_afbc_scanout_settled(OSD1, queued_sequence, count));
    assert(surface == expected);
  }
}

static void restart_receipts(void)
{
  setup(false, NONE, 0);
  osd_rdma_done_seq[0] = 10;
  rdma_table_resets = 1;
  assert(!osd_afbc_scanout_settled(OSD1, 1, 1));
  osd_afbc_scanout_replayed = 1;
  osd_afbc_scanout_replay_seq = 10;
  assert(!osd_afbc_scanout_settled(OSD1, 1, 1));
  osd_rdma_done_seq[0] = 11;
  assert(osd_afbc_scanout_settled(OSD1, 1, 1));
}

int main(void)
{
  backup_regs_init(HW_RESET_MALI_AFBCD_REGS);
  recovery_regs_init();
  for (int disable_reset = 0; disable_reset <= 1; ++disable_reset)
  {
    for (enum QueuePoint point = BEFORE_IRQ; point <= AFTER_IRQ; ++point)
    {
      first_flip(disable_reset, point);
      /* Bit 16 is separate from the surface enables. Preserve both states. */
      for (u32 config = 0; config <= 0x10000; config += 0x10000)
      {
        surface_disable(disable_reset, point, config, false, false);
        surface_disable(disable_reset, point, config, true, false);
        surface_disable(disable_reset, point, config, false, true);
      }
    }
    queued_cadence(disable_reset);
  }
  restart_receipts();
  puts("PASS AFBC header delivery, late receipts, reset-disabled replay, 40 flips in 40 vsyncs and "
       "restart receipts, last-surface disable, other active plane and rapid re-enable");
}
"""


def harness():
    rdma = (OSD / "osd_rdma.c").read_text()
    hardware = (OSD / "osd_hw.c").read_text()
    backup = (OSD / "osd_backup.c").read_text()
    # Use the driver's enums, register definitions and full recovery tables.
    # Only the kernel headers and peripheral state are replaced by the fixture.
    header = (OSD / "osd.h").read_text()
    enums = "".join(function(header, "enum " + name + " {") + ";\n"
                    for name in ("cpuid_type_e", "osd_afbc_e", "osd_ver_e"))
    policy = backup[backup.index("const u16 osd_reg_backup"):]
    functions = [function(rdma, signature) for signature in (
        "static inline void reset_rdma_table(",
        "static int update_table_item(",
        "static inline int wrtie_reg_internal(",
        "u32 VSYNCOSD_RD_MPEG_REG(",
        "int VSYNCOSD_WR_MPEG_REG_BITS(",
        "bool osd_rdma_table_pending(",
        "void osd_rdma_ack_vsync(",
        "u32 osd_rdma_reset_count(",
        "int osd_rdma_reset_and_flush(",
    )]
    functions.extend(function(hardware, signature) for signature in (
        "static u32 osd_get_hw_reset_flag(",
        "static u32 osd_afbc_scanout_seq_now(",
        "static u32 osd_afbc_scanout_seq_queued(",
        "bool osd_afbc_scanout_settled(",
        "void osd_update_vsync_hit(",
    ))
    functions.append(function(rdma, "static void osd_rdma_irq("))
    return enums + PRELUDE + policy + "\n".join(functions) + TESTS


def run(source, negative=False):
    with tempfile.TemporaryDirectory(prefix="osd-afbc-queued-") as temporary:
        directory = Path(temporary)
        path = directory / "test.c"
        binary = directory / "test"
        path.write_text(source)
        command = [os.environ.get("CC", "gcc"), "-std=gnu99",
                   "-Werror=implicit-function-declaration", "-fno-pie", "-no-pie",
                   "-I", str(OSD), str(path), "-o", str(binary)]
        if not negative:
            command += ["-fsanitize=address,undefined", "-fno-omit-frame-pointer"]
        subprocess.run(command, check=True)
        result = subprocess.run([str(binary)], capture_output=negative, text=True)
        if negative:
            assert result.returncode != 0 and "Assertion" in result.stderr, result.stderr
        else:
            result.check_returncode()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--negative-controls", action="store_true")
    args = parser.parse_args()
    source = harness()
    run(source)
    if args.negative_controls:
        for label, before, after in (
            ("forget the last disable during RDMA rebuild",
             "addr != VPU_MAFBC_SURFACE_CFG &&", "true &&"),
            ("recover active surfaces before the AFBC replay",
             "addr != VPU_MAFBC_SURFACE_CFG ||", "addr != VPU_MAFBC_SURFACE_CFG || 0 &&"),
            ("drop AFBC backup replay with hardware reset disabled",
             "reset_bit &= HW_RESET_MALI_AFBCD_REGS;", "reset_bit = 0;"),
            ("leave the completed table pending until after waking the waiter",
             "\t\tosd_rdma_ack_vsync();", "\t\t(void)0;"),
            ("certify a flip using an uncounted completed table",
             "return osd_afbc_scanout_seq_now(index) + late;",
             "return osd_afbc_scanout_seq_now(index);"),
        ):
            assert source.count(before) == 1, label
            run(source.replace(before, after), negative=True)
            print("Rejected negative control:", label)


if __name__ == "__main__":
    main()
