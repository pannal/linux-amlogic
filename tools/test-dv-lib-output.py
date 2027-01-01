#!/usr/bin/env python3
"""Exercise the real dv_lib_output.h: the offset fix and the way back to the library's values.

The library's registers are made up. Does not establish what the cores do with them.
"""
import argparse
import importlib.util
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('lifecycle', ROOT / 'tools/test-dv-core2-lifecycle.py')
lifecycle = importlib.util.module_from_spec(spec)
spec.loader.exec_module(lifecycle)

PREAMBLE = r'''
#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef uint8_t u8;typedef uint16_t u16;typedef uint32_t u32;typedef uint64_t u64;
#define WRITE_ONCE(a,b) ((a)=(b))
static u32 black_value;static int black_writes;
#define VSYNC_WR_MPEG_REG(a,v) do{assert((a)==VPP_POST_BLEND_BLEND_DUMMY_DATA);black_value=(v);++black_writes;}while(0)
'''
FIXTURE = r'''
static void reg(u32*r,const double*m,int shift){
 memset(r,0,20);for(int i=0;i<9;++i)r[i/2]|=(u32)(u16)lrint(m[i]*(1<<shift))<<(i&1?16:0);r[4]|=(u32)shift<<16;
}
static u32 sample(const u32*lut,int i){return lut[i/2]>>(i&1?15:0)&0x7fff;}
static void store(u32*lut,int i,u32 v){lut[i/2]=(lut[i/2]&~(0x7fffU<<(i&1?15:0)))|v<<(i&1?15:0);}

static const double A2B[9]={.41,.52,.07,.17,.72,.11,.02,.11,.87},B2A[9]={.9,.08,.02,.05,.9,.05,0,.1,.9};
static void library(struct dovi_setting_s*s,u32 seed){
 memset(s,0,sizeof(*s));
 u32*w=(u32*)&s->dm_reg1;for(size_t i=0;i<sizeof(s->dm_reg1)/4;++i)w[i]=0x1000+i;
 w=(u32*)&s->dm_reg3;for(size_t i=0;i<sizeof(s->dm_reg3)/4;++i)w[i]=0x3000+i;
 reg(&s->dm_reg2.a2b_coeff1,A2B,14);reg(&s->dm_reg2.c2d_coeff1,A2B,12);reg(&s->dm_reg3.b2a_coeff1,B2A,14);
 for(int l=0;l<2;++l){
  struct dm_lut_ipcore*t=l?&s->dm_lut2:&s->dm_lut1;
  for(int i=0;i<512;++i){store(t->tm_lut_i,i,i*8);store(t->tm_lut_s,i,4095+(i&1));store(t->sm_lut_i,i,i?4095:4094);store(t->sm_lut_s,i,4096);}
  for(int i=0;i<256;++i)t->g_2_l[i]=seed+i;
 }
}
#define unpatched(s,lib) assert(!memcmp(s,lib,sizeof(*(s))))
#define corrected(s,lib,newer) assert(is_corrected(s,lib,newer))
static bool is_corrected(const struct dovi_setting_s*s,const struct dovi_setting_s*lib,bool newer){
 struct dovi_setting_s want=*lib;
 if(newer){want.dm_reg3.rgb2yuv_off1=0x803;want.dm_reg3.rgb2yuv_off2=0x7ff;}else want.dm_reg3.ipt_off2=want.dm_reg3.ipt_off3=0x802;
 for(int i=0;i<512;++i){
  if(i){store(want.dm_lut1.tm_lut_i,i,i*8+2);store(want.dm_lut2.tm_lut_i,i,i*8+2);store(want.dm_lut1.sm_lut_i,i,4096);}
  store(want.dm_lut1.tm_lut_s,i,4096);
 }
 return !memcmp(s,&want,sizeof(want))&&dv_pending_output==DV_OUT_CORRECTED;
}
#define player_corrected(s,lib) assert(is_player_corrected(s,lib))
static bool is_player_corrected(const struct dovi_setting_s*s,const struct dovi_setting_s*lib){
 struct dovi_setting_s want=*lib;want.dm_reg3.rgb2yuv_off1+=1;want.dm_reg3.rgb2yuv_off2+=1;
 for(int i=1;i<512;++i){store(want.dm_lut1.tm_lut_i,i,i*8+2);store(want.dm_lut2.tm_lut_i,i,i*8+2);}
 return !memcmp(s,&want,sizeof(want))&&dv_pending_output==DV_OUT_PLAYER;
}
#define patch(s,newer,led,flag) assert(!dv_lib_patch(s,NULL,NULL,newer,led,flag))
'''
TESTS = r'''
static void test_curves(void){
 u32 t[256]={0};store(t,1,1);store(t,2,0x7ffe);store(t,3,0x7fff);store(t,510,4088);dv_lib_lift_lut(t);
 assert(!sample(t,0)&&sample(t,1)==3&&sample(t,2)==0x7fff&&sample(t,3)==0x7fff&&!sample(t,4)&&sample(t,510)==4090&&!sample(t,511));
 u32 f[256]={0};store(f,0,4095);store(f,1,4095);store(f,2,4094);store(f,3,4096);dv_lib_unity_lut(f);
 assert(sample(f,0)==4096&&sample(f,1)==4096&&sample(f,2)==4094&&sample(f,3)==4096&&!sample(f,4));
}
static void test_patch(void){
 const int CONST_TC2=CP_FLAG_CONST_TC2|CP_FLAG_CHANGE_TC2;
 for(int newer=0;newer<2;++newer){
  struct dovi_setting_s lib,s;library(&lib,100);xbmc_dv_offset_fix=true;
  s=lib;dv_lib_restore(&s);
  /* not display-led: nothing changes */
  s=lib;patch(&s,newer,false,CP_FLAG_CHANGE_TC2);unpatched(&s,&lib);assert(dv_pending_output==DV_OUT_LIB);
  xbmc_dv_offset_fix=false;s=lib;patch(&s,newer,true,0);unpatched(&s,&lib);assert(dv_pending_output==DV_OUT_LIB);xbmc_dv_offset_fix=true;
  /* a library that leaves everything alone gets its own values back each time */
  for(int i=0;i<50;++i){dv_lib_restore(&s);unpatched(&s,&lib);patch(&s,newer,true,0);corrected(&s,&lib,newer);}
  /* CONST_TC2: the library's graphics curves are not valid until it changes them */
  struct dovi_setting_s junk=lib;memset(&junk.dm_lut2,0x5a,sizeof(junk.dm_lut2));
  s=junk;patch(&s,newer,true,CONST_TC2);corrected(&s,&lib,newer);
  s=junk;patch(&s,newer,true,0);corrected(&s,&lib,newer);
  /* leaving the corrected output then: the library's curves, not the patched ones */
  s=junk;patch(&s,newer,false,0);unpatched(&s,&lib);
  struct dovi_setting_s next;library(&next,500);next.dm_lut1=lib.dm_lut1;s=next;patch(&s,newer,true,CP_FLAG_CHANGE_TC2);corrected(&s,&next,newer);
  s=junk;patch(&s,newer,true,CONST_TC2);corrected(&s,&next,newer);
  /* not the other library's curves: a straight one until this one sends its own */
  struct dovi_setting_s straight=junk;memset(&straight.dm_lut2,0,offsetof(struct dm_lut_ipcore,g_2_l));for(int i=0;i<512;++i){store(straight.dm_lut2.tm_lut_i,i,i*8);store(straight.dm_lut2.tm_lut_s,i,4096);store(straight.dm_lut2.sm_lut_i,i,4096);store(straight.dm_lut2.sm_lut_s,i,4096);}
  for(int i=0;i<2;++i){s=junk;patch(&s,!newer,true,i?0:CONST_TC2);corrected(&s,&straight,!newer);}
  s=lib;patch(&s,!newer,true,CP_FLAG_CHANGE_TC2);corrected(&s,&lib,!newer);
  s=lib;patch(&s,newer,false,CP_FLAG_CHANGE_TC2);unpatched(&s,&lib);
 }
}
static void test_player(void){
 for(int newer=0;newer<2;++newer){
  struct dovi_setting_s lib,s;library(&lib,100);xbmc_dv_offset_fix=true;
  s=lib;dv_lib_patched=false;patch(&s,newer,DV_LED_PLAYER,CP_FLAG_CHANGE_TC2);player_corrected(&s,&lib);
  /* the codes do not add up while the library leaves everything alone */
  for(int i=0;i<50;++i){dv_lib_restore(&s);unpatched(&s,&lib);patch(&s,newer,DV_LED_PLAYER,0);player_corrected(&s,&lib);}
  /* to display-led and back: each from the library's values */
  dv_lib_restore(&s);patch(&s,newer,DV_LED_DISPLAY,0);corrected(&s,&lib,newer);
  dv_lib_restore(&s);patch(&s,newer,DV_LED_PLAYER,0);player_corrected(&s,&lib);
  dv_lib_restore(&s);patch(&s,newer,DV_LED_NONE,0);unpatched(&s,&lib);assert(dv_pending_output==DV_OUT_LIB);
  /* graphics curves the library marks as not valid */
  struct dovi_setting_s junk=lib;memset(&junk.dm_lut2,0x5a,sizeof(junk.dm_lut2));
  s=junk;patch(&s,newer,DV_LED_PLAYER,CP_FLAG_CONST_TC2|CP_FLAG_CHANGE_TC2);player_corrected(&s,&lib);
 }
}
static void test_disable(void){
 struct dovi_setting_s lib;library(&lib,100);xbmc_dv_offset_fix=true;
 new_dovi_setting=lib;patch(&new_dovi_setting,false,true,CP_FLAG_CHANGE_TC2);corrected(&new_dovi_setting,&lib,false);
 dv_applied_output=DV_OUT_CORRECTED;dv_output_disabled();
 unpatched(&new_dovi_setting,&lib);assert(dv_applied_output==DV_OUT_LIB&&!dv_lib_patched&&!dv_lib_lut2_valid);
}
int main(void){
 test_curves();test_patch();test_player();test_disable();
 puts("PASS: offset correction, patch/restore and kept library curves");
}
'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--negative-controls', action='store_true')
    args = parser.parse_args()
    directory = ROOT / 'drivers/amlogic/media/enhancement/amdolby_vision'
    driver = (directory / 'amdolby_vision.c').read_text()
    types = lifecycle.generate(driver)[1]['types']
    flags = ''.join(line + '\n' for line in driver.splitlines()
                    if line.startswith(('#define CP_FLAG_CHANGE_TC2 ', '#define CP_FLAG_CONST_TC2 ')))
    source = PREAMBLE + flags + types + '\nstatic struct dovi_setting_s new_dovi_setting;\n' + lifecycle.lib_output(directory) + FIXTURE + TESTS
    with tempfile.TemporaryDirectory(prefix='dv-lib-output-') as tmp:
        def run(name, text, expected=True):
            path, exe = Path(tmp) / (name + '.c'), Path(tmp) / name
            path.write_text(text)
            subprocess.run(['cc', '-std=gnu11', '-O1', '-g', '-Wall', '-Wextra', '-Werror', '-Wno-sign-compare',
                            '-Wno-unused-function', '-Wno-unused-variable', '-Wno-unused-parameter',
                            '-fsanitize=address,undefined', '-fno-sanitize-recover=all', '-no-pie',
                            str(path), '-o', str(exe), '-lm'], check=True)
            result = subprocess.run([str(exe)], capture_output=True, text=True,
                                    env={**os.environ, 'ASAN_OPTIONS': 'detect_leaks=0'})
            assert (result.returncode == 0) == expected, (name, result.stdout, result.stderr)
            if not expected:
                assert 'Assertion' in result.stderr or 'runtime error' in result.stderr, (name, result.stderr)
            print(result.stdout.strip() if expected else 'Rejected negative control: ' + name)

        run('production', source)
        if args.negative_controls:
            for name, old, new in [
                    ('black-lifted', '\t\t\tif (!v)\n\t\t\t\tcontinue;\n', ''),
                    ('lift-overflows', 'min_t(u32, v + 2, 0x7fff) << shift', '(v + 2) << shift'),
                    ('restore-forgotten', '\tsetting->dm_lut1 = dv_lib_lut1;\n', ''),
                    ('graphics-restore-forgotten', '\tif (dv_lib_lut2_valid)\n\t\tsetting->dm_lut2 = dv_lib_lut2;\n}', '}'),
                    ('invalid-curve-used', '\tif (flag & CP_FLAG_CONST_TC2)\n\t\tdv_lib_lut2_kept = true;', '\tif (false)\n\t\tdv_lib_lut2_kept = true;'),
                    ('kept-curve-forgotten-next-frame', '\telse if (flag & CP_FLAG_CHANGE_TC2)\n\t\tdv_lib_lut2_kept = false;', '\telse\n\t\tdv_lib_lut2_kept = false;'),
                    ('patched-curve-left-on-exit', '(led || was_patched) && dv_lib_lut2_valid', 'led && dv_lib_lut2_valid'),
                    ('curve-of-other-library', '\t\tdv_lib_newer = newer;\n\t\tdv_lib_lut2_valid = false;', '\t\tdv_lib_newer = newer;'),
                    ('player-chroma-forgotten', '\t\tsetting->dm_reg3.rgb2yuv_off2 += 1;\n', ''),
                    ('player-graphics-forgotten', '\t\tdv_lib_lift_lut(setting->dm_lut2.tm_lut_i);\n\t\tsetting->dm_reg3.rgb2yuv_off1 += 1;', '\t\tsetting->dm_reg3.rgb2yuv_off1 += 1;'),
                    ('switch-ignored', 'if (READ_ONCE(xbmc_dv_offset_fix))', 'if (true)')]:
                assert source.count(old) == 1, (name, source.count(old))
                run(name, source.replace(old, new), False)


if __name__ == '__main__':
    main()
