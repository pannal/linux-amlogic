#!/usr/bin/env python3
"""Exercise the real dv_source_transport.h and its use in dv_lib_output.h.

The film headers hold the published BT.2020 YCbCr and IPT values; the library
registers are made up. Does not establish what the cores do with the values.
"""
import argparse
import importlib.util
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('lib_output', ROOT / 'tools/test-dv-lib-output.py')
lib_output = importlib.util.module_from_spec(spec)
spec.loader.exec_module(lib_output)
lifecycle = lib_output.lifecycle

BLACK = r'''
static u32 black_value;static int black_writes;
#define VSYNC_WR_MPEG_REG(a,v) do{assert((a)==VPP_POST_BLEND_BLEND_DUMMY_DATA);black_value=(v);++black_writes;}while(0)
'''
TESTS = r'''
static void be(u8*p,u32 v,int n){while(n--){p[n]=(u8)v;v>>=8;}}
static const s16 YCC2RGB[2][9]={{9574,0,13802,9574,-1540,-5348,9574,17610,0},{8192,799,1681,8192,-933,1091,8192,267,-5545}};
static const s16 RGB2LMS[2][9]={{7222,8771,390,2654,12430,1300,0,422,15962},{17081,-349,-349,-349,17081,-349,-349,-349,17081}};
/* space: 0 YCC, 2 IPT */
static void header(u8*md,int space){
 int k=space/2;memset(md,0,71);
 for(int i=0;i<9;++i){be(md+2+2*i,(u16)YCC2RGB[k][i],2);be(md+32+2*i,(u16)RGB2LMS[k][i],2);}
 be(md+20,space?0:1<<24,4);be(md+24,1<<27,4);be(md+28,1<<27,4);be(md+50,0xffff,2);md[60]=12;md[61]=space;md[63]=1;
}
static void real(const u32*r,double*m){s64 t[9];assert(dv_src_unpack(r,t));for(int i=0;i<9;++i)m[i]=t[i]/16777216.;}
static void mul(const double*a,const double*v,double*out){double t[3];for(int i=0;i<3;++i)t[i]=a[3*i]*v[0]+a[3*i+1]*v[1]+a[3*i+2]*v[2];memcpy(out,t,sizeof(t));}
static double to_pq(double x){double p=pow(x<0?0:x,2610/16384.);return pow((3424/4096.+2413/128.*p)/(1+2392/128.*p),2523/32.);}
static double from_pq(double x){double p=pow(x<0?0:x,32/2523.),q=(p-3424/4096.)/(2413/128.-2392/128.*p);return pow(q<0?0:q,16384/2610.);}
static void test_header(void){
 u8 md[71];
 for(int space=0;space<=2;space+=2){
  header(md,space);assert(dv_src_header_ok(md));
  const int at[]={20,21,24,28,50,51,52,59,60,61,62,63};
  for(size_t i=0;i<sizeof(at)/sizeof(*at);++i){md[at[i]]^=1;assert(!dv_src_header_ok(md));md[at[i]]^=1;}
 }
 header(md,0);md[61]=2;assert(!dv_src_header_ok(md));
}
/* Only native DV has a film's format; metadata made from HDR10+ has none. */
static void test_film(void){
 u8 md[71];
 for(int i=0;i<16;++i){
  xbmc_dv_source_transport=i&1;xbmc_dv_source_native=i&2;
  assert(dv_src_film(md,i&4?71:70,i&8)==(i==15?md:NULL));
 }
 xbmc_dv_source_transport=xbmc_dv_source_native=false;
}
/* The TV decodes film-format graphics to the light the library's way gives. */
static void test_matrices(void){
 struct dovi_setting_s s;u8 film[71],lib[71];s64 white;
 for(int newer=0;newer<2;++newer)for(int space=0;space<=2;space+=2){
  library(&s,0);header(lib,2);header(film,space);
  double in[9],fy[9],fl[9],ll[9],a[9],c[9],worst=0;real(&s.dm_reg2.a2b_coeff1,in);
  assert(dv_src_core2_matrices(&s.dm_reg2,&s.dm_reg3,film,lib,newer,&white));
  assert(fabs(white/16777216.-(space?1:219/256.))<.001);
  real(&s.dm_reg2.a2b_coeff1,a);real(&s.dm_reg2.c2d_coeff1,c);
  for(int i=0;i<9;++i){fy[i]=YCC2RGB[space/2][i]/8192.;fl[i]=RGB2LMS[space/2][i]/16384.;ll[i]=RGB2LMS[1][i]/16384.;}
  srand(1);for(int n=0;n<20000;++n){
   double rgb[3],t[3],want[3],got[3],level=pow(rand()/(double)RAND_MAX,4)*.03;
   for(int k=0;k<3;++k)rgb[k]=level*pow(rand()/(double)RAND_MAX,2);
   mul(in,rgb,t);if(newer)mul(B2A,t,t);mul(ll,t,want);
   mul(a,rgb,t);for(int k=0;k<3;++k)t[k]=to_pq(t[k]);mul(c,t,t);mul(fy,t,t);for(int k=0;k<3;++k)t[k]=from_pq(t[k]);mul(fl,t,got);
   for(int k=0;k<3;++k)worst=fmax(worst,fabs(to_pq(got[k])-to_pq(want[k]))*4096);
  }
  assert(worst<2);
 }
 library(&s,0);header(lib,2);header(film,0);memset(film+32,0,18);assert(!dv_src_core2_matrices(&s.dm_reg2,&s.dm_reg3,film,lib,false,&white));
 header(film,0);memcpy(film+8,film+2,6);assert(!dv_src_core2_matrices(&s.dm_reg2,&s.dm_reg3,film,lib,false,&white));
 header(film,0);s.dm_reg2.a2b_coeff5=20U<<16;assert(!dv_src_core2_matrices(&s.dm_reg2,&s.dm_reg3,film,lib,false,&white));
}
static void test_curves(void){
 struct dovi_setting_s s;struct dm_lut_ipcore out;library(&s,9);
 const s64 white=219*(1LL<<24)/256;
 dv_src_core2_lut(&out,&s.dm_lut2,white,256,false,false);
 assert(sample(out.tm_lut_i,0)==256&&!memcmp(out.g_2_l,s.dm_lut2.g_2_l,sizeof(out.g_2_l)));
 /* identity in, so code in = code out plus the offset up to white */
 for(int i=0;i<437;++i)assert(abs((int)sample(out.tm_lut_i,i)-(256+i*8))<=1);
 for(int i=438;i<512;++i)assert(sample(out.tm_lut_i,i)==sample(out.tm_lut_i,511));
 dv_src_core2_lut(&out,&s.dm_lut2,1LL<<24,0,true,false);assert(!memcmp(&out,&s.dm_lut2,sizeof(out)));
}
static void test_patch(void){
 for(int newer=0;newer<2;++newer){
  struct dovi_setting_s lib,s;u8 md[71],film[71];library(&lib,100);header(md,2);header(film,0);xbmc_dv_offset_fix=true;
  s=lib;assert(!dv_lib_patch(&s,NULL,md,newer,true,CP_FLAG_CHANGE_TC2));corrected(&s,&lib,newer);assert(dv_pending_black==DV_BLACK_IPT);
  dv_lib_restore(&s);assert(dv_lib_patch(&s,film,md,newer,true,0));assert(dv_pending_output==DV_OUT_FILM&&dv_pending_black==DV_BLACK_YCC);
  assert(s.dm_reg1.frame_fmt1==DV_SRC_FRAME_FMT1&&s.dm_reg1.frame_fmt2==DV_SRC_FRAME_FMT2&&s.dm_reg1.frame_pixel_def==DV_SRC_PIXEL_DEF);
  assert(!memcmp(&s.dm_reg3,&lib.dm_reg3,sizeof(s.dm_reg3))&&!memcmp(&s.dm_lut1,&lib.dm_lut1,sizeof(s.dm_lut1)));
  assert(sample(s.dm_lut2.tm_lut_i,0)==256&&memcmp(&s.dm_reg2,&lib.dm_reg2,sizeof(s.dm_reg2)));
  dv_lib_restore(&s);unpatched(&s,&lib);header(film,2);assert(dv_lib_patch(&s,film,md,newer,true,0));assert(dv_pending_black==DV_BLACK_IPT);
  /* the caller's way back when the metadata cannot be built */
  dv_lib_restore(&s);assert(!dv_lib_patch(&s,NULL,md,newer,true,0));corrected(&s,&lib,newer);
  /* films it cannot do: another transfer function, singular matrix */
  for(int i=0;i<2;++i){
   header(film,0);if(i)memcpy(film+8,film+2,6);else film[51]=0;
   dv_lib_restore(&s);assert(!dv_lib_patch(&s,film,md,newer,true,0));corrected(&s,&lib,newer);
  }
 }
}
static void test_disable(void){
 dv_applied_output=DV_OUT_FILM;xbmc_dv_source_applied=true;black_writes=0;
 dv_apply_black(DV_BLACK_YCC);dv_apply_black(DV_BLACK_YCC);assert(black_writes==1&&black_value==DV_BLACK_YCC);
 dv_output_disabled();assert(dv_applied_output==DV_OUT_LIB&&!xbmc_dv_source_applied&&black_writes==2&&black_value==DV_BLACK_IPT);
 dv_output_disabled();assert(black_writes==2);
}
int main(void){
 test_header();test_film();test_matrices();test_curves();test_patch();test_disable();
 puts("PASS: film headers and source, graphics matrices and curves, the way back to the library and the black of the film");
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
    source = (lib_output.PREAMBLE + BLACK + flags + types + '\nstatic struct dovi_setting_s new_dovi_setting;\n' +
              lifecycle.lib_output(directory) + lib_output.FIXTURE + TESTS)
    with tempfile.TemporaryDirectory(prefix='dv-source-transport-') as tmp:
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
                    ('accepts-any-transfer-function', 'get_unaligned_be16(md + DV_SRC_MD_EOTF) == 0xffff &&', ''),
                    ('generated-metadata-as-film', '\t\tREAD_ONCE(xbmc_dv_source_native) &&\n', ''),
                    ('ignores-singular-matrix', 'if ((det < 0 ? -det : det) < 1LL << (3 * bits - 8))\n\t\treturn false;', 'if (!det)\n\t\tdet = 1;'),
                    ('newer-library-lms-unconverted', '\tif (newer) {\n\t\tif (!dv_src_unpack(&reg3->b2a_coeff1, t))', '\tif (false) {\n\t\tif (!dv_src_unpack(&reg3->b2a_coeff1, t))'),
                    ('video-offset-missing', 'min_t(s64, v + offset, 0x7fff)', 'min_t(s64, v, 0x7fff)'),
                    ('black-kept-on-disable', '\tdv_apply_black(DV_BLACK_IPT);\n}', '}'),
                    ('film-keeps-correction', '\t\tdv_pending_output = DV_OUT_FILM;\n\t\treturn true;\n', '\t\tdv_pending_output = DV_OUT_FILM;\n')]:
                assert source.count(old) == 1, (name, source.count(old))
                run(name, source.replace(old, new), False)


if __name__ == '__main__':
    main()
