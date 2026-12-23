#!/usr/bin/env python3
"""Compile the production hifi_pll claim and release, and check who gets the PLL and at what rate.

No kernel build or hardware test. --negative-control checks that broken copies are caught.
"""
import argparse, re, subprocess, tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SOURCE = (ROOT / "sound/soc/amlogic/auge/audio_clks.c").read_text()
TABLE = (ROOT / "drivers/amlogic/clk/g12a/g12a.h").read_text()

HARNESS = r"""
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <initializer_list>
#define ARRAY_SIZE(a) (sizeof(a) / sizeof(*(a)))
#define IS_ERR_OR_NULL(p) (!(p) || (unsigned long)(p) >= (unsigned long)-4095)
struct mutex { int n; };
#define DEFINE_MUTEX(x) mutex x{0}
void mutex_lock(mutex *m) { assert(m->n++ == 0); }
void mutex_unlock(mutex *m) { assert(--m->n == 0); }
struct clk_hw;
struct clk { clk_hw *hw; };
struct clk_hw { const char *name; struct clk *clk_; clk_hw *in[8]; unsigned n; };
struct Rate { unsigned long rate, m, n, od, frac; };
const Rate table[] = { @TABLE@ };
clk_hw pll{"hifi_pll", nullptr, {}, 0}, mpll{"mpll0", nullptr, {}, 0};
struct clk pllc{&pll};
const Rate *now;
int sets;
bool lost, fail;
unsigned long clk_get_rate(struct clk *c) {
  assert(c == &pllc);
  if (lost || !now) return 0;
  return (24000000UL * now->m + (24000000UL * now->frac >> 17)) / now->n >> now->od;
}
long clk_round_rate(struct clk *, unsigned long r) {
  for (const Rate &t : table) if (r <= t.rate) return t.rate;
  return table[0].rate;
}
int clk_set_rate(struct clk *, unsigned long r) {
  sets++;
  if (fail) return -1;
  for (const Rate &t : table) if (t.rate == r) { now = &t; lost = false; return 0; }
  return -1;
}
clk_hw *__clk_get_hw(struct clk *c) { return c->hw; }
unsigned clk_hw_get_num_parents(clk_hw *h) { return h->n; }
clk_hw *clk_hw_get_parent_by_index(clk_hw *h, int i) { return h->in[i]; }
const char *clk_hw_get_name(clk_hw *h) { return h->name; }
@CODE@
bool exact(unsigned long want) { long d = (long)clk_get_rate(&pllc) - (long)want; return d <= 0 && d > -30; }
int main() {
  pll.clk_ = &pllc;
  clk_hw out{"out", nullptr, {&mpll, nullptr, &pll}, 3}, none{"none", nullptr, {&mpll}, 1};
  struct clk a{&out}, b{&out}, c{&out}, n{&none};
  // The rate read back must find its own table entry again.
  for (const Rate &t : table) { now = &t; assert(exact(t.rate) && (unsigned long)clk_round_rate(&pllc, clk_get_rate(&pllc)) == t.rate); }
  now = nullptr;
  // Not a clock, no rate, a rate it does not divide to, no such input.
  assert(!aml_hifi_pll_claim(nullptr, 48000) && !aml_hifi_pll_claim(&a, 0));
  assert(!aml_hifi_pll_claim(&a, 98304100) && !aml_hifi_pll_claim(&n, 98304000) && sets == 0);
  for (unsigned f : {98304000u, 24576000u, 6144000u, 12288000u, 49152000u, 4096000u, 8192000u})
    assert(aml_hifi_pll_claim(&a, f) == &pllc && exact(589824000));
  assert(sets == 1);
  // A playing stream keeps the PLL, and the same family shares it.
  assert(!aml_hifi_pll_claim(&b, 11289600) && exact(589824000) && sets == 1);
  assert(aml_hifi_pll_claim(&b, 12288000) == &pllc);
  aml_hifi_pll_release(&a);
  assert(!aml_hifi_pll_claim(&a, 90316800));
  aml_hifi_pll_release(&b);
  assert(aml_hifi_pll_claim(&a, 90316800) == &pllc && exact(541900800) && sets == 2);
  // A stream's own claim does not block it, and claims do not pile up.
  assert(aml_hifi_pll_claim(&a, 98304000) == &pllc && exact(589824000) && sets == 3);
  for (int i = 0; i < 100; i++) assert(aml_hifi_pll_claim(&a, 98304000));
  assert(sets == 3);
  lost = true;  // the registers were lost, as after a suspend
  assert(aml_hifi_pll_claim(&a, 98304000) && sets == 4 && exact(589824000));
  aml_hifi_pll_release(&a);
  aml_hifi_pll_release(&a);
  fail = true;
  assert(!aml_hifi_pll_claim(&c, 90316800));
  fail = false;
  assert(aml_hifi_pll_claim(&c, 90316800) && exact(541900800));
}
"""

BROKEN = {
    "moves under a playing stream": ("else if (hifi_users[i].rate != rate)", "else if (false)"),
    "own claim blocks the next": ("\taml_hifi_pll_release(clk);\n\n\tfor", "\n\tfor"),
    "forgets the rate": ("hifi_users[slot].rate = rate;", "hifi_users[slot].rate = 0;"),
    "keeps the lock on failure": ("busy:\n\tmutex_unlock(&hifi_lock);", "busy:"),
}


def run(code, table):
    code = code.replace("parent->clk", "parent->clk_")
    with tempfile.TemporaryDirectory() as folder:
        cpp, binary = Path(folder, "t.cpp"), Path(folder, "t")
        cpp.write_text(HARNESS.replace("@CODE@", code).replace("@TABLE@", table))
        subprocess.run(["g++", "-std=c++17", "-fpermissive", "-w", cpp, "-o", binary], check=True)
        return subprocess.run([binary], capture_output=True).returncode == 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--negative-control", action="store_true")
    args = parser.parse_args()
    start = SOURCE.index("/* The clocks of the streams that have hifi_pll")
    code = SOURCE[start:SOURCE.index("static const struct of_device_id audio_clocks_of_match")]
    rows = re.search(r"g12a_hifi_pll_rate_table\[\] = \{(.*?)\};", TABLE, re.S)[1]
    table = ", ".join("{%s, %s, %s, %s, %s}" % (r, m, n, od, frac) for r, m, n, od, frac in re.findall(
        r"PLL_FRAC_RATE\((\d+)ULL, (\d+), (\d+), (\d+), 0, (\d+)\)", rows))
    assert run(code, table), "production hifi_pll claim failed"
    print("PASS hifi_pll claim: rates, sharing, fallback, reopening, lost registers and failure")
    if args.negative_control:
        for name, (old, new) in BROKEN.items():
            assert code.count(old) == 1, name
            assert not run(code.replace(old, new), table), name + " was not caught"
            print("rejected:", name)


if __name__ == "__main__":
    main()
