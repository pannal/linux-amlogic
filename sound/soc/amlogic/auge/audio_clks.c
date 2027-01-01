/*
 * sound/soc/amlogic/auge/clks.c
 *
 * Copyright (C) 2017 Amlogic, Inc. All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
 * more details.
 *
 */
#undef pr_fmt
#define pr_fmt(fmt) "audio_clocks: " fmt

#include <linux/clk.h>
#include <linux/of_device.h>

#include "audio_clks.h"

#define DRV_NAME "audio-clocks"

DEFINE_SPINLOCK(aclk_lock);

/* The clocks of the streams that have hifi_pll, and the rate each needs */
#define HIFI_PLL_USERS 8
static struct { struct clk *clk; unsigned int rate; } hifi_users[HIFI_PLL_USERS];
static DEFINE_MUTEX(hifi_lock);

void aml_hifi_pll_release(struct clk *clk)
{
	int i;

	mutex_lock(&hifi_lock);
	for (i = 0; i < HIFI_PLL_USERS; i++)
		if (hifi_users[i].clk == clk)
			hifi_users[i].clk = NULL;
	mutex_unlock(&hifi_lock);
}

/*
 * The mplls are up to 8 ppm slow at the rates audio needs, as they only move
 * in steps and the lowest bit of their fraction has no effect. hifi_pll runs
 * at 12288 fs, from which these clocks divide without a remainder.
 *
 * Returns hifi_pll locked at a multiple of freq for the output clock clk, until
 * aml_hifi_pll_release(). NULL if clk does not have it as an input, freq does
 * not divide it, or another stream needs it at the other family of rates. Claim
 * it again for every stream, the pll may have moved in between.
 */
struct clk *aml_hifi_pll_claim(struct clk *clk, unsigned int freq)
{
	static const unsigned int pll_rates[] = { 589824000, 541900800 };
	struct clk_hw *hw, *parent = NULL;
	unsigned int i, rate = 0;
	int slot = -1;

	if (IS_ERR_OR_NULL(clk))
		return NULL;
	aml_hifi_pll_release(clk);

	for (i = 0; freq && i < ARRAY_SIZE(pll_rates) && !rate; i++)
		if (pll_rates[i] % freq == 0)
			rate = pll_rates[i];
	if (!rate)
		return NULL;

	hw = __clk_get_hw(clk);
	for (i = 0; i < clk_hw_get_num_parents(hw); i++) {
		parent = clk_hw_get_parent_by_index(hw, i);
		if (parent && !strcmp(clk_hw_get_name(parent), "hifi_pll"))
			break;
		parent = NULL;
	}
	if (!parent)
		return NULL;

	mutex_lock(&hifi_lock);
	for (i = 0; i < HIFI_PLL_USERS; i++) {
		if (!hifi_users[i].clk)
			slot = i;
		else if (hifi_users[i].rate != rate)
			goto busy;
	}
	if (slot < 0)
		goto busy;

	/* clk_get_rate() reads the pll back, clk_set_rate() relies on that */
	if (abs((long)clk_get_rate(parent->clk) - (long)rate) > 100 &&
	    (clk_round_rate(parent->clk, rate) != rate ||
	     clk_set_rate(parent->clk, rate) ||
	     abs((long)clk_get_rate(parent->clk) - (long)rate) > 100))
		goto busy;

	hifi_users[slot].clk = clk;
	hifi_users[slot].rate = rate;
	mutex_unlock(&hifi_lock);
	return parent->clk;

busy:
	mutex_unlock(&hifi_lock);
	return NULL;
}

static const struct of_device_id audio_clocks_of_match[] = {
	{
		.compatible = "amlogic, axg-audio-clocks",
		.data       = &axg_audio_clks_init,
	},
	{
		.compatible = "amlogic, g12a-audio-clocks",
		.data       = &g12a_audio_clks_init,
	},
	{
		.compatible = "amlogic, tl1-audio-clocks",
		.data       = &tl1_audio_clks_init,
	},
	{
		.compatible = "amlogic, sm1-audio-clocks",
		.data		= &sm1_audio_clks_init,
	},
	{
		.compatible = "amlogic, tm2-audio-clocks",
		.data		= &tm2_audio_clks_init,
	},
	{
		.compatible = "amlogic, sc2-audio-clocks",
		.data       = &sc2_audio_clks_init,
	},
	{},
};
MODULE_DEVICE_TABLE(of, audio_clocks_of_match);

static int audio_clocks_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct clk **clks;
	struct clk_onecell_data *clk_data;
	void __iomem *clk_base;
	struct audio_clk_init *p_audioclk_init;
	int ret;

	p_audioclk_init = (struct audio_clk_init *)
		of_device_get_match_data(dev);
	if (!p_audioclk_init) {
		dev_warn_once(dev,
			"check whether to update audio clock chipinfo\n");
		return -EINVAL;
	}

	clk_base = of_iomap(np, 0);
	if (!clk_base) {
		dev_err(dev,
			"Unable to map clk base\n");
		return -ENXIO;
	}

	clk_data = devm_kmalloc(dev, sizeof(*clk_data), GFP_KERNEL);
	if (!clk_data)
		return -ENOMEM;

	clks = devm_kmalloc(dev,
			p_audioclk_init->clk_num * sizeof(*clks),
			GFP_KERNEL);
	if (!clks)
		return -ENOMEM;

	if (p_audioclk_init) {
		p_audioclk_init->clk_gates(clks, clk_base);
		p_audioclk_init->clks(clks, clk_base);
	}

	clk_data->clks = clks;
	clk_data->clk_num = p_audioclk_init->clk_num;

	ret = of_clk_add_provider(np, of_clk_src_onecell_get,
			clk_data);
	if (ret) {
		dev_err(dev, "%s fail ret: %d\n", __func__, ret);

		return ret;
	}

	pr_info("%s done\n", __func__);

	return 0;
}

static struct platform_driver audio_clocks_driver = {
	.driver = {
		.name           = DRV_NAME,
		.of_match_table = audio_clocks_of_match,
	},
	.probe  = audio_clocks_probe,
};

int __init audio_clocks_init(void)
{
	int ret;

	ret = platform_driver_register(&audio_clocks_driver);

	return ret;
}
core_initcall(audio_clocks_init);

MODULE_AUTHOR("Amlogic, Inc.");
MODULE_DESCRIPTION("Amlogic audio clocks ASoc driver");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:" DRV_NAME);
