/*
 * Amlogic Meson6 and Meson8 DWMAC glue layer
 *
 * Copyright (C) 2014 Beniamino Galvani <b.galvani@gmail.com>
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see <http://www.gnu.org/licenses/>.
 */

#include <linux/device.h>
#include <linux/ethtool.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/stmmac.h>
#ifdef CONFIG_AMLOGIC_ETH_PRIVE
#include <linux/bitops.h>
#include <linux/of_device.h>
#include <linux/gpio/consumer.h>
#include "dwmac1000.h"
#include "dwmac_dma.h"
#include <linux/amlogic/cpu_version.h>
#include <linux/rtnetlink.h>
#include <linux/workqueue.h>
#include <linux/jiffies.h>
#endif
#include "stmmac_platform.h"

#define ETHMAC_SPEED_10	BIT(1)

#ifdef CONFIG_AMLOGIC_ETH_PRIVE
/*if not g12a use genphy driver*/
/* if it's internal phy we will shutdown analog*/
static unsigned int is_internal_phy;
static unsigned int external_invert_flag;
/* Ethernet register for G12A PHY */
#define REG_ETH_REG1_OFFSET 0x4
#define ETH_PLL_CTL0 0x44
#define ETH_PLL_CTL1 0x48
#define ETH_PLL_CTL2 0x4C
#define ETH_PLL_CTL3 0x50
#define ETH_PLL_CTL4 0x54
#define ETH_PLL_CTL5 0x58
#define ETH_PLL_CTL6 0x5C
#define ETH_PLL_CTL7 0x60

#define ETH_PHY_CNTL0 0x80
#define ETH_PHY_CNTL1 0x84
#define ETH_PHY_CNTL2 0x88

#define	ETH_USE_EPHY BIT(5)
#define	ETH_EPHY_FROM_MAC BIT(6)

struct meson_dwmac_data {
	bool g12a_phy;
};

void __iomem *ee_reset_base;
unsigned int rst_mask;
struct platform_device *ppdev;
#endif

struct meson_dwmac {
	struct device	*dev;
	void __iomem	*reg;
#ifdef CONFIG_AMLOGIC_ETH_PRIVE
	const struct meson_dwmac_data *data;
	struct net_device *calibration_dev;
	struct delayed_work calibration_timeout;
	struct delayed_work calibration_reopen;
	bool calibration_supported;
	bool calibration_lease;
	bool calibration_phy_pending;
	int calibration_phy_page;
	bool calibration_applied;
	bool calibration_suspending;
	bool calibration_reopen_pending;
	int calibration_reopen_attempts;
	unsigned long calibration_expires;
	int calibration_error;
	int calibration_index;
	int calibration_accepted;
	int calibration_rejected;
	bool calibration_reopening;
	int calibration_interface;
	u32 calibration_default_mc;
	u32 calibration_default_delay;
	u32 calibration_default_index;
	u32 calibration_generation;
#endif
};

#ifdef CONFIG_AMLOGIC_ETH_PRIVE
/* The vendor numbering reverses the inversion order for the RX-delay banks. */
static u32 meson_calibration_mc(int index)
{
	return index >= 16 && index < 48 ? 0x1629 : 0x1621;
}
#endif

static void meson6_dwmac_fix_mac_speed(void *priv, unsigned int speed)
{
#ifdef CONFIG_AMLOGIC_ETH_PRIVE
	struct meson_dwmac *dwmac = priv;
	unsigned int val;

	if ((dwmac->data->g12a_phy) && (!is_internal_phy)) {
		if (dwmac->calibration_supported &&
		    dwmac->calibration_index >= 0) {
			val = meson_calibration_mc(dwmac->calibration_index);
			if (speed != SPEED_1000)
				val &= ~BIT(3);
			writel(val, dwmac->reg);
			return;
		}
		if (!external_invert_flag)
			return;
		val = readl(dwmac->reg);

		switch (speed) {
		case SPEED_10:
		case SPEED_100:
			val &= ~(1 << 3);
			break;
		case SPEED_1000:
			val |= (1 << 3);
		break;
		}

		writel(val, dwmac->reg);
	}
#else
	struct meson_dwmac *dwmac = priv;
	unsigned int val;
#ifdef CONFIG_AMLOGIC_ETH_PRIVE
	return;
#endif
	val = readl(dwmac->reg);

	switch (speed) {
	case SPEED_10:
		val &= ~ETHMAC_SPEED_100;
		break;
	case SPEED_100:
		val |= ETHMAC_SPEED_100;
		break;
	}

	writel(val, dwmac->reg);
#endif
}

#ifdef CONFIG_AMLOGIC_ETH_PRIVE
#define ETH_REG2_REVERSED BIT(28)
#define INTERNAL_PHY_ID 0x110181
#define PHY_ENABLE  BIT(31)
#define USE_PHY_IP  BIT(30)
#define CLK_IN_EN   BIT(29)
#define USE_PHY_MDI BIT(26)
#define LED_POLARITY  BIT(23)
#define ETH_REG3_19_RESVERD (0x9 << 16)
#define CFG_PHY_ADDR (0x8 << 8)
#define CFG_MODE (0x7 << 4)
#define CFG_EN_HIGH BIT(3)
#define ETH_REG3_2_RESERVED 0x7

/*these two store the define of wol in dts*/
extern unsigned int support_internal_phy_wol;
extern unsigned int support_external_phy_wol;
static unsigned int support_mac_wol;
static void __iomem *network_interface_setup(struct platform_device *pdev)
{
	struct device_node *np = pdev->dev.of_node;
	struct device *dev = &pdev->dev;
	struct gpio_desc *gdesc;
	struct gpio_desc *gdesc_z4;
	struct gpio_desc *gdesc_z5;
	struct pinctrl *pin_ctl;
	struct resource *res;
	u32 mc_val, cali_val, internal_phy;
	void __iomem *addr = NULL;
	void __iomem *PREG_ETH_REG0 = NULL;
	void __iomem *PREG_ETH_REG1 = NULL;
	void __iomem *PREG_ETH_REG2 = NULL;
	void __iomem *PREG_ETH_REG3 = NULL;
	void __iomem *PREG_ETH_REG4 = NULL;

	/*map reg0 and reg 1 addr.*/
	res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	if (!res) {
		dev_err(&pdev->dev, "Unable to get resource(%d)\n", __LINE__);
		return NULL;
	}

	addr = devm_ioremap_resource(dev, res);
	if (IS_ERR(addr)) {
		dev_err(&pdev->dev, "Unable to map base (%d)\n", __LINE__);
		return NULL;
	}

	PREG_ETH_REG0 = addr;
	PREG_ETH_REG1 = addr + 4;
	pr_debug("REG0:REG1 = %p :%p\n", PREG_ETH_REG0, PREG_ETH_REG1);

	if (!of_property_read_u32(np, "internal_phy", &internal_phy)) {
		res = platform_get_resource(pdev, IORESOURCE_MEM, 2);
		if (res) {
		addr = devm_ioremap_resource(dev, res);

		if (IS_ERR(addr)) {
			dev_err(&pdev->dev, "Unable to map %d\n", __LINE__);
			return NULL;
		}

		PREG_ETH_REG2 = addr;
		PREG_ETH_REG3 = addr + 4;
		PREG_ETH_REG4 = addr + 8;
		}
		if (internal_phy == 1) {
			pr_debug("internal phy\n");
			/*merge wol from 3.14 start*/
			if (of_property_read_u32(np,
						"wol",
						&support_internal_phy_wol))
				pr_debug("wol not set\n");
			else
				pr_debug("Ethernet :got wol %d .set it\n",
						support_internal_phy_wol);
			/*merge wol from 3.14 end*/

			/* Get mec mode & ting value  set it in cbus2050 */
			if (of_property_read_u32(np, "mc_val_internal_phy",
						 &mc_val)) {
			} else {
				writel(mc_val, PREG_ETH_REG0);
			}
			if (res) {
			writel(ETH_REG2_REVERSED | INTERNAL_PHY_ID,
			       PREG_ETH_REG2);
			writel(PHY_ENABLE | USE_PHY_IP | CLK_IN_EN |
					USE_PHY_MDI | LED_POLARITY |
					ETH_REG3_19_RESVERD	| CFG_PHY_ADDR |
					CFG_MODE | CFG_EN_HIGH |
					ETH_REG3_2_RESERVED, PREG_ETH_REG3);
			}
			pin_ctl = devm_pinctrl_get_select
				(&pdev->dev, "internal_eth_pins");
		} else {
			/* Get mec mode & ting value  set it in cbus2050 */
			if (of_property_read_u32(np, "mc_val_external_phy",
						 &mc_val)) {
			} else {
				writel(mc_val, PREG_ETH_REG0);
			}
			if (!of_property_read_u32(np, "cali_val", &cali_val))
				writel(cali_val, PREG_ETH_REG1);
			if (res) {
			writel(ETH_REG2_REVERSED | INTERNAL_PHY_ID,
			       PREG_ETH_REG2);
			writel(CLK_IN_EN | ETH_REG3_19_RESVERD	|
					CFG_PHY_ADDR | CFG_MODE | CFG_EN_HIGH |
					ETH_REG3_2_RESERVED, PREG_ETH_REG3);
			}
			/* pull reset pin for resetting phy  */
			gdesc = gpiod_get(&pdev->dev, "rst_pin",
					  GPIOD_FLAGS_BIT_DIR_OUT);
			gdesc_z4 = gpiod_get(&pdev->dev, "GPIOZ4_pin",
					     GPIOD_FLAGS_BIT_DIR_OUT);
			gdesc_z5 = gpiod_get(&pdev->dev, "GPIOZ5_pin",
					     GPIOD_FLAGS_BIT_DIR_OUT);
			if (!IS_ERR(gdesc) && !IS_ERR(gdesc_z4)) {
				gpiod_direction_output(gdesc_z4, 0);
				gpiod_direction_output(gdesc_z5, 0);
				gpiod_direction_output(gdesc, 0);
				mdelay(20);
				gpiod_direction_output(gdesc, 1);
				mdelay(100);
				gpiod_put(gdesc_z4);
				gpiod_put(gdesc_z5);
				pr_debug("Ethernet: gpio reset ok\n");
			}
			pin_ctl = devm_pinctrl_get_select
				(&pdev->dev, "external_eth_pins");
		}
	} else {
		pin_ctl = devm_pinctrl_get_select(&pdev->dev, "eth_pins");
	}

	res = platform_get_resource(pdev, IORESOURCE_MEM, 3);
	if (res) {
		addr = devm_ioremap(dev, res->start, resource_size(res));
		if (IS_ERR(addr)) {
			dev_err(&pdev->dev, "Unable to map %d\n", __LINE__);
			return NULL;
		}

		ee_reset_base = addr;
		pr_info(" ee eth reset:Addr = %p\n", ee_reset_base);
	} else {
		ee_reset_base = NULL;
		dev_err(&pdev->dev, "Unable to get resource(%d)\n", __LINE__);
	}
	pr_debug("Ethernet: pinmux setup ok\n");
	return PREG_ETH_REG0;
}

static int dwmac_meson_cfg_ctrl(void __iomem *base_addr,
				struct platform_device *pdev)
{
	void __iomem *ETH_PHY_config_addr = base_addr;
	unsigned int led_setting = 0;
	unsigned int phy_setting = 0x54147;
	/*config phyid should between  a 0~0xffffffff*/
	/*please don't use 44000181, this has been used by internal phy*/
	writel(0x33010180, ETH_PHY_config_addr + ETH_PHY_CNTL0);

	/*use_phy_smi | use_phy_ip | co_clkin from eth_phy_top*/
	writel(0x260, ETH_PHY_config_addr + ETH_PHY_CNTL2);
	/*led signal is inverted*/
	if (of_property_read_u32(pdev->dev.of_node,
				 "led_setting", &led_setting))
		led_setting = 0x41;
	else
		pr_info("load led setting as 0x%x\n", led_setting);

	phy_setting = (led_setting << 24) + (phy_setting & ~(0xff << 24));
	writel(phy_setting, ETH_PHY_config_addr + ETH_PHY_CNTL1);
	writel(phy_setting & ~(0x1 << 18), ETH_PHY_config_addr + ETH_PHY_CNTL1);
	writel(phy_setting, ETH_PHY_config_addr + ETH_PHY_CNTL1);
	/*wait phy to reset cause Power Up Reset need 5.2~2.6 ms*/
	mdelay(10);
	return 0;
}

static int dwmac_meson_cfg_pll(void __iomem *base_addr,
			       struct platform_device *pdev)
{
	void __iomem *ETH_PHY_config_addr = base_addr;
	u32 pll_val[3] = {0};

	of_property_read_u32_array(pdev->dev.of_node, "pll_val",
				   pll_val, sizeof(pll_val) / sizeof(u32));
	pr_info("wzh pll %x %x %x", pll_val[0], pll_val[1], pll_val[2]);

	writel(pll_val[0] | 0x30000000, ETH_PHY_config_addr + ETH_PLL_CTL0);
	writel(pll_val[1], ETH_PHY_config_addr + ETH_PLL_CTL1);
	writel(pll_val[2], ETH_PHY_config_addr + ETH_PLL_CTL2);
	writel(0x00000000, ETH_PHY_config_addr + ETH_PLL_CTL3);
	usleep_range(100, 200);
	writel(pll_val[0] | 0x10000000, ETH_PHY_config_addr + ETH_PLL_CTL0);
	return 0;
}

static int dwmac_meson_cfg_analog(void __iomem *base_addr,
				  struct platform_device *pdev)
{
	void __iomem *ETH_PHY_config_addr = base_addr;
	u32 analog_val[3] = {0};

	of_property_read_u32_array
				   (pdev->dev.of_node, "analog_val",
				   analog_val,
				   sizeof(analog_val) / sizeof(u32));
	pr_info("wzh analog %x %x %x", analog_val[0],
		analog_val[1], analog_val[2]);
	/*Analog*/
	writel(analog_val[0], ETH_PHY_config_addr + ETH_PLL_CTL5);
	writel(analog_val[1], ETH_PHY_config_addr + ETH_PLL_CTL6);
	writel(analog_val[2], ETH_PHY_config_addr + ETH_PLL_CTL7);

	return 0;
}

unsigned int  tx_amp_bl2;
unsigned int  enet_type;
/*for newer then g12a use this dts architecture for dts*/
void __iomem *phy_analog_config_addr;
/*sc2 need re-setup top*/
u32 mc_val;
u32 cali_val;
void __iomem *REG_ETH_reg0_addr;

#define CALIBRATION_REOPEN_TRIES 3
#define CALIBRATION_REOPEN_RETRIES 12

/* Caller holds phy->lock. The RTL8211F is initialized with the DT delay
 * on each open. On a live link only change the RX bit we own, never TX.
 */
static int meson_calibration_check(struct meson_dwmac *dwmac,
				   struct phy_device *phy, int index,
				   bool live, bool checked)
{
	int old = live && dwmac->calibration_index >= 0 ?
		  dwmac->calibration_index : (int)dwmac->calibration_default_index;
	int target = index >= 0 ? index : (int)dwmac->calibration_default_index;
	int page, rx, tx, next, ret, value;
	bool changed = false;

	if (!checked && !dwmac->calibration_phy_pending &&
	    (old >= 32) == (target >= 32))
		return 0;
	if (phy->phy_id != 0x001cc916 ||
	    (int)phy->interface != dwmac->calibration_interface)
		return -ENODEV;
	page = dwmac->calibration_phy_pending ? dwmac->calibration_phy_page :
	       phy_read(phy, 0x1f);
	if (page < 0)
		return page;

	ret = phy_write(phy, 0x1f, 0xd08);
	if (ret < 0)
		goto restore;
	rx = phy_read(phy, 0x15);
	tx = phy_read(phy, 0x11);
	if (rx < 0 || tx < 0) {
		ret = rx < 0 ? rx : tx;
		goto restore;
	}
	if ((tx & BIT(8)) || (checked && !dwmac->calibration_phy_pending &&
			      !!(rx & BIT(3)) != (old >= 32))) {
		ret = -EOPNOTSUPP;
		goto restore;
	}
	next = target >= 32 ? rx | BIT(3) : rx & ~BIT(3);
	if (next != rx) {
		/* Even a timed-out write may have reached the PHY. */
		changed = true;
		ret = phy_write(phy, 0x15, next);
		if (ret < 0)
			goto restore;
		value = phy_read(phy, 0x15);
		if (value != next) {
			ret = value < 0 ? value : -EIO;
			goto restore;
		}
	}
	ret = phy_write(phy, 0x1f, page);
	if (!ret) {
		dwmac->calibration_phy_pending = false;
		return 0;
	}
restore:
	/* Restore the prior setting before publishing any new MAC timing.
	 * On a second fault keep the original page for the watchdog retry.
	 */
	if (changed && (phy_write(phy, 0x1f, 0xd08) < 0 ||
			phy_write(phy, 0x15, rx) < 0 ||
			phy_read(phy, 0x15) != rx))
		dwmac->calibration_phy_pending = true;
	if (phy_write(phy, 0x1f, page) < 0)
		dwmac->calibration_phy_pending = true;
	if (dwmac->calibration_phy_pending)
		dwmac->calibration_applied = false;
	dwmac->calibration_phy_page = page;
	return ret;
}

/* Caller holds phy->lock, which also serializes fix_mac_speed() from adjust_link. */
static void meson_calibration_write(struct meson_dwmac *dwmac,
				    struct phy_device *phy, int index, bool live)
{
	u32 config = dwmac->calibration_default_mc;
	u32 delay = dwmac->calibration_default_delay;

	if (index >= 0) {
		config = meson_calibration_mc(index);
		delay = (index % 16) << 16;
	}
	/* A live link keeps the speed adjustment fix_mac_speed() already made. */
	if (live && phy->link) {
		if (index >= 0 && phy->speed != SPEED_1000)
			config &= ~BIT(3);
		else if (index < 0 && external_invert_flag)
			config = phy->speed == SPEED_1000 ?
				 config | BIT(3) : config & ~BIT(3);
	}
	writel(config, dwmac->reg);
	writel(delay, dwmac->reg + REG_ETH_REG1_OFFSET);
}

static int meson_calibration_init(void *data, struct phy_device *phy)
{
	struct meson_dwmac *dwmac = data;
	int ret;

	if (!dwmac->calibration_supported)
		return 0;
	dwmac->calibration_generation++;
	dwmac->calibration_applied = false;
	/* A normal open follows a down, which ends any earlier reopen sequence. */
	if (!dwmac->calibration_reopening)
		dwmac->calibration_reopen_attempts = 0;
	if (!phy) {
		/* Without a PHY nothing can be checked; run the vendor timing. */
		dwmac->calibration_index = -1;
		meson_calibration_write(dwmac, NULL, -1, false);
		ret = -ENODEV;
		goto report;
	}

	mutex_lock(&phy->lock);
	/* PHY initialization restores the DT timing before this hook. */
	dwmac->calibration_phy_pending = false;
	ret = 0;
	if (dwmac->calibration_index >= 0)
		ret = meson_calibration_check(dwmac, phy, dwmac->calibration_index,
					      false, true);
	if (ret && ret != -EOPNOTSUPP && dwmac->calibration_reopening &&
	    dwmac->calibration_reopen_attempts < CALIBRATION_REOPEN_RETRIES) {
		/* A quiet reopen retries later, keeping the accepted timing.
		 * Once the fast retries are used up, open with the vendor timing.
		 */
		mutex_unlock(&phy->lock);
		dwmac->calibration_error = ret;
		return ret;
	}
	if (ret == -EOPNOTSUPP) {
		/* Open with the vendor timing rather than failing the interface;
		 * the rejected index stays visible so Settings can explain it.
		 */
		dwmac->calibration_rejected = dwmac->calibration_index;
		if (dwmac->calibration_accepted == dwmac->calibration_index)
			dwmac->calibration_accepted = -1;
		dwmac->calibration_index = -1;
	} else if (ret) {
		/* A transient MDIO error: run the vendor timing for now but keep
		 * the accepted timing so a later profile write can restore it.
		 */
		dwmac->calibration_index = -1;
	} else if (dwmac->calibration_index >= 0) {
		dwmac->calibration_rejected = -1;
	}
	/* Always write, so a refused timing never leaves stale registers behind. */
	meson_calibration_write(dwmac, phy, dwmac->calibration_index, false);
	dwmac->calibration_applied = !ret;
	mutex_unlock(&phy->lock);
report:
	if (dwmac->calibration_phy_pending) {
		dwmac->calibration_lease = true;
		dwmac->calibration_expires = jiffies + 5 * HZ;
		mod_delayed_work(system_wq, &dwmac->calibration_timeout, 5 * HZ);
	}
	dwmac->calibration_error = ret;
	if (ret)
		dev_err(dwmac->dev, "Ethernet calibration apply failed: %d, rejected index %d\n",
			ret, dwmac->calibration_rejected);
	/* Calibration must never keep the interface from opening. */
	return 0;
}

/* Caller holds RTNL. True while resume has left the interface up but stopped. */
static bool meson_calibration_stopped(struct meson_dwmac *dwmac)
{
	struct net_device *ndev = dwmac->calibration_dev;
	struct stmmac_priv *priv = netdev_priv(ndev);

	return netif_running(ndev) && !priv->calibration_open;
}

static void meson_calibration_reopen_done(struct meson_dwmac *dwmac)
{
	dwmac->calibration_reopen_pending = false;
	dwmac->calibration_reopen_attempts = 0;
	cancel_delayed_work(&dwmac->calibration_reopen);
}

/* Caller holds RTNL. Quietly reopens an interface that resume left up but
 * stopped, retrying briefly, then every 5 s and finally every minute from
 * delayed work, so a transient DMA allocation failure does not leave onboard
 * Ethernet down until reboot. If the interface was taken down meanwhile,
 * the next dev_open() applies.
 */
static int meson_calibration_reopen(struct meson_dwmac *dwmac)
{
	struct net_device *ndev = dwmac->calibration_dev;
	int attempt, ret = 0;

	dwmac->calibration_reopening = true;
	for (attempt = 0; attempt < CALIBRATION_REOPEN_TRIES; attempt++) {
		if (!meson_calibration_stopped(dwmac))
			break;
		if (attempt)
			msleep(300);
		ret = ndev->netdev_ops->ndo_open(ndev);
		if (!ret)
			break;
	}
	dwmac->calibration_reopening = false;
	if (!ret) {
		meson_calibration_reopen_done(dwmac);
		return 0;
	}
	dwmac->calibration_applied = false;
	dwmac->calibration_error = ret;
	if (!dwmac->calibration_reopen_pending)
		dwmac->calibration_reopen_attempts = 0;
	dwmac->calibration_reopen_pending = true;
	if (dwmac->calibration_reopen_attempts < CALIBRATION_REOPEN_RETRIES) {
		dwmac->calibration_reopen_attempts++;
		mod_delayed_work(system_wq, &dwmac->calibration_reopen, 5 * HZ);
		return ret;
	}
	if (dwmac->calibration_reopen_attempts == CALIBRATION_REOPEN_RETRIES) {
		dwmac->calibration_reopen_attempts++;
		dev_err(dwmac->dev, "Ethernet calibration could not reopen interface: %d, retrying every minute\n", ret);
	}
	mod_delayed_work(system_wq, &dwmac->calibration_reopen, 60 * HZ);
	return ret;
}

/* Timing changes are written in place, like fix_mac_speed() does on link
 * changes, so a scan never tears down and reallocates the DMA rings.
 */
static int meson_calibration_switch(struct meson_dwmac *dwmac, int index,
				    bool checked)
{
	struct net_device *ndev = dwmac->calibration_dev;
	struct stmmac_priv *priv = netdev_priv(ndev);
	struct phy_device *phy = priv->phydev;
	int ret;

	if (dwmac->calibration_reopen_pending) {
		if (meson_calibration_stopped(dwmac)) {
			int staged = dwmac->calibration_index;

			dwmac->calibration_index = index;
			ret = meson_calibration_reopen(dwmac);
			/* A refused command must not stay staged for a later open. */
			if (ret)
				dwmac->calibration_index = staged;
			/* The reopen falls back to vendor timing if the PHY refuses this one. */
			else if (index >= 0 && dwmac->calibration_index != index)
				ret = dwmac->calibration_error ?: -EIO;
			return ret;
		}
		/* Reopened or closed meanwhile; switch normally below. */
		meson_calibration_reopen_done(dwmac);
	}
	if (!netif_running(ndev) || !phy) {
		/* PHY initialization resets the page and delay on the next open. */
		dwmac->calibration_phy_pending = false;
		dwmac->calibration_index = index;
		dwmac->calibration_applied = false;
		dwmac->calibration_rejected = -1;
		dwmac->calibration_error = 0;
		return 0;
	}
	mutex_lock(&phy->lock);
	ret = meson_calibration_check(dwmac, phy, index, true, checked);
	if (!ret) {
		dwmac->calibration_index = index;
		meson_calibration_write(dwmac, phy, index, true);
		dwmac->calibration_generation++;
		dwmac->calibration_applied = true;
		dwmac->calibration_rejected = -1;
	}
	mutex_unlock(&phy->lock);
	dwmac->calibration_error = ret;
	if (ret)
		dev_err(dwmac->dev, "Ethernet calibration apply failed: %d\n", ret);
	return ret;
}

/* A rollback across RX banks also restores the PHY delay. */
static int meson_calibration_restore(struct meson_dwmac *dwmac)
{
	return meson_calibration_switch(dwmac, dwmac->calibration_accepted, false);
}

static void meson_calibration_retry(struct work_struct *work)
{
	struct meson_dwmac *dwmac = container_of(to_delayed_work(work),
				struct meson_dwmac, calibration_reopen);
	int ret;

	rtnl_lock();
	if (!dwmac->calibration_reopen_pending)
		goto unlock;
	if (dwmac->calibration_suspending) {
		mod_delayed_work(system_wq, &dwmac->calibration_reopen, 5 * HZ);
		goto unlock;
	}
	if (!meson_calibration_stopped(dwmac)) {
		meson_calibration_reopen_done(dwmac);
		goto unlock;
	}
	if (!dwmac->calibration_lease)
		dwmac->calibration_index = dwmac->calibration_accepted;
	ret = meson_calibration_reopen(dwmac);
	dev_warn(dwmac->dev, "Ethernet calibration reopen retry: %d\n", ret);
unlock:
	rtnl_unlock();
}

static void meson_calibration_expire(struct work_struct *work)
{
	struct meson_dwmac *dwmac = container_of(to_delayed_work(work),
				struct meson_dwmac, calibration_timeout);
	unsigned long now;
	int ret;

	rtnl_lock();
	now = jiffies;
	if (dwmac->calibration_lease) {
		/* A running callback may have waited behind renewal or a new lease. */
		if (time_before(now, dwmac->calibration_expires)) {
			mod_delayed_work(system_wq, &dwmac->calibration_timeout,
					 dwmac->calibration_expires - now);
			goto unlock;
		}
		ret = meson_calibration_restore(dwmac);
		dwmac->calibration_lease = ret != 0;
		if (ret) {
			dwmac->calibration_expires = now + 5 * HZ;
			mod_delayed_work(system_wq, &dwmac->calibration_timeout, 5 * HZ);
		}
		dev_warn(dwmac->dev, "Ethernet calibration lease expired, rollback: %d\n", ret);
	}
unlock:
	rtnl_unlock();
}

static ssize_t ce_calibration_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct net_device *ndev = to_net_dev(dev);
	struct stmmac_priv *priv = netdev_priv(ndev);
	struct meson_dwmac *dwmac = priv->plat->bsp_priv;
	ssize_t count;

	rtnl_lock();
	count = scnprintf(buf, PAGE_SIZE,
		"{\"abi\":1,\"backend\":\"am6b-rtl8211f-v1\","
		"\"max_index\":63,\"index\":%d,\"default_index\":%u,\"lease\":%s,\"applied\":%s,"
		"\"error\":%d,\"generation\":%u,\"running\":%s,"
		"\"reopen_pending\":%s,\"rejected\":%d}\n",
		dwmac->calibration_index, dwmac->calibration_default_index,
		dwmac->calibration_lease ? "true" : "false",
		dwmac->calibration_applied ? "true" : "false",
		dwmac->calibration_error, dwmac->calibration_generation,
		netif_running(ndev) && priv->calibration_open ? "true" : "false",
		dwmac->calibration_reopen_pending &&
		meson_calibration_stopped(dwmac) ? "true" : "false",
		dwmac->calibration_rejected);
	rtnl_unlock();
	return count;
}

static ssize_t ce_calibration_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct net_device *ndev = to_net_dev(dev);
	struct stmmac_priv *priv = netdev_priv(ndev);
	struct meson_dwmac *dwmac = priv->plat->bsp_priv;
	bool setting = !strncmp(buf, "set ", 4);
	bool profile = !strncmp(buf, "profile ", 8);
	int index = -1, ret = 0;

	if ((setting || profile) &&
	    kstrtoint(buf + (setting ? 4 : 8), 10, &index))
		return -EINVAL;
	rtnl_lock();
	if (dwmac->calibration_suspending ||
	    (dwmac->calibration_phy_pending && !sysfs_streq(buf, "restore"))) {
		ret = -EBUSY;
		goto out;
	}
	if (sysfs_streq(buf, "begin")) {
		if (dwmac->calibration_lease) {
			ret = -EBUSY;
			goto out;
		}
		dwmac->calibration_accepted = dwmac->calibration_index;
		dwmac->calibration_lease = true;
	} else if (sysfs_streq(buf, "keepalive")) {
		if (!dwmac->calibration_lease)
			ret = -EINVAL;
	} else if (setting || profile) {
		if (index < 0 || index > 63 ||
		    (setting && !dwmac->calibration_lease) ||
		    (profile && dwmac->calibration_lease)) {
			ret = -EINVAL;
			goto out;
		}
		ret = meson_calibration_switch(dwmac, index, true);
		if (!ret && profile)
			dwmac->calibration_accepted = index;
	} else if (sysfs_streq(buf, "accept")) {
		if (!dwmac->calibration_lease || !dwmac->calibration_applied ||
		    dwmac->calibration_error || dwmac->calibration_phy_pending ||
		    !netif_running(ndev)) {
			ret = -EINVAL;
			goto out;
		}
		dwmac->calibration_accepted = dwmac->calibration_index;
		dwmac->calibration_lease = false;
	} else if (sysfs_streq(buf, "restore")) {
		if (!dwmac->calibration_lease) {
			ret = -EINVAL;
			goto out;
		}
		ret = meson_calibration_restore(dwmac);
		dwmac->calibration_lease = ret != 0;
	} else if (sysfs_streq(buf, "default")) {
		if (dwmac->calibration_lease) {
			ret = -EBUSY;
			goto out;
		}
		ret = meson_calibration_switch(dwmac, -1, false);
		if (!ret)
			dwmac->calibration_accepted = -1;
	} else {
		ret = -EINVAL;
	}
	/* A failed profile write may also need a watchdog rollback. */
	if (dwmac->calibration_phy_pending)
		dwmac->calibration_lease = true;
	/* Even a failed command gets a full lease window to restore or retry. */
	if (dwmac->calibration_lease) {
		dwmac->calibration_expires = jiffies + 10 * HZ;
		mod_delayed_work(system_wq, &dwmac->calibration_timeout, 10 * HZ);
	} else {
		cancel_delayed_work(&dwmac->calibration_timeout);
	}
out:
	rtnl_unlock();
	return ret ? ret : count;
}
static DEVICE_ATTR(ce_calibration, 0600, ce_calibration_show, ce_calibration_store);

static void meson_calibration_register(struct meson_dwmac *dwmac,
				       struct platform_device *pdev)
{
	struct net_device *ndev = platform_get_drvdata(pdev);
	struct stmmac_priv *priv = netdev_priv(ndev);
	struct phy_device *phy;
	struct device_node *root;
	struct resource *res;
	const char *model, *dt_id;
	u32 index;
	bool match, legacy_mode;

	if (!dwmac->data->g12a_phy || is_internal_phy || !dwmac->reg ||
	    !priv->mii || priv->plat->phy_addr < 0)
		return;
	/* This board's vendor DT omits phy-mode; retain its legacy representation. */
	legacy_mode = priv->plat->interface < 0 &&
		!of_find_property(pdev->dev.of_node, "phy-mode", NULL) &&
		!of_find_property(pdev->dev.of_node, "phy-connection-type", NULL);
	if (priv->plat->interface != PHY_INTERFACE_MODE_RGMII && !legacy_mode)
		return;
	root = of_find_node_by_path("/");
	if (!root)
		return;
	match = (of_device_is_compatible(root, "amlogic, g12b") ||
		 of_device_is_compatible(root, "amlogic,g12b")) &&
		!of_property_read_string(root, "model", &model) &&
		!strcmp(model, "UGOOS AM6B") &&
		!of_property_read_string(root, "amlogic-dt-id", &dt_id) &&
		!strcmp(dt_id, "g12b_AM6b_b4g");
	of_node_put(root);
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "eth_cfg");
	phy = mdiobus_get_phy(priv->mii, priv->plat->phy_addr);
	if (!match || !res || res->start != 0xff634540 ||
	    resource_size(res) < 8 || !phy || phy->phy_id != 0x001cc916 ||
	    of_property_read_u32(pdev->dev.of_node, "auto_cali_idx", &index) ||
	    index > 63)
		return;
	dwmac->calibration_dev = ndev;
	dwmac->calibration_default_mc = readl(dwmac->reg);
	dwmac->calibration_default_delay = readl(dwmac->reg + REG_ETH_REG1_OFFSET);
	dwmac->calibration_default_index = index;
	dwmac->calibration_interface = priv->plat->interface;
	dwmac->calibration_index = -1;
	dwmac->calibration_accepted = -1;
	dwmac->calibration_rejected = -1;
	dwmac->calibration_supported = true;
	INIT_DELAYED_WORK(&dwmac->calibration_timeout, meson_calibration_expire);
	INIT_DELAYED_WORK(&dwmac->calibration_reopen, meson_calibration_retry);
	priv->plat->calibration_init = meson_calibration_init;
	if (device_create_file(&ndev->dev, &dev_attr_ce_calibration)) {
		priv->plat->calibration_init = NULL;
		dwmac->calibration_supported = false;
		dev_err(&pdev->dev, "Unable to expose Ethernet calibration backend\n");
	}
}

static void __iomem *g12a_network_interface_setup(struct platform_device *pdev)
{
	struct device_node *np = pdev->dev.of_node;
	struct device *dev = &pdev->dev;
	struct pinctrl *pin_ctl;
	struct resource *res = NULL;
//	u32 mc_val;
//	u32 cali_val;
	void __iomem *addr = NULL;
//	void __iomem *REG_ETH_reg0_addr = NULL;
	void __iomem *ETH_PHY_config_addr = NULL;
	void __iomem *tx_amp_src = NULL;
	u32 internal_phy = 0;
	int auto_cali_idx = -1;
	is_internal_phy = 0;
	external_invert_flag = 0;

	ppdev = pdev;
	pr_debug("g12a_network_interface_setup\n");
	/*map PRG_ETH_REG */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "eth_cfg");
	if (!res) {
		dev_err(&pdev->dev, "Unable to get resource(%d)\n", __LINE__);
		return NULL;
	}

	addr = devm_ioremap_resource(dev, res);
	if (IS_ERR(addr)) {
		dev_err(&pdev->dev, "Unable to map base (%d)\n", __LINE__);
		return NULL;
	}

	REG_ETH_reg0_addr = addr;

	/*map ETH_RESET address*/
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "eth_reset");
	if (!res) {
		dev_err(&pdev->dev, "Unable to get resource(%d)\n", __LINE__);
		ee_reset_base = NULL;
	} else {
		addr = devm_ioremap(dev, res->start, resource_size(res));
		if (IS_ERR(addr)) {
			dev_err(&pdev->dev, "Unable to map reset base\n");
			return NULL;
		}
		ee_reset_base = addr;
	}

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "tx_amp_src");
	if (!res) {
		pr_info("tx_amp_src not setup\n");
	} else {
		tx_amp_src = devm_ioremap_resource(dev, res);
		if (IS_ERR(addr)) {
			dev_err(&pdev->dev,
				"cat't map tx_amp (%d)\n", __LINE__);
			return NULL;
		}
		tx_amp_bl2 = readl(tx_amp_src);
	}

	/*map ETH_PLL address*/
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "eth_pll");
	if (!res) {
		dev_err(&pdev->dev, "Unable to get resource(%d)\n", __LINE__);
		return NULL;
	}

	addr = devm_ioremap_resource(dev, res);
	if (IS_ERR(addr)) {
		dev_err(&pdev->dev, "Unable to map clk base (%d)\n", __LINE__);
		return NULL;
	}

	ETH_PHY_config_addr = addr;
	phy_analog_config_addr = addr;
	/*PRG_ETH_REG0*/
	if (of_property_read_u32(np, "mc_val", &mc_val))
		pr_info("Miss mc_val for REG0\n");
	else
		writel(mc_val, REG_ETH_reg0_addr);

	if (of_property_read_u32(np, "rst_mask", &rst_mask))
		pr_info("no rst_mask setting\n");

	if (of_property_read_u32(np, "enet_type", &enet_type))
		pr_info("default enet type as 0\n");

	/*read phy option*/
	if (of_property_read_u32(np, "internal_phy", &internal_phy) != 0) {
		pr_info("Dts miss internal_phy item\n");
		return REG_ETH_reg0_addr;
	}

	is_internal_phy = internal_phy;
	/* Config G12A internal PHY */
	if (internal_phy) {
		/*mac wol*/
		if (of_property_read_u32(np, "mac_wol",
					 &support_mac_wol))
			pr_info("MAC wol not set\n");
		/*PLL*/
		dwmac_meson_cfg_pll(ETH_PHY_config_addr, pdev);
		dwmac_meson_cfg_analog(ETH_PHY_config_addr, pdev);
		dwmac_meson_cfg_ctrl(ETH_PHY_config_addr, pdev);
		pin_ctl = devm_pinctrl_get_select
			(&pdev->dev, "internal_eth_pins");
		return REG_ETH_reg0_addr;
	}

	/*config extern phy*/
	if (internal_phy == 0) {
		if (of_property_read_u32(np, "auto_cali_idx", &auto_cali_idx))
			pr_info("read auto_cali_idx fail\n");
		else
			pr_info("auto_cali_idx %d\n", auto_cali_idx);

		if (auto_cali_idx != -1 && auto_cali_idx < 64) {
			external_tx_delay = 0;
			if ((auto_cali_idx >= 16) && (auto_cali_idx <= 47))
				mc_val = 0x1629;
			else
				mc_val = 0x1621;

			if (auto_cali_idx >= 32)
				external_rx_delay = 1;
			else
				external_rx_delay = 0;
			writel(mc_val, REG_ETH_reg0_addr);
		} else {
		if (of_property_read_u32(np, "tx_delay", &external_tx_delay))
			pr_debug("set exphy tx delay\n");
		if (of_property_read_u32(np, "rx_delay", &external_rx_delay))
			pr_debug("set exphy rx delay\n");
		}

		if (mc_val & (1 << 3))
			external_invert_flag = 1;
		/* only exphy support wol since g12a*/
		/*we enable/disable wol with item in dts with "wol=<1>"*/
		if (of_property_read_u32(np, "wol",
						&support_external_phy_wol))
			pr_debug("exphy wol not set\n");
		else
			pr_debug("exphy Ethernet :got wol %d .set it\n",
						support_external_phy_wol);

		/*switch to extern phy*/
		writel(0x0, ETH_PHY_config_addr + ETH_PHY_CNTL2);

		if (auto_cali_idx > 0 && auto_cali_idx < 64) {
			cali_val = ((auto_cali_idx % 16) << 16);
			writel(cali_val, REG_ETH_reg0_addr +
				REG_ETH_REG1_OFFSET);
		} else {
			/*set PRG_ETH_REG1 for exphy delay*/
			if (of_property_read_u32(np, "cali_val", &cali_val))
				pr_info("Not set  cali_val for REG1\n");
			else
				writel(cali_val, REG_ETH_reg0_addr +
						REG_ETH_REG1_OFFSET);
		}
		pin_ctl = devm_pinctrl_get_select
			(&pdev->dev, "external_eth_pins");
		return REG_ETH_reg0_addr;
	}

	return REG_ETH_reg0_addr;
}

static int dwmac_meson_disable_analog(struct device *dev)
{
	writel(0x00000000, phy_analog_config_addr + 0x0);
	writel(0x003e0000, phy_analog_config_addr + 0x4);
	writel(0x12844008, phy_analog_config_addr + 0x8);
	writel(0x0800a40c, phy_analog_config_addr + 0xc);
	writel(0x00000000, phy_analog_config_addr + 0x10);
	writel(0x031d161c, phy_analog_config_addr + 0x14);
	writel(0x00001683, phy_analog_config_addr + 0x18);
	writel(0x09c0040a, phy_analog_config_addr + 0x44);
	return 0;
}

static int dwmac_meson_recover_analog(struct device *dev)
{
	pr_info("recover %p\n", phy_analog_config_addr);

	writel(0x19c0040a, phy_analog_config_addr + 0x44);
	writel(0x0, phy_analog_config_addr + 0x4);
	return 0;
}

static int meson6_dwmac_suspend(struct device *dev)
{
	int ret;
	struct net_device *ndev = dev_get_drvdata(dev);
	struct stmmac_priv *priv = netdev_priv(ndev);
	struct meson_dwmac *dwmac = priv->plat->bsp_priv;
	/*shudown internal phy analog*/
	struct pinctrl *pin_ctrl;
	struct pinctrl_state *turnoff_tes = NULL;

	rtnl_lock();
	if (dwmac->calibration_lease) {
		rtnl_unlock();
		return -EBUSY;
	}
	dwmac->calibration_suspending = true;
	rtnl_unlock();
	/*shudown internal phy analog*/
	pr_info("suspend inter = %d\n", is_internal_phy);
	if ((is_internal_phy) && (support_mac_wol == 0)) {
		/*turn off led*/
		pin_ctrl = devm_pinctrl_get(dev);
		if (IS_ERR_OR_NULL(pin_ctrl)) {
		/*led will not work*/
			pr_info("pinctrl is null\n");
		} else {
			turnoff_tes = pinctrl_lookup_state
					(pin_ctrl, "internal_gpio_pins");
			if (IS_ERR_OR_NULL(turnoff_tes))
				pr_info("Not support gpio low\n");
			else
				pinctrl_select_state(pin_ctrl, turnoff_tes);

			devm_pinctrl_put(pin_ctrl);
			pin_ctrl = NULL;
		}
		dwmac_meson_disable_analog(dev);
	}
	ret = stmmac_pltfr_suspend(dev);
	if (ret) {
		rtnl_lock();
		dwmac->calibration_suspending = false;
		rtnl_unlock();
	}

	return ret;
}
static int meson6_dwmac_resume(struct device *dev)
{
	int ret;
	struct net_device *ndev = dev_get_drvdata(dev);
	struct stmmac_priv *priv = netdev_priv(ndev);
	struct meson_dwmac *dwmac = priv->plat->bsp_priv;
	struct pinctrl *pin_ctrl;
	struct pinctrl_state *turnon_tes = NULL;
	pr_info("resuem inter = %d\n", is_internal_phy);
	if ((ee_reset_base) && (support_mac_wol == 0)) {
		if (rst_mask != 0) {
			writel((1 << rst_mask), (void __iomem	*)
				(unsigned long)ee_reset_base);
		} else {
			writel((1 << 11), (void __iomem	*)
				(unsigned long)ee_reset_base);
		}
	}
	/*sc2 will reset top*/
	if (enet_type == 3) {
		writel(mc_val, REG_ETH_reg0_addr);
		writel(cali_val, REG_ETH_reg0_addr +
				REG_ETH_REG1_OFFSET);
	}

	if ((is_internal_phy) && (support_mac_wol == 0)) {
		pin_ctrl = devm_pinctrl_get(dev);
		if (IS_ERR_OR_NULL(pin_ctrl)) {
			pr_info("pinctrl is null\n");
		} else {
			turnon_tes = pinctrl_lookup_state
					(pin_ctrl, "internal_eth_pins");
			pinctrl_select_state(pin_ctrl, turnon_tes);
			devm_pinctrl_put(pin_ctrl);
			pin_ctrl = NULL;
		}
		if (!ee_reset_base) {
			dwmac_meson_recover_analog(dev);
		} else {
			dwmac_meson_cfg_pll(phy_analog_config_addr, ppdev);
			dwmac_meson_cfg_analog(phy_analog_config_addr, ppdev);
			dwmac_meson_cfg_ctrl(phy_analog_config_addr, ppdev);
		}
	}
	/* stmmac_resume() reopens like a quiet reopen: a transient PHY error
	 * fails it, so the retry below keeps the accepted timing.
	 */
	dwmac->calibration_reopening = dwmac->calibration_supported;
	/* Each resume starts with a fresh fast-retry budget. */
	dwmac->calibration_reopen_attempts = 0;
	ret = stmmac_pltfr_resume(dev);
	rtnl_lock();
	dwmac->calibration_reopening = false;
	dwmac->calibration_suspending = false;
	/* stmmac_resume() reopens through calibration; do not stay stopped on failure. */
	if (dwmac->calibration_supported && netif_running(ndev) &&
	    !priv->calibration_open)
		ret = meson_calibration_reopen(dwmac);
	rtnl_unlock();
	return ret;
}
EXPORT_SYMBOL_GPL(meson6_dwmac_resume);

void meson6_dwmac_shutdown(struct platform_device *pdev)
{
	struct net_device *ndev = platform_get_drvdata(pdev);
	struct stmmac_priv *priv = netdev_priv(ndev);
	struct pinctrl *pin_ctrl;
	struct pinctrl_state *turnoff_tes = NULL;

	/*shudown internal phy analog*/
	if (is_internal_phy) {
		pin_ctrl = devm_pinctrl_get(&pdev->dev);
		if (IS_ERR_OR_NULL(pin_ctrl)) {
			pr_info("pinctrl is null\n");
		} else {
			turnoff_tes = pinctrl_lookup_state
					(pin_ctrl, "internal_gpio_pins");
			if (IS_ERR_OR_NULL(turnoff_tes))
				pr_info("Not support gpio low\n");
			else
				pinctrl_select_state(pin_ctrl, turnoff_tes);

			//pinctrl_select_state(pin_ctrl, turnoff_tes);
			devm_pinctrl_put(pin_ctrl);
			pin_ctrl = NULL;
		}
		dwmac_meson_disable_analog(&pdev->dev);
	}
	//stmmac_release(ndev);
	//stmmac_pltfr_suspend(&pdev->dev);
	if (priv->phydev) {
		if (priv->phydev->drv->remove)
			priv->phydev->drv->remove(ndev->phydev);
		else{
			pr_info("gen_suspend\n");
			genphy_suspend(ndev->phydev);
		}
	}
	stmmac_pltfr_suspend(&pdev->dev);
}

#endif
static int meson6_dwmac_probe(struct platform_device *pdev)
{
	struct plat_stmmacenet_data *plat_dat;
	struct stmmac_resources stmmac_res;
	struct meson_dwmac *dwmac;
	int ret;

	ret = stmmac_get_platform_resources(pdev, &stmmac_res);
	if (ret)
		return ret;

	plat_dat = stmmac_probe_config_dt(pdev, &stmmac_res.mac);
	if (IS_ERR(plat_dat))
		return PTR_ERR(plat_dat);

	dwmac = devm_kzalloc(&pdev->dev, sizeof(*dwmac), GFP_KERNEL);
	if (!dwmac) {
		ret = -ENOMEM;
		goto err_remove_config_dt;
	}
	dwmac->dev = &pdev->dev;

#ifdef CONFIG_AMLOGIC_ETH_PRIVE
	dwmac->data = (const struct meson_dwmac_data *)
			of_device_get_match_data(&pdev->dev);

	if (dwmac->data->g12a_phy)
		dwmac->reg = g12a_network_interface_setup(pdev);
	else
		dwmac->reg = network_interface_setup(pdev);
	/* Custom initialisation (if needed) */
	if (plat_dat->init) {
		ret = plat_dat->init(pdev, plat_dat->bsp_priv);
		if (ret)
			return ret;
	}
#else
	struct resource *res;
	res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	dwmac->reg = devm_ioremap_resource(&pdev->dev, res);
	if (IS_ERR(dwmac->reg)) {
		ret = PTR_ERR(dwmac->reg);
		goto err_remove_config_dt;
	}
#endif
	plat_dat->bsp_priv = dwmac;
	plat_dat->fix_mac_speed = meson6_dwmac_fix_mac_speed;

	ret = stmmac_dvr_probe(&pdev->dev, plat_dat, &stmmac_res);
	if (ret)
		goto err_remove_config_dt;
#ifdef CONFIG_AMLOGIC_ETH_PRIVE
	meson_calibration_register(dwmac, pdev);
#endif
	if (support_mac_wol)
		device_init_wakeup(&pdev->dev, 1);
	return 0;

err_remove_config_dt:
	stmmac_remove_config_dt(pdev, plat_dat);

	return ret;
}

static int meson6_dwmac_remove(struct platform_device *pdev)
{
#ifdef CONFIG_AMLOGIC_ETH_PRIVE
	struct net_device *ndev = platform_get_drvdata(pdev);
	struct stmmac_priv *priv = netdev_priv(ndev);
	struct meson_dwmac *dwmac = priv->plat->bsp_priv;

	if (dwmac->calibration_supported) {
		device_remove_file(&ndev->dev, &dev_attr_ce_calibration);
		cancel_delayed_work_sync(&dwmac->calibration_timeout);
		cancel_delayed_work_sync(&dwmac->calibration_reopen);
	}
#endif
	return stmmac_pltfr_remove(pdev);
}

#ifdef CONFIG_AMLOGIC_ETH_PRIVE
static const struct meson_dwmac_data gxbb_dwmac_data = {
	.g12a_phy	= false,
};

static const struct meson_dwmac_data g12a_dwmac_data = {
	.g12a_phy	= true,
};
#endif
static const struct of_device_id meson6_dwmac_match[] = {
#ifdef CONFIG_AMLOGIC_ETH_PRIVE
	{
		.compatible	= "amlogic, meson6-dwmac",
		.data		= &gxbb_dwmac_data,
	},
	{
		.compatible	= "amlogic, gxbb-eth-dwmac",
		.data		= &gxbb_dwmac_data,
	},
	{
		.compatible	= "amlogic, g12a-eth-dwmac",
		.data		= &g12a_dwmac_data,
	},
#else
	{ .compatible = "amlogic,meson6-dwmac" },
	{ .compatible = "amlogic, gxbb-eth-dwmac" },
#endif
	{ }
};
MODULE_DEVICE_TABLE(of, meson6_dwmac_match);

#ifdef CONFIG_AMLOGIC_ETH_PRIVE
SIMPLE_DEV_PM_OPS(stmmac_pltfr_pm_ops, meson6_dwmac_suspend,
		  meson6_dwmac_resume);
#endif
static struct platform_driver meson6_dwmac_driver = {
	.probe  = meson6_dwmac_probe,
	.remove = meson6_dwmac_remove,
#ifdef CONFIG_AMLOGIC_ETH_PRIVE
	.shutdown = meson6_dwmac_shutdown,
#endif
	.driver = {
		.name           = "meson6-dwmac",
		.pm		= &stmmac_pltfr_pm_ops,
		.of_match_table = meson6_dwmac_match,
	},
};
module_platform_driver(meson6_dwmac_driver);

MODULE_AUTHOR("Beniamino Galvani <b.galvani@gmail.com>");
MODULE_DESCRIPTION("Amlogic Meson6 and Meson8 DWMAC glue layer");
MODULE_LICENSE("GPL v2");
