// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright 2015 Freescale Semiconductor, Inc.
 *
 * DWC3 controller driver
 *
 * Author: Ramneek Mehresh<ramneek.mehresh@freescale.com>
 */

#include <clk.h>
#include <apple_tunable.h>
#include <linux/bitfield.h>
#include <dm.h>
#include <generic-phy.h>
#include <log.h>
#include <reset.h>
#include <usb.h>
#include <dwc3-uboot.h>
#include <linux/delay.h>

#include <usb/xhci.h>
#include <asm/io.h>
#include <linux/usb/dwc3.h>
#include <linux/usb/otg.h>

struct xhci_dwc3_plat {
	struct clk_bulk clks;
	struct phy_bulk phys;
	struct reset_ctl_bulk resets;
};

void dwc3_set_mode(struct dwc3 *dwc3_reg, u32 mode)
{
	clrsetbits_le32(&dwc3_reg->g_ctl,
			DWC3_GCTL_PRTCAPDIR(DWC3_GCTL_PRTCAP_OTG),
			DWC3_GCTL_PRTCAPDIR(mode));
}

static void dwc3_phy_reset(struct dwc3 *dwc3_reg)
{
	/* Assert USB3 PHY reset */
	setbits_le32(&dwc3_reg->g_usb3pipectl[0], DWC3_GUSB3PIPECTL_PHYSOFTRST);

	/* Assert USB2 PHY reset */
	setbits_le32(&dwc3_reg->g_usb2phycfg, DWC3_GUSB2PHYCFG_PHYSOFTRST);

	mdelay(100);

	/* Clear USB3 PHY reset */
	clrbits_le32(&dwc3_reg->g_usb3pipectl[0], DWC3_GUSB3PIPECTL_PHYSOFTRST);

	/* Clear USB2 PHY reset */
	clrbits_le32(&dwc3_reg->g_usb2phycfg, DWC3_GUSB2PHYCFG_PHYSOFTRST);
}

void dwc3_core_soft_reset(struct dwc3 *dwc3_reg)
{
	/* Before Resetting PHY, put Core in Reset */
	setbits_le32(&dwc3_reg->g_ctl, DWC3_GCTL_CORESOFTRESET);

	/* reset USB3 phy - if required */
	dwc3_phy_reset(dwc3_reg);

	mdelay(100);

	/* After PHYs are stable we can take Core out of reset state */
	clrbits_le32(&dwc3_reg->g_ctl, DWC3_GCTL_CORESOFTRESET);
}

int dwc3_core_init(struct dwc3 *dwc3_reg)
{
	u32 reg;
	u32 revision;
	unsigned int dwc3_hwparams1;

	revision = readl(&dwc3_reg->g_snpsid);
	/* This should read as U3 followed by revision number */
	if ((revision & DWC3_GSNPSID_MASK) != 0x55330000 &&
	    (revision & DWC3_GSNPSID_MASK) != 0x33310000) {
		puts("this is not a DesignWare USB3 DRD Core\n");
		return -1;
	}

	dwc3_core_soft_reset(dwc3_reg);

	dwc3_hwparams1 = readl(&dwc3_reg->g_hwparams1);

	reg = readl(&dwc3_reg->g_ctl);
	reg &= ~DWC3_GCTL_SCALEDOWN_MASK;
	reg &= ~DWC3_GCTL_DISSCRAMBLE;
	switch (DWC3_GHWPARAMS1_EN_PWROPT(dwc3_hwparams1)) {
	case DWC3_GHWPARAMS1_EN_PWROPT_CLK:
		reg &= ~DWC3_GCTL_DSBLCLKGTNG;
		break;
	default:
		debug("No power optimization available\n");
	}

	/*
	 * WORKAROUND: DWC3 revisions <1.90a have a bug
	 * where the device can fail to connect at SuperSpeed
	 * and falls back to high-speed mode which causes
	 * the device to enter a Connect/Disconnect loop
	 */
	if ((revision & DWC3_REVISION_MASK) < 0x190a)
		reg |= DWC3_GCTL_U2RSTECN;

	writel(reg, &dwc3_reg->g_ctl);

	return 0;
}

void dwc3_set_fladj(struct dwc3 *dwc3_reg, u32 val)
{
	setbits_le32(&dwc3_reg->g_fladj, GFLADJ_30MHZ_REG_SEL |
			GFLADJ_30MHZ(val));
}

#if CONFIG_IS_ENABLED(DM_USB)
static int xhci_dwc3_reset_init(struct udevice *dev,
				struct xhci_dwc3_plat *plat)
{
	int ret;

	ret = reset_get_bulk(dev, &plat->resets);
	if (ret == -ENOTSUPP || ret == -ENOENT)
		return 0;
	else if (ret)
		return ret;

	/* The Neo USB2 host/device selection latches while powered off. */
	if (device_is_compatible(dev, "apple,t8140-dwc3")) {
		ret = reset_assert_bulk(&plat->resets);
		if (ret)
			return ret;
	}
	ret = reset_deassert_bulk(&plat->resets);
	if (ret) {
		reset_release_bulk(&plat->resets);
		return ret;
	}

	return 0;
}

static int xhci_dwc3_clk_init(struct udevice *dev,
			      struct xhci_dwc3_plat *plat)
{
	int ret;

	ret = clk_get_bulk(dev, &plat->clks);
	if (ret == -ENOSYS || ret == -ENOENT)
		return 0;
	if (ret)
		return ret;

	ret = clk_enable_bulk(&plat->clks);
	if (ret) {
		clk_release_bulk(&plat->clks);
		return ret;
	}

	return 0;
}

/* T8130's suspend-clock handoff is not represented by a clock provider yet.
 * Use the already-qualified Neo Linux fallback, preserving the other fields.
 */
#define APPLE_DWC3_PWRDNSCALE_MASK GENMASK(31, 19)
#define APPLE_DWC3_PWRDNSCALE_NATIVE 13

/* Existing Linux dwc3-apple.c CIO timing configuration. */
#define APPLE_DWC3_CIO_LFPS_OFFSET 0x38
#define APPLE_DWC3_CIO_LFPS_VALUE 0x0f800f80
#define APPLE_DWC3_CIO_BW_OFFSET 0x3c
#define APPLE_DWC3_CIO_BW_VALUE 0x0fc00fc0
#define APPLE_DWC3_CIO_LINK_TIMER 0x40
#define APPLE_DWC3_CIO_HP_TIMER GENMASK(23, 16)
#define APPLE_DWC3_CIO_LC_TIMER GENMASK(15, 8)
#define APPLE_DWC3_CIO_ENTRY_TIMER GENMASK(7, 0)
#define APPLE_DWC3_CIO_HP_TIMER_VALUE 0x14
#define APPLE_DWC3_CIO_LC_TIMER_VALUE 0xa
#define APPLE_DWC3_CIO_ENTRY_TIMER_VALUE 0x10

static int apple_dwc3_host_tunables(struct udevice *dev, struct dwc3 *regs)
{
	fdt_addr_t addr;
	fdt_size_t size;
	int ret;

	if (!device_is_compatible(dev, "apple,t8140-dwc3"))
		return 0;
	addr = dev_read_addr_size_name(dev, "dwc3-core", &size);
	if (addr == FDT_ADDR_T_NONE || size <= DWC3_REG_OFFSET)
		return -EINVAL;
	ret = apple_tunable_apply(dev, "apple,tunable-host", (void *)regs,
				  size - DWC3_REG_OFFSET);
	if (ret)
		return ret;
	if (dev_read_prop(dev, "apple,tunable-cfg-host", NULL)) {
		addr = dev_read_addr_size_name(dev, "dwc3-cfg", &size);
		if (addr == FDT_ADDR_T_NONE)
			return -EINVAL;
		ret = apple_tunable_apply(dev, "apple,tunable-cfg-host",
					  (void *)addr, size);
		if (ret)
			return ret;
	}
	addr = dev_read_addr_size_name(dev, "dwc3-apple", &size);
	if (addr == FDT_ADDR_T_NONE || size < APPLE_DWC3_CIO_LINK_TIMER + sizeof(u32))
		return -EINVAL;
	writel(APPLE_DWC3_CIO_LFPS_VALUE, (void *)addr + APPLE_DWC3_CIO_LFPS_OFFSET);
	writel(APPLE_DWC3_CIO_BW_VALUE, (void *)addr + APPLE_DWC3_CIO_BW_OFFSET);
	clrsetbits_le32((void *)addr + APPLE_DWC3_CIO_LINK_TIMER,
		APPLE_DWC3_CIO_HP_TIMER | APPLE_DWC3_CIO_LC_TIMER | APPLE_DWC3_CIO_ENTRY_TIMER,
		FIELD_PREP(APPLE_DWC3_CIO_HP_TIMER, APPLE_DWC3_CIO_HP_TIMER_VALUE) |
		FIELD_PREP(APPLE_DWC3_CIO_LC_TIMER, APPLE_DWC3_CIO_LC_TIMER_VALUE) |
		FIELD_PREP(APPLE_DWC3_CIO_ENTRY_TIMER, APPLE_DWC3_CIO_ENTRY_TIMER_VALUE));
	clrsetbits_le32(&regs->g_ctl, APPLE_DWC3_PWRDNSCALE_MASK,
			FIELD_PREP(APPLE_DWC3_PWRDNSCALE_MASK,
				   APPLE_DWC3_PWRDNSCALE_NATIVE));
	return 0;
}

static int xhci_dwc3_probe(struct udevice *dev)
{
	struct xhci_hcor *hcor;
	struct xhci_hccr *hccr;
	struct dwc3 *dwc3_reg;
	enum usb_dr_mode dr_mode;
	struct xhci_dwc3_plat *plat = dev_get_plat(dev);
	const char *phy;
	u32 reg;
	int ret;

	ret = xhci_dwc3_reset_init(dev, plat);
	if (ret)
		return ret;

	ret = xhci_dwc3_clk_init(dev, plat);
	if (ret)
		goto release_resets;

	hccr = (struct xhci_hccr *)((uintptr_t)dev_remap_addr(dev));
	hcor = (struct xhci_hcor *)((uintptr_t)hccr +
			HC_LENGTH(xhci_readl(&(hccr)->cr_capbase)));

	ret = dwc3_setup_phy(dev, &plat->phys);
	if (ret && (ret != -ENOTSUPP))
		goto release_clocks;

	dwc3_reg = (struct dwc3 *)((char *)(hccr) + DWC3_REG_OFFSET);

	ret = dwc3_core_init(dwc3_reg);
	if (ret)
		goto shutdown_phy;
	ret = apple_dwc3_host_tunables(dev, dwc3_reg);
	if (ret)
		goto shutdown_phy;

	/* Set dwc3 usb2 phy config */
	reg = readl(&dwc3_reg->g_usb2phycfg[0]);

	phy = dev_read_string(dev, "phy_type");
	if (phy && strcmp(phy, "utmi_wide") == 0) {
		reg |= DWC3_GUSB2PHYCFG_PHYIF;
		reg &= ~DWC3_GUSB2PHYCFG_USBTRDTIM_MASK;
		reg |= DWC3_GUSB2PHYCFG_USBTRDTIM_16BIT;
	}

	if (dev_read_bool(dev, "snps,dis_enblslpm_quirk"))
		reg &= ~DWC3_GUSB2PHYCFG_ENBLSLPM;

	if (dev_read_bool(dev, "snps,dis-u2-freeclk-exists-quirk"))
		reg &= ~DWC3_GUSB2PHYCFG_U2_FREECLK_EXISTS;

	if (dev_read_bool(dev, "snps,dis_u2_susphy_quirk"))
		reg &= ~DWC3_GUSB2PHYCFG_SUSPHY;

	writel(reg, &dwc3_reg->g_usb2phycfg[0]);

	dr_mode = usb_get_dr_mode(dev_ofnode(dev));
	if (dr_mode == USB_DR_MODE_OTG &&
	    dev_read_bool(dev, "usb-role-switch")) {
		dr_mode = usb_get_role_switch_default_mode(dev_ofnode(dev));
		if (dr_mode == USB_DR_MODE_UNKNOWN)
			dr_mode = USB_DR_MODE_OTG;
	}
	if (dr_mode == USB_DR_MODE_UNKNOWN)
		/* by default set dual role mode to HOST */
		dr_mode = USB_DR_MODE_HOST;

	dwc3_set_mode(dwc3_reg, dr_mode);
	if (device_is_compatible(dev, "apple,t8140-dwc3")) {
		setbits_le32(&dwc3_reg->g_usb2phycfg[0], DWC3_GUSB2PHYCFG_SUSPHY);
		setbits_le32(&dwc3_reg->g_usb3pipectl[0], DWC3_GUSB3PIPECTL_SUSPHY);
	}

	ret = xhci_register(dev, hccr, hcor);
	if (!ret)
		return 0;
shutdown_phy:
	dwc3_shutdown_phy(dev, &plat->phys);
release_clocks:
	clk_release_bulk(&plat->clks);
release_resets:
	reset_release_bulk(&plat->resets);
	return ret;
}

static int xhci_dwc3_remove(struct udevice *dev)
{
	struct xhci_dwc3_plat *plat = dev_get_plat(dev);

	int ret;

	/* Stop DMA before withdrawing its PHY clocks and reset resources. */
	ret = xhci_deregister(dev);
	if (ret)
		return ret;
	if (device_is_compatible(dev, "apple,t8140-dwc3")) {
		struct dwc3 *regs = dev_remap_addr(dev) + DWC3_REG_OFFSET;

		setbits_le32(&regs->g_usb2phycfg[0], DWC3_GUSB2PHYCFG_SUSPHY);
		setbits_le32(&regs->g_usb3pipectl[0], DWC3_GUSB3PIPECTL_SUSPHY);
	}
	dwc3_shutdown_phy(dev, &plat->phys);

	clk_release_bulk(&plat->clks);

	reset_release_bulk(&plat->resets);

	return 0;
}

static const struct udevice_id xhci_dwc3_ids[] = {
	{ .compatible = "apple,t8103-dwc3" },
	{ .compatible = "snps,dwc3" },
	{ }
};

U_BOOT_DRIVER(xhci_dwc3) = {
	.name = "xhci-dwc3",
	.id = UCLASS_USB,
	.of_match = xhci_dwc3_ids,
	.probe = xhci_dwc3_probe,
	.remove = xhci_dwc3_remove,
	.ops = &xhci_usb_ops,
	.priv_auto	= sizeof(struct xhci_ctrl),
	.plat_auto	= sizeof(struct xhci_dwc3_plat),
	.flags = DM_FLAG_ALLOC_PRIV_DMA | DM_FLAG_OS_PREPARE,
};
#endif
