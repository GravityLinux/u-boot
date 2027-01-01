// SPDX-License-Identifier: GPL-2.0+ OR MIT
/*
 * Copyright The Asahi Linux Contributors
 */

#include <dm.h>
#include <dm/simple_bus.h>
#include <dm/device_compat.h>
#include <dm/device-internal.h>
#include <mailbox.h>
#include <keyboard.h>
#include <stdio_dev.h>
#include <asm/arch/rtkit.h>
#include <asm/io.h>
#include <linux/input.h>
#include <linux/delay.h>
#include <linux/sizes.h>
#include "apple_kbd.h"

struct apple_mtp_kbd_priv {
	struct apple_kbd_priv kbd;
	int keyboard_iface;
	bool enable_ack;
	u32 enable_status;
	struct udevice *helper;
	void *local;
	void *rmt;

	u8 *init_data;
	u32 init_size;
	u32 fifo_size;
};

#define DATA_TX8		0x4
#define DATA_TX_FREE		0x14
#define DATA_RX8		0x1c
#define DATA_RX_COUNT		0x2c

struct dchid_hdr {
	u8 hdr_len;
	u8 channel;
	__le16 length;
	u8 seq;
	u8 iface;
	__le16 pad;
} __packed;

static int dockchannel_read(struct udevice *dev, void *buf, size_t size)
{
	struct apple_mtp_kbd_priv *priv = dev_get_priv(dev);
	int ret = 0;
	u8 b;
	u8 *p = buf;

	while (size--) {
		ulong start;
		start = get_timer(0);
		while (get_timer(start) < 100) {
			if (readl(priv->local + DATA_RX_COUNT) != 0)
				break;
		}

		if (readl(priv->local + DATA_RX_COUNT) == 0) {
			return -ETIME;
		}

		b = readl(priv->local + DATA_RX8) >> 8;
		if (buf)
			*p++ = b;

		ret++;
	}

	return ret;
}

static int apple_mtp_kbd_check(struct input_config *input)
{
	struct udevice *dev = input->dev;
	struct apple_mtp_kbd_priv *priv = dev_get_priv(dev);
	struct dchid_hdr hdr;
	int ret;

	/* Poll for syslogs if RTKit is up */
	if (priv->helper)
		apple_rtkit_helper_poll(priv->helper, 0);

	u32 pending = readl(priv->local + DATA_RX_COUNT);
	if (pending < 8)
		return 0;

	ret = dockchannel_read(dev, &hdr, sizeof(hdr));
	if (ret < 0) {
		dev_err(dev, "failed to read packet header\n");
		return ret;
	}

	/* Only the synchronous interface-enable command is sent here. */
	if (hdr.channel == 0x11 && hdr.iface == 0 && hdr.length == 12) {
		u8 ack[16];
		ret = dockchannel_read(dev, ack, sizeof(ack));
		if (ret < 0)
			return ret;
		priv->enable_status = ack[4] | (u32)ack[5] << 8 |
			(u32)ack[6] << 16 | (u32)ack[7] << 24;
		priv->enable_ack = true;
		return 0;
	}
	/* Save comm init messages for the next stage */
	if (hdr.iface == 0) {
		int space = priv->fifo_size - priv->init_size;
		int need = hdr.length + sizeof(hdr) + 4;

		if (space < need) {
			dev_err(dev, "out of buf space (%d > %d)\n",
				need, space);
			ret = dockchannel_read(dev, NULL, hdr.length + 4);
			if (ret < 0)
				return ret;
		} else {
			u8 *p = &priv->init_data[priv->init_size];

			memcpy(p, &hdr, sizeof(hdr));
			ret = dockchannel_read(dev, p + sizeof(hdr), hdr.length + 4);
			if (ret < 0)
				return ret;
			priv->init_size += need;
			/* The public init event identifies its interface by name. */
			if (hdr.length >= 28 && p[sizeof(hdr) + 8] == 0xf0 &&
			    !memcmp(p + sizeof(hdr) + 12, "keyboard", 8))
				priv->keyboard_iface = p[sizeof(hdr) + 11];
		}
	} else if (hdr.channel == 0x12 && hdr.length == 0x14) {
		u8 buf[0x18];

		ret = dockchannel_read(dev, buf, 0x18);
		if (ret < 0)
			return ret;

		if (!priv->helper)
			return 1; /* Ignore if shutting down */

		/* Just assume it's a keyboard report */
		return apple_kbd_handle_report(input, &priv->kbd, buf + 8, 0xc);
	} else {
		printk("mtp: unknown message ch=%02x l=%04x if=%02x\n",
		       hdr.channel, hdr.length, hdr.iface);
		ret = dockchannel_read(dev, NULL, hdr.length + 4);
		if (ret < 0)
			return ret;
	}

	return 0;
}

/* T8132 needs the same interface-enable request used by Linux. */
static int apple_mtp_kbd_enable(struct udevice *dev)
{
	struct apple_mtp_kbd_priv *priv = dev_get_priv(dev);
	struct keyboard_priv *kbd = dev_get_uclass_priv(dev);
	u8 pkt[24] = {8, 0x11, 12, 0, 0, 0, 0, 0, 0x80, 0, 2};
	u32 checksum = 0xffffffff;
	ulong start = get_timer(0);
	int i;

	while (priv->keyboard_iface < 0 && get_timer(start) < 2000) {
		apple_mtp_kbd_check(&kbd->input);
		udelay(1000);
	}
	if (priv->keyboard_iface < 0)
		return -ENODEV;
	pkt[16] = 0xb4;
	pkt[17] = priv->keyboard_iface;
	for (i = 0; i < 20; i += 4)
		checksum -= (u32)pkt[i] | (u32)pkt[i+1] << 8 |
			(u32)pkt[i+2] << 16 | (u32)pkt[i+3] << 24;
	for (i = 0; i < 4; i++)
		pkt[20+i] = checksum >> (8*i);
	start = get_timer(0);
	while (readl(priv->local + DATA_TX_FREE) < sizeof(pkt))
		if (get_timer(start) > 100)
			return -ETIME;
	for (i = 0; i < sizeof(pkt); i++)
		writel(pkt[i], priv->local + DATA_TX8);
	start = get_timer(0);
	while (!priv->enable_ack && get_timer(start) < 1000) {
		apple_mtp_kbd_check(&kbd->input);
		udelay(1000);
	}
	return !priv->enable_ack ? -ETIME : priv->enable_status ? -EIO : 0;
}

static int get_rtkit_helper(struct udevice *dev)
{
	struct apple_mtp_kbd_priv *priv = dev_get_priv(dev);
	int ret;
	u32 phandle;
	ofnode of_mtp;

	ret = dev_read_u32(dev, "apple,helper-cpu", &phandle);
	if (ret < 0)
		return ret;

	of_mtp = ofnode_get_by_phandle(phandle);
	ret = uclass_get_device_by_ofnode(UCLASS_MISC, of_mtp, &priv->helper);
	if (ret < 0)
		return ret;

	return 0;
}

/* Refuse unsupported ring firmware before DM probes its IOMMU. The FIFO
 * handoff below cannot unregister a Neo shared-memory ring, and replacing
 * the helper's firmware mappings would break the following Linux boot.
 */
static int apple_mtp_kbd_of_to_plat(struct udevice *dev)
{
	if (device_is_compatible(dev, "apple,t8140-dockchannel-hid")) {
		dev_warn(dev, "Neo MTP ring handoff is not supported; preserving firmware state\n");
		return -EOPNOTSUPP;
	}
	return 0;
}

static int apple_mtp_kbd_probe(struct udevice *dev)
{
	struct apple_mtp_kbd_priv *priv = dev_get_priv(dev);
	struct keyboard_priv *uc_priv = dev_get_uclass_priv(dev);
	struct stdio_dev *sdev = &uc_priv->sdev;
	struct input_config *input = &uc_priv->input;
	int ret;
	fdt_addr_t reg;

	priv->keyboard_iface = -1;
	printf("mtp_kbd_probe\n");

	reg = dev_read_addr_name(dev, "data");
	if (reg == FDT_ADDR_T_NONE) {
		dev_err(dev, "no reg property for local FIFO data registers\n");
		return -EINVAL;
	}
	priv->local = (void *)reg;

	reg = dev_read_addr_name(dev, "rmt-data");
	if (reg == FDT_ADDR_T_NONE) {
		dev_err(dev, "no reg property for remote FIFO data registers\n");
		return -EINVAL;
	}
	priv->rmt = (void *)reg;

	ret = dev_read_u32(dev, "apple,fifo-size", &priv->fifo_size);
	if (ret < 0 || !priv->fifo_size) {
		dev_err(dev, "no apple,fifo-size property\n");
		return ret;
	}

	ret = get_rtkit_helper(dev);
	if (ret < 0) {
		dev_err(dev, "Failed to get helper device (%d)\n", ret);
		return ret;
	}

	priv->init_data = malloc(priv->fifo_size);
	if (!priv->init_data)
		return -ENOMEM;

	input->dev = dev;
	input->read_keys = apple_mtp_kbd_check;
	input_add_tables(input, false);
	strcpy(sdev->name, "mtpkbd");

	if (device_is_compatible(priv->helper, "apple,mtp") &&
	    dev_read_bool(priv->helper, "apple,live-handoff-capable")) {
		ret = apple_mtp_kbd_enable(dev);
		if (ret)
			return ret;
	}
	return input_stdio_register(sdev);
}

static int apple_mtp_kbd_bind(struct udevice *dev)
{
	/*
	 * M4/M5-family MTP firmware (T8132, T604x, T8140, T8142, T6050) does
	 * not survive a quiesce and the MTP cannot be reset, so once started
	 * here it must be adopted by the OS. Start it only when the OS device
	 * tree says its kernel does that; otherwise leave the MTP to the OS to
	 * boot from cold.
	 */
	if (of_machine_is_compatible("apple,t8132") ||
	    of_machine_is_compatible("apple,t6040") ||
	    of_machine_is_compatible("apple,t6041") ||
	    of_machine_is_compatible("apple,t8140") ||
	    of_machine_is_compatible("apple,t8142") ||
	    of_machine_is_compatible("apple,t6050")) {
		u32 phandle;
		int index;
		ofnode helper;
		fdt_addr_t addr;
		fdt_size_t size;

		if (dev_read_u32(dev, "apple,helper-cpu", &phandle))
			return -ENODEV;
		helper = ofnode_get_by_phandle(phandle);
		if (!ofnode_valid(helper) ||
		    !ofnode_device_is_compatible(helper, "apple,mtp") ||
		    !ofnode_read_bool(helper, "apple,live-handoff-capable"))
			return -ENODEV;
		index = ofnode_stringlist_search(helper, "reg-names", "sram");
		if (index < 0)
			return -ENODEV;
		addr = ofnode_get_addr_size_index(helper, index, &size);
		if (addr == FDT_ADDR_T_NONE || !size ||
		    !IS_ALIGNED(addr, SZ_16K) || !IS_ALIGNED(size, SZ_16K))
			return -ENODEV;
	}

	return 0;
}

static int apple_mtp_kbd_remove(struct udevice *dev)
{
	struct apple_mtp_kbd_priv *priv = dev_get_priv(dev);
	struct keyboard_priv *uc_priv = dev_get_uclass_priv(dev);
	struct input_config *input = &uc_priv->input;
	int i;

	if (priv->helper) {
		device_remove(priv->helper, DM_REMOVE_NORMAL);
		priv->helper = NULL;
	}

	/* Drain complete packets from the FIFO */
	while (readl(priv->local + DATA_RX_COUNT) >= sizeof(struct dchid_hdr)) {
		if (apple_mtp_kbd_check(input) < 0) {
			dev_err(dev, "Failed to drain FIFO\n");
			break;
		}
	}

	/* Discard any partial trailing bytes so remove cannot spin forever */
	while (readl(priv->local + DATA_RX_COUNT))
		readl(priv->local + DATA_RX8);

	/* Stuff init messages back into FIFO for the next stage to find */
	for (i = 0; i < priv->init_size; i++)
		writel(priv->init_data[i], priv->rmt + DATA_TX8);

	return 0;
}

static const struct keyboard_ops apple_mtp_kbd_ops = {
};

static const struct udevice_id apple_mtp_kbd_of_match[] = {
	{ .compatible = "apple,dockchannel-hid" },
	{ /* sentinel */ }
};

U_BOOT_DRIVER(apple_mtp_kbd) = {
	.name = "apple_mtp_kbd",
	.id = UCLASS_KEYBOARD,
	.of_match = apple_mtp_kbd_of_match,
	.of_to_plat = apple_mtp_kbd_of_to_plat,
	.bind = apple_mtp_kbd_bind,
	.probe = apple_mtp_kbd_probe,
	.remove = apple_mtp_kbd_remove,
	.priv_auto = sizeof(struct apple_mtp_kbd_priv),
	.ops = &apple_mtp_kbd_ops,
	.flags = DM_FLAG_OS_PREPARE,
};

/* Treat dockchannel as a simple-bus, since we don't use the IRQ stuff */

static const struct udevice_id dockchannel_bus_ids[] = {
	{ .compatible = "apple,dockchannel" },
	{ }
};

U_BOOT_DRIVER(dockchannel) = {
	.name	= "dockchannel",
	.id	= UCLASS_SIMPLE_BUS,
	.of_match = of_match_ptr(dockchannel_bus_ids),
};
