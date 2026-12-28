// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Prior-stage ARM PSCI-via-EFI runtime handoff.
 *
 * When a prior-stage bootloader (such as Graviton/m1n1 on Apple Silicon)
 * exposes a 1:1 identity-mapped PSCI runtime handler via standard FDT UEFI
 * handoff properties (/chosen/linux,uefi-system-table and linux,uefi-mmap-*),
 * import its EFI_MEMORY_RUNTIME descriptors (preserving UEFI 2.10 ISA MAIR
 * attributes and RO/XP protections) and forward the
 * LINUX_EFI_ARM_PSCI_HANDLER_TABLE_GUID configuration table into U-Boot's
 * EFI System Table.
 */

#define LOG_CATEGORY LOGC_EFI

#include <efi_loader.h>
#include <linux/libfdt.h>
#include <log.h>
#include <malloc.h>
#include <mapmem.h>
#include <asm/global_data.h>

DECLARE_GLOBAL_DATA_PTR;

static const efi_guid_t linux_efi_arm_psci_handler_table_guid =
	LINUX_EFI_ARM_PSCI_HANDLER_TABLE_GUID;

static void *psci_handler_table;
static struct efi_mem_desc *psci_rt_descs;
static size_t psci_rt_desc_count;

static bool fdt_read_u64(const void *fdt, int node, const char *prop, u64 *out)
{
	int len;
	const fdt64_t *val = fdt_getprop(fdt, node, prop, &len);

	if (!val || len != sizeof(*val))
		return false;

	*out = fdt64_to_cpu(*val);
	return true;
}

static bool fdt_read_u32(const void *fdt, int node, const char *prop, u32 *out)
{
	int len;
	const fdt32_t *val = fdt_getprop(fdt, node, prop, &len);

	if (!val || len != sizeof(*val))
		return false;

	*out = fdt32_to_cpu(*val);
	return true;
}

void efi_psci_probe_fdt(void)
{
	const void *fdt = gd->fdt_blob;
	int chosen;
	u64 systab_addr, mmap_addr;
	u32 mmap_size, desc_size, desc_ver;
	const struct efi_system_table *st;
	const struct efi_configuration_table *ct;
	void *found_table = NULL;
	size_t i, count, rt_count = 0;

	if (!fdt || fdt_check_header(fdt))
		return;

	chosen = fdt_path_offset(fdt, "/chosen");
	if (chosen < 0)
		return;

	if (!fdt_read_u64(fdt, chosen, "linux,uefi-system-table", &systab_addr) ||
	    !fdt_read_u64(fdt, chosen, "linux,uefi-mmap-start", &mmap_addr) ||
	    !fdt_read_u32(fdt, chosen, "linux,uefi-mmap-size", &mmap_size) ||
	    !fdt_read_u32(fdt, chosen, "linux,uefi-mmap-desc-size", &desc_size) ||
	    !fdt_read_u32(fdt, chosen, "linux,uefi-mmap-desc-ver", &desc_ver))
		return;

	if (desc_ver != EFI_MEM_DESC_VERSION ||
	    desc_size < sizeof(struct efi_mem_desc) ||
	    mmap_size < desc_size)
		return;

	st = map_sysmem(systab_addr, sizeof(*st));
	if (st->hdr.signature != EFI_SYSTEM_TABLE_SIGNATURE ||
	    !st->tables || !st->nr_tables)
		return;

	ct = map_sysmem((uintptr_t)st->tables,
			st->nr_tables * sizeof(*ct));
	for (i = 0; i < st->nr_tables; i++) {
		if (!guidcmp(&ct[i].guid, &linux_efi_arm_psci_handler_table_guid)) {
			found_table = ct[i].table;
			break;
		}
	}
	if (!found_table)
		return;

	count = mmap_size / desc_size;
	for (i = 0; i < count; i++) {
		const struct efi_mem_desc *d =
			map_sysmem(mmap_addr + (u64)i * desc_size, sizeof(*d));

		if (!(d->attribute & EFI_MEMORY_RUNTIME))
			continue;
		if (d->type == EFI_RUNTIME_SERVICES_CODE ||
		    d->type == EFI_RUNTIME_SERVICES_DATA ||
		    d->type == EFI_MMAP_IO)
			rt_count++;
	}

	if (!rt_count)
		return;

	psci_rt_descs = calloc(rt_count, sizeof(*psci_rt_descs));
	if (!psci_rt_descs) {
		log_err("EFI-PSCI: out of memory storing %zu runtime descs\n",
			rt_count);
		return;
	}

	psci_rt_desc_count = 0;
	for (i = 0; i < count; i++) {
		const struct efi_mem_desc *d =
			map_sysmem(mmap_addr + (u64)i * desc_size, sizeof(*d));

		if (!(d->attribute & EFI_MEMORY_RUNTIME))
			continue;
		if (d->type != EFI_RUNTIME_SERVICES_CODE &&
		    d->type != EFI_RUNTIME_SERVICES_DATA &&
		    d->type != EFI_MMAP_IO)
			continue;

		psci_rt_descs[psci_rt_desc_count++] = *d;
	}

	psci_handler_table = found_table;
	log_info("EFI-PSCI: imported prior-stage handler table @ %p (%zu runtime descs)\n",
		 psci_handler_table, psci_rt_desc_count);
}

bool efi_psci_is_present(void)
{
	return psci_handler_table != NULL;
}

void efi_psci_restore_memory(void)
{
	size_t i;

	if (!psci_handler_table || !psci_rt_descs)
		return;

	for (i = 0; i < psci_rt_desc_count; i++) {
		const struct efi_mem_desc *d = &psci_rt_descs[i];
		u64 size = d->num_pages << EFI_PAGE_SHIFT;
		efi_status_t ret;

		if (!size)
			continue;

		ret = efi_add_memory_map_attr(d->physical_start, size,
					      d->type, d->attribute);
		if (ret != EFI_SUCCESS)
			log_err("EFI-PSCI: failed to restore desc %zu (type=%u pa=0x%llx): %lu\n",
				i, d->type, d->physical_start,
				ret & ~EFI_ERROR_MASK);
	}
}

efi_status_t efi_psci_register(void)
{
	if (!psci_handler_table)
		return EFI_SUCCESS;

	return efi_install_configuration_table(
			&linux_efi_arm_psci_handler_table_guid,
			psci_handler_table);
}
