// SPDX-License-Identifier: GPL-2.0+
/*
 *  EFI application memory management
 *
 *  Copyright (c) 2016 Alexander Graf
 */

#define LOG_CATEGORY LOGC_EFI

#include <cpu_func.h>
#include <efi_loader.h>
#include <fdtdec.h>
#include <init.h>
#include <lmb.h>
#include <log.h>
#include <malloc.h>
#include <mapmem.h>
#include <watchdog.h>
#include <asm/cache.h>
#include <asm/global_data.h>
#include <asm/sections.h>
#include <linux/libfdt.h>
#include <linux/list_sort.h>
#include <linux/sizes.h>

DECLARE_GLOBAL_DATA_PTR;

/* Magic number identifying memory allocated from pool */
#define EFI_ALLOC_POOL_MAGIC 0x1fe67ddf6491caa2

efi_uintn_t efi_memory_map_key;

struct efi_mem_list {
	struct list_head link;
	struct efi_mem_desc desc;
};

#define EFI_CARVE_NO_OVERLAP		-1
#define EFI_CARVE_LOOP_AGAIN		-2
#define EFI_CARVE_OVERLAPS_NONRAM	-3
#define EFI_CARVE_OUT_OF_RESOURCES	-4

/* This list contains all memory map items */
static LIST_HEAD(efi_mem);

/*
 * Executable allocation pool backed by /reserved-memory/restricted-exec-pool.
 * On platforms with hardware EL2 execution-range enforcement (e.g. Apple
 * CTXR-D in nosptm mode), all UEFI executable allocations must stay within
 * this window, and the remaining free 16 KiB-aligned runs are handed off to
 * Linux via updated restricted-exec-pool nodes while every allocated/scrap
 * byte inside the pool is reserved via fdt_add_mem_rsv().
 */
#define EFI_EXEC_POOL_MAX_FDT_REGIONS	8
#define EFI_EXEC_POOL_OS_ALIGN		SZ_16K

static u64 efi_exec_pool_base;
static u64 efi_exec_pool_pages;
static u8 *efi_exec_pool_bitmap;
static u8 *efi_exec_pool_rt_bitmap;

static bool efi_is_exec_mem_type(enum efi_memory_type type)
{
	switch (type) {
	case EFI_LOADER_CODE:
	case EFI_BOOT_SERVICES_CODE:
	case EFI_RUNTIME_SERVICES_CODE:
		return true;
	default:
		return false;
	}
}

static inline bool efi_exec_pool_bit_get(const u8 *bm, u64 idx)
{
	return !!(bm[idx >> 3] & (1U << (idx & 7)));
}

static inline void efi_exec_pool_bit_set(u8 *bm, u64 idx)
{
	bm[idx >> 3] |= (1U << (idx & 7));
}

static inline void efi_exec_pool_bit_clear(u8 *bm, u64 idx)
{
	bm[idx >> 3] &= ~(1U << (idx & 7));
}

static bool efi_exec_pool_contains(u64 addr, u64 pages)
{
	u64 pool_size;
	u64 offset;

	if (!efi_exec_pool_bitmap || !pages)
		return false;

	pool_size = efi_exec_pool_pages << EFI_PAGE_SHIFT;
	if (addr < efi_exec_pool_base)
		return false;

	offset = addr - efi_exec_pool_base;
	if (offset >= pool_size)
		return false;

	return pages <= ((pool_size - offset) >> EFI_PAGE_SHIFT);
}

bool efi_exec_pool_overlaps(u64 start, u64 size)
{
	u64 pool_end;
	u64 end;

	if (!efi_exec_pool_bitmap || !size)
		return false;

	pool_end = efi_exec_pool_base + (efi_exec_pool_pages << EFI_PAGE_SHIFT);
	end = start + size;
	if (end < start)
		end = ~0ULL;

	return end > efi_exec_pool_base && start < pool_end;
}

void efi_exec_pool_sync_fdt(void *fdt)
{
	struct {
		u64 start;
		u64 end;
	} keep[EFI_EXEC_POOL_MAX_FDT_REGIONS];
	unsigned int nr_keep = 0;
	u64 pool_start, pool_end, cursor;
	u64 page;
	int rsv_off, sub, i, nr_rsv, addr_cells, size_cells;

	if (!efi_exec_pool_bitmap)
		return;

	if (!fdt)
		fdt = efi_get_configuration_table(&efi_guid_fdt);
	if (!fdt || fdt_check_header(fdt))
		return;

	pool_start = efi_exec_pool_base;
	pool_end = pool_start + (efi_exec_pool_pages << EFI_PAGE_SHIFT);

	/* Drop previous mem_rsv entries overlapping the pool */
	nr_rsv = fdt_num_mem_rsv(fdt);
	for (i = nr_rsv - 1; i >= 0; i--) {
		u64 r_addr, r_size, r_end;

		if (fdt_get_mem_rsv(fdt, i, &r_addr, &r_size) != 0 || !r_size)
			continue;
		r_end = r_addr + r_size;
		if (r_end > pool_start && r_addr < pool_end)
			fdt_del_mem_rsv(fdt, i);
	}

	/* Drop previous restricted-exec-pool nodes */
	rsv_off = fdt_path_offset(fdt, "/reserved-memory");
	if (rsv_off < 0)
		return;

	for (;;) {
		bool deleted = false;

		fdt_for_each_subnode(sub, fdt, rsv_off) {
			if (fdt_node_check_compatible(fdt, sub,
						      "restricted-exec-pool") == 0) {
				fdt_del_node(fdt, sub);
				deleted = true;
				break;
			}
		}
		if (!deleted)
			break;
	}

	/*
	 * Collect up to EFI_EXEC_POOL_MAX_FDT_REGIONS largest 16 KiB-aligned
	 * runs outside runtime-services allocations. Boot-time loader code
	 * (GRUB, zboot) is dead after ExitBootServices() and Linux excludes
	 * its own kernel image [_text, _end) when populating the pool.
	 */
	page = 0;
	while (page < efi_exec_pool_pages) {
		u64 run_start, run_end, a_start, a_end;

		while (page < efi_exec_pool_pages &&
		       efi_exec_pool_bit_get(efi_exec_pool_rt_bitmap, page))
			page++;
		if (page >= efi_exec_pool_pages)
			break;
		run_start = page;
		while (page < efi_exec_pool_pages &&
		       !efi_exec_pool_bit_get(efi_exec_pool_rt_bitmap, page))
			page++;
		run_end = page;

		a_start = ALIGN(pool_start + (run_start << EFI_PAGE_SHIFT),
				EFI_EXEC_POOL_OS_ALIGN);
		a_end = ALIGN_DOWN(pool_start + (run_end << EFI_PAGE_SHIFT),
				   EFI_EXEC_POOL_OS_ALIGN);
		if (a_end <= a_start)
			continue;

		if (nr_keep < EFI_EXEC_POOL_MAX_FDT_REGIONS) {
			keep[nr_keep].start = a_start;
			keep[nr_keep].end = a_end;
			nr_keep++;
		} else {
			unsigned int min_idx = 0;
			u64 min_sz = keep[0].end - keep[0].start;

			for (unsigned int k = 1; k < nr_keep; k++) {
				u64 sz = keep[k].end - keep[k].start;

				if (sz < min_sz) {
					min_sz = sz;
					min_idx = k;
				}
			}
			if ((a_end - a_start) > min_sz) {
				keep[min_idx].start = a_start;
				keep[min_idx].end = a_end;
			}
		}
	}

	/* Sort kept runs ascending by start address */
	for (unsigned int a = 0; a < nr_keep; a++) {
		for (unsigned int b = a + 1; b < nr_keep; b++) {
			if (keep[b].start < keep[a].start) {
				u64 ts = keep[a].start, te = keep[a].end;

				keep[a].start = keep[b].start;
				keep[a].end = keep[b].end;
				keep[b].start = ts;
				keep[b].end = te;
			}
		}
	}

	addr_cells = fdt_address_cells(fdt, rsv_off);
	size_cells = fdt_size_cells(fdt, rsv_off);
	if (addr_cells < 1)
		addr_cells = 2;
	if (size_cells < 1)
		size_cells = 2;

	/* Emit updated /reserved-memory/restricted-exec-pool@* nodes */
	for (unsigned int k = 0; k < nr_keep; k++) {
		char name[64];
		fdt32_t reg[4];
		int reg_len = 0;
		u64 addr = keep[k].start;
		u64 size = keep[k].end - keep[k].start;
		int node;

		snprintf(name, sizeof(name), "restricted-exec-pool@%llx", addr);
		node = fdt_add_subnode(fdt, rsv_off, name);
		if (node < 0) {
			log_err("EFI: failed to add %s: %s\n", name,
				fdt_strerror(node));
			continue;
		}
		fdt_setprop_string(fdt, node, "compatible",
				   "restricted-exec-pool");
		if (addr_cells == 2) {
			reg[reg_len++] = cpu_to_fdt32(addr >> 32);
			reg[reg_len++] = cpu_to_fdt32(addr & 0xffffffffU);
		} else {
			reg[reg_len++] = cpu_to_fdt32(addr);
		}
		if (size_cells == 2) {
			reg[reg_len++] = cpu_to_fdt32(size >> 32);
			reg[reg_len++] = cpu_to_fdt32(size & 0xffffffffU);
		} else {
			reg[reg_len++] = cpu_to_fdt32(size);
		}
		fdt_setprop(fdt, node, "reg", reg, reg_len * sizeof(fdt32_t));
	}

	/*
	 * Reserve every byte in [pool_start, pool_end) not covered by a kept
	 * restricted-exec-pool node so Linux never hands EL2-only pages to
	 * the normal buddy allocator.
	 */
	cursor = pool_start;
	for (unsigned int k = 0; k < nr_keep; k++) {
		if (keep[k].start > cursor)
			fdt_add_mem_rsv(fdt, cursor, keep[k].start - cursor);
		cursor = keep[k].end;
	}
	if (pool_end > cursor)
		fdt_add_mem_rsv(fdt, cursor, pool_end - cursor);

	flush_cache((unsigned long)fdt, fdt_totalsize(fdt));
}

static void efi_exec_pool_init(void)
{
	const void *fdt = gd->fdt_blob;
	int rsv_off, sub;
	u64 best_start = 0, best_size = 0;

	if (!fdt || fdt_check_header(fdt))
		return;

	rsv_off = fdt_path_offset(fdt, "/reserved-memory");
	if (rsv_off < 0)
		return;

	fdt_for_each_subnode(sub, fdt, rsv_off) {
		fdt_addr_t addr;
		fdt_size_t size;

		if (fdt_node_check_compatible(fdt, sub,
					      "restricted-exec-pool") != 0)
			continue;
		if (!fdtdec_get_is_enabled(fdt, sub))
			continue;

		addr = fdtdec_get_addr_size_auto_parent(fdt, rsv_off, sub,
							"reg", 0, &size, false);
		if (addr == FDT_ADDR_T_NONE || !size)
			continue;

		if (size > best_size) {
			best_start = ALIGN(addr, EFI_PAGE_SIZE);
			best_size = ALIGN_DOWN(addr + size, EFI_PAGE_SIZE) -
				    best_start;
		}
	}

	if (!best_size)
		return;

	efi_exec_pool_base = (u64)(uintptr_t)map_sysmem(best_start, 0);
	efi_exec_pool_pages = best_size >> EFI_PAGE_SHIFT;
	efi_exec_pool_bitmap = calloc((efi_exec_pool_pages + 7) >> 3, 1);
	efi_exec_pool_rt_bitmap = calloc((efi_exec_pool_pages + 7) >> 3, 1);
	if (!efi_exec_pool_bitmap || !efi_exec_pool_rt_bitmap) {
		log_err("EFI: failed to allocate restricted-exec-pool bitmap\n");
		free(efi_exec_pool_bitmap);
		free(efi_exec_pool_rt_bitmap);
		efi_exec_pool_bitmap = NULL;
		efi_exec_pool_rt_bitmap = NULL;
		efi_exec_pool_base = 0;
		efi_exec_pool_pages = 0;
		return;
	}

	/* Ensure LMB does not hand pool memory to non-code allocations */
	{
		phys_addr_t paddr = best_start;

		lmb_alloc_mem(LMB_MEM_ALLOC_ADDR, 0, &paddr, best_size,
			      LMB_NOOVERWRITE | LMB_NONOTIFY);
	}

	/*
	 * If U-Boot is executing in-place inside the pool (e.g. proxy boot
	 * without Stage 2 kernel exclusion), mark its image permanently busy.
	 */
	if (gd->flags & GD_FLG_SKIP_RELOC) {
		u64 ub_start = (uintptr_t)__image_copy_start & ~EFI_PAGE_MASK;
		u64 ub_end = ALIGN((uintptr_t)__image_copy_start + gd->mon_len,
				   EFI_PAGE_SIZE);
		u64 pool_end = efi_exec_pool_base + best_size;

		if (ub_end > efi_exec_pool_base && ub_start < pool_end) {
			u64 s = max(ub_start, efi_exec_pool_base);
			u64 e = min(ub_end, pool_end);
			u64 p0 = (s - efi_exec_pool_base) >> EFI_PAGE_SHIFT;
			u64 p1 = (e - efi_exec_pool_base) >> EFI_PAGE_SHIFT;

			for (u64 p = p0; p < p1; p++) {
				efi_exec_pool_bit_set(efi_exec_pool_bitmap, p);
				efi_exec_pool_bit_set(efi_exec_pool_rt_bitmap, p);
			}
		}
	}

	/*
	 * Expose free pool pages as EFI_BOOT_SERVICES_DATA (WB, not
	 * EFI_CONVENTIONAL_MEMORY) so EFI callers skip them for normal RAM
	 * while Linux still linearly maps them for restricted-exec-pool.
	 */
	efi_update_memory_map(efi_exec_pool_base, efi_exec_pool_pages,
			      EFI_BOOT_SERVICES_DATA, false, false);

	log_info("EFI: restricted-exec-pool 0x%llx..0x%llx (%llu MiB)\n",
		 efi_exec_pool_base, efi_exec_pool_base + best_size,
		 best_size >> 20);
}

static bool efi_exec_pool_find_run(u64 limit_page, u64 pages, u64 align_pages,
				   u64 *start_out)
{
	u64 p = 0;

	while (p < limit_page) {
		u64 addr = efi_exec_pool_base + (p << EFI_PAGE_SHIFT);
		u64 aligned = ALIGN(addr, align_pages << EFI_PAGE_SHIFT);
		u64 start = (aligned - efi_exec_pool_base) >> EFI_PAGE_SHIFT;
		u64 i;

		if (start >= limit_page || pages > limit_page - start)
			return false;

		for (i = 0; i < pages; i++) {
			if (efi_exec_pool_bit_get(efi_exec_pool_bitmap,
						  start + i))
				break;
		}
		if (i == pages) {
			*start_out = start;
			return true;
		}
		p = start + i + 1;
	}

	return false;
}

static efi_status_t efi_exec_pool_alloc(enum efi_allocate_type type,
					enum efi_memory_type memory_type,
					efi_uintn_t pages, uint64_t *memory)
{
	u64 start_idx = 0;
	u64 efi_addr;
	efi_status_t ret;

	if (!pages || pages > efi_exec_pool_pages)
		return EFI_OUT_OF_RESOURCES;

	switch (type) {
	case EFI_ALLOCATE_ADDRESS: {
		if ((*memory & EFI_PAGE_MASK) ||
		    !efi_exec_pool_contains(*memory, pages))
			return EFI_NOT_FOUND;

		start_idx = (*memory - efi_exec_pool_base) >> EFI_PAGE_SHIFT;
		for (u64 i = 0; i < pages; i++) {
			if (efi_exec_pool_bit_get(efi_exec_pool_bitmap,
						  start_idx + i))
				return EFI_NOT_FOUND;
		}
		break;
	}
	case EFI_ALLOCATE_ANY_PAGES:
	case EFI_ALLOCATE_MAX_ADDRESS: {
		u64 limit_page = efi_exec_pool_pages;
		bool found = false;

		if (type == EFI_ALLOCATE_MAX_ADDRESS) {
			u64 pool_end = efi_exec_pool_base +
				       (efi_exec_pool_pages << EFI_PAGE_SHIFT);

			if (*memory < efi_exec_pool_base +
			    ((u64)pages << EFI_PAGE_SHIFT) - 1)
				return EFI_OUT_OF_RESOURCES;
			if (*memory != ~0ULL && (*memory + 1) < pool_end)
				limit_page = ((*memory + 1) -
					      efi_exec_pool_base) >>
					     EFI_PAGE_SHIFT;
		}

		/*
		 * Prefer 2 MiB alignment for large code allocations (such as
		 * an arm64 Linux Image loaded via LoadImage) so the EFI stub
		 * can execute in-place without allocating a second copy.
		 */
		if (pages >= (SZ_2M >> EFI_PAGE_SHIFT))
			found = efi_exec_pool_find_run(limit_page, pages,
						       SZ_2M >> EFI_PAGE_SHIFT,
						       &start_idx);
		if (!found)
			found = efi_exec_pool_find_run(limit_page, pages, 1,
						       &start_idx);
		if (!found)
			return EFI_OUT_OF_RESOURCES;
		break;
	}
	default:
		return EFI_INVALID_PARAMETER;
	}

	for (u64 i = 0; i < pages; i++) {
		efi_exec_pool_bit_set(efi_exec_pool_bitmap, start_idx + i);
		if (memory_type == EFI_RUNTIME_SERVICES_CODE)
			efi_exec_pool_bit_set(efi_exec_pool_rt_bitmap,
					      start_idx + i);
	}

	efi_addr = efi_exec_pool_base + (start_idx << EFI_PAGE_SHIFT);
	ret = efi_update_memory_map(efi_addr, pages, memory_type, false, false);
	if (ret != EFI_SUCCESS) {
		for (u64 i = 0; i < pages; i++) {
			efi_exec_pool_bit_clear(efi_exec_pool_bitmap,
						start_idx + i);
			efi_exec_pool_bit_clear(efi_exec_pool_rt_bitmap,
						start_idx + i);
		}
		return type == EFI_ALLOCATE_ADDRESS ?
			EFI_NOT_FOUND : EFI_OUT_OF_RESOURCES;
	}

	if (memory_type == EFI_RUNTIME_SERVICES_CODE)
		efi_exec_pool_sync_fdt(NULL);
	*memory = efi_addr;

	return EFI_SUCCESS;
}

static efi_status_t efi_exec_pool_free(uint64_t memory, efi_uintn_t pages)
{
	u64 start_idx;
	bool was_rt = false;

	if (!memory || (memory & EFI_PAGE_MASK) || !pages) {
		printf("%s: illegal free 0x%llx, 0x%zx\n", __func__,
		       memory, pages);
		return EFI_INVALID_PARAMETER;
	}

	if (!efi_exec_pool_contains(memory, pages))
		return EFI_NOT_FOUND;

	start_idx = (memory - efi_exec_pool_base) >> EFI_PAGE_SHIFT;
	for (u64 i = 0; i < pages; i++) {
		efi_exec_pool_bit_clear(efi_exec_pool_bitmap, start_idx + i);
		if (efi_exec_pool_bit_get(efi_exec_pool_rt_bitmap,
					  start_idx + i)) {
			efi_exec_pool_bit_clear(efi_exec_pool_rt_bitmap,
						start_idx + i);
			was_rt = true;
		}
	}

	efi_update_memory_map(memory, pages, EFI_BOOT_SERVICES_DATA,
			      false, false);
	if (was_rt)
		efi_exec_pool_sync_fdt(NULL);

	return EFI_SUCCESS;
}

#ifdef CONFIG_EFI_LOADER_BOUNCE_BUFFER
void *efi_bounce_buffer;
#endif

/**
 * struct efi_pool_allocation - memory block allocated from pool
 *
 * @num_pages:	number of pages allocated
 * @checksum:	checksum
 * @data:	allocated pool memory
 *
 * U-Boot services each UEFI AllocatePool() request as a separate
 * (multiple) page allocation. We have to track the number of pages
 * to be able to free the correct amount later.
 *
 * The checksum calculated in function checksum() is used in FreePool() to avoid
 * freeing memory not allocated by AllocatePool() and duplicate freeing.
 *
 * EFI requires 8 byte alignment for pool allocations, so we can
 * prepend each allocation with these header fields.
 */
struct efi_pool_allocation {
	u64 num_pages;
	u64 checksum;
	char data[] __aligned(ARCH_DMA_MINALIGN);
};

/**
 * checksum() - calculate checksum for memory allocated from pool
 *
 * @alloc:	allocation header
 * Return:	checksum, always non-zero
 */
static u64 checksum(struct efi_pool_allocation *alloc)
{
	u64 addr = (uintptr_t)alloc;
	u64 ret = (addr >> 32) ^ (addr << 32) ^ alloc->num_pages ^
		  EFI_ALLOC_POOL_MAGIC;
	if (!ret)
		++ret;
	return ret;
}

/**
 * efi_mem_cmp() - comparator function for sorting memory map
 *
 * Sorts the memory list from highest address to lowest address
 *
 * When allocating memory we should always start from the highest
 * address chunk, so sort the memory list such that the first list
 * iterator gets the highest address and goes lower from there.
 *
 * @priv:	unused
 * @a:		first memory area
 * @b:		second memory area
 * Return:	1 if @a is before @b, -1 if @b is before @a, 0 if equal
 */
static int efi_mem_cmp(void *priv, struct list_head *a, struct list_head *b)
{
	struct efi_mem_list *mema = list_entry(a, struct efi_mem_list, link);
	struct efi_mem_list *memb = list_entry(b, struct efi_mem_list, link);

	if (mema->desc.physical_start == memb->desc.physical_start)
		return 0;
	else if (mema->desc.physical_start < memb->desc.physical_start)
		return 1;
	else
		return -1;
}

/**
 * desc_get_end() - get end address of memory area
 *
 * @desc:	memory descriptor
 * Return:	end address + 1
 */
static uint64_t desc_get_end(struct efi_mem_desc *desc)
{
	return desc->physical_start + (desc->num_pages << EFI_PAGE_SHIFT);
}

/**
 * efi_mem_sort() - sort memory map
 *
 * Sort the memory map and then try to merge adjacent memory areas.
 */
static void efi_mem_sort(void)
{
	struct efi_mem_list *curmem, *nextmem = NULL;

	list_sort(NULL, &efi_mem, efi_mem_cmp);

	/* Now merge entries that can be merged */
	list_for_each_entry_safe(curmem, nextmem, &efi_mem, link) {
		struct efi_mem_desc *cur;
		struct efi_mem_desc *next;

		/* Exit when we've got nothing to compare with */
		if (&nextmem->link == &efi_mem)
			break;

		cur = &curmem->desc;
		next = &nextmem->desc;

		if ((cur->physical_start == desc_get_end(next)) &&
		    (cur->type == next->type) &&
		    (cur->attribute == next->attribute)) {
			/* There is another similar map coming up, reuse it */
			next->num_pages += cur->num_pages;
			list_del(&curmem->link);
			free(curmem);
		}
	}
}

/**
 * efi_mem_carve_out() - unmap memory region
 *
 * @map:			memory map
 * @carve_desc:			memory region to unmap
 * @overlap_conventional:	the carved out region may only overlap free,
 *				or conventional memory
 * Return:			the number of overlapping pages which have been
 *				removed from the map,
 *				EFI_CARVE_NO_OVERLAP, if the regions don't
 *				overlap, EFI_CARVE_OVERLAPS_NONRAM, if the carve
 *				and map overlap, and the map contains anything
 *				but free ram(only when overlap_conventional is
 *				true),
 *				EFI_CARVE_LOOP_AGAIN, if the mapping list should
 *				be traversed again, as it has been altered.
 *
 * Unmaps all memory occupied by the carve_desc region from the list entry
 * pointed to by map.
 *
 * In case of EFI_CARVE_OVERLAPS_NONRAM it is the callers responsibility
 * to re-add the already carved out pages to the mapping.
 */
static s64 efi_mem_carve_out(struct efi_mem_list *map,
			     struct efi_mem_desc *carve_desc,
			     bool overlap_conventional)
{
	struct efi_mem_list *newmap;
	struct efi_mem_desc *map_desc = &map->desc;
	uint64_t map_start = map_desc->physical_start;
	uint64_t map_end = map_start + (map_desc->num_pages << EFI_PAGE_SHIFT);
	uint64_t carve_start = carve_desc->physical_start;
	uint64_t carve_end = carve_start +
			     (carve_desc->num_pages << EFI_PAGE_SHIFT);

	/* check whether we're overlapping */
	if ((carve_end <= map_start) || (carve_start >= map_end))
		return EFI_CARVE_NO_OVERLAP;

	/* We're overlapping with non-RAM, warn the caller if desired */
	if (overlap_conventional && (map_desc->type != EFI_CONVENTIONAL_MEMORY))
		return EFI_CARVE_OVERLAPS_NONRAM;

	/* Sanitize carve_start and carve_end to lie within our bounds */
	carve_start = max(carve_start, map_start);
	carve_end = min(carve_end, map_end);

	/* Carving at the beginning of our map? Just move it! */
	if (carve_start == map_start) {
		if (map_end == carve_end) {
			/* Full overlap, just remove map */
			list_del(&map->link);
			free(map);
		} else {
			map->desc.physical_start = carve_end;
			map->desc.virtual_start = carve_end;
			map->desc.num_pages = (map_end - carve_end)
					      >> EFI_PAGE_SHIFT;
		}

		return (carve_end - carve_start) >> EFI_PAGE_SHIFT;
	}

	/*
	 * Overlapping maps, just split the list map at carve_start,
	 * it will get moved or removed in the next iteration.
	 *
	 * [ map_desc |__carve_start__| newmap ]
	 */

	/* Create a new map from [ carve_start ... map_end ] */
	newmap = calloc(1, sizeof(*newmap));
	if (!newmap)
		return EFI_CARVE_OUT_OF_RESOURCES;
	newmap->desc = map->desc;
	newmap->desc.physical_start = carve_start;
	newmap->desc.virtual_start = carve_start;
	newmap->desc.num_pages = (map_end - carve_start) >> EFI_PAGE_SHIFT;
	/* Insert before current entry (descending address order) */
	list_add_tail(&newmap->link, &map->link);

	/* Shrink the map to [ map_start ... carve_start ] */
	map_desc->num_pages = (carve_start - map_start) >> EFI_PAGE_SHIFT;

	return EFI_CARVE_LOOP_AGAIN;
}

/**
 * efi_update_memory_map() - update the memory map by adding/removing pages
 *
 * @start:			start address, must be a multiple of
 *				EFI_PAGE_SIZE
 * @pages:			number of pages to add
 * @memory_type:		type of memory added
 * @overlap_conventional:	region may only overlap free(conventional)
 *				memory
 * @remove:			remove memory map
 * Return:			status code
 */
static efi_status_t efi_update_memory_map_attr(u64 start, u64 pages,
					       int memory_type, u64 attribute,
					       bool overlap_conventional,
					       bool remove)
{
	struct efi_mem_list *lmem;
	struct efi_mem_list *newlist;
	bool carve_again;
	uint64_t carved_pages = 0;
	struct efi_event *evt;

	EFI_PRINT("%s: 0x%llx 0x%llx %d %s %s\n", __func__,
		  start, pages, memory_type, overlap_conventional ?
		  "yes" : "no", remove ? "remove" : "add");

	if (memory_type >= EFI_MAX_MEMORY_TYPE)
		return EFI_INVALID_PARAMETER;

	if (!pages)
		return EFI_SUCCESS;

	++efi_memory_map_key;
	newlist = calloc(1, sizeof(*newlist));
	if (!newlist)
		return EFI_OUT_OF_RESOURCES;
	newlist->desc.type = memory_type;
	newlist->desc.physical_start = start;
	newlist->desc.virtual_start = start;
	newlist->desc.num_pages = pages;
	newlist->desc.attribute = attribute;

	/* Add our new map */
	do {
		carve_again = false;
		list_for_each_entry(lmem, &efi_mem, link) {
			s64 r;

			r = efi_mem_carve_out(lmem, &newlist->desc,
					      overlap_conventional);
			switch (r) {
			case EFI_CARVE_OUT_OF_RESOURCES:
				free(newlist);
				return EFI_OUT_OF_RESOURCES;
			case EFI_CARVE_OVERLAPS_NONRAM:
				/*
				 * The user requested to only have RAM overlaps,
				 * but we hit a non-RAM region. Error out.
				 */
				free(newlist);
				return EFI_NO_MAPPING;
			case EFI_CARVE_NO_OVERLAP:
				/* Just ignore this list entry */
				break;
			case EFI_CARVE_LOOP_AGAIN:
				/*
				 * We split an entry, but need to loop through
				 * the list again to actually carve it.
				 */
				carve_again = true;
				break;
			default:
				/* We carved a number of pages */
				carved_pages += r;
				carve_again = true;
				break;
			}

			if (carve_again) {
				/* The list changed, we need to start over */
				break;
			}
		}
	} while (carve_again);

	if (overlap_conventional && (carved_pages != pages)) {
		/*
		 * The payload wanted to have RAM overlaps, but we overlapped
		 * with an unallocated region. Error out.
		 */
		free(newlist);
		return EFI_NO_MAPPING;
	}

	/* Add our new map */
	if (!remove)
		list_add_tail(&newlist->link, &efi_mem);
	else
		free(newlist);

	/* And make sure memory is listed in descending order */
	efi_mem_sort();

	/* Notify that the memory map was changed */
	list_for_each_entry(evt, &efi_events, link) {
		if (evt->group &&
		    !guidcmp(evt->group,
			     &efi_guid_event_group_memory_map_change)) {
			efi_signal_event(evt);
			break;
		}
	}

	return EFI_SUCCESS;
}

efi_status_t efi_update_memory_map(u64 start, u64 pages, int memory_type,
				   bool overlap_conventional, bool remove)
{
	u64 attribute;

	switch (memory_type) {
	case EFI_RUNTIME_SERVICES_CODE:
	case EFI_RUNTIME_SERVICES_DATA:
		attribute = EFI_MEMORY_WB | EFI_MEMORY_RUNTIME;
		break;
	case EFI_MMAP_IO:
		attribute = EFI_MEMORY_RUNTIME;
		break;
	default:
		attribute = EFI_MEMORY_WB;
		break;
	}

	return efi_update_memory_map_attr(start, pages, memory_type, attribute,
					  overlap_conventional, remove);
}

/**
 * efi_add_memory_map_attr() - add memory area with explicit UEFI attributes
 *
 * @start:		start address of the memory area
 * @size:		length in bytes of the memory area
 * @memory_type:	type of memory added
 * @attribute:		UEFI memory descriptor attributes
 *
 * Return:		status code
 */
efi_status_t efi_add_memory_map_attr(u64 start, u64 size, int memory_type,
				     u64 attribute)
{
	u64 pages;

	pages = efi_size_in_pages(size + (start & EFI_PAGE_MASK));
	start &= ~EFI_PAGE_MASK;

	return efi_update_memory_map_attr(start, pages, memory_type, attribute,
					  false, false);
}

/**
 * efi_add_memory_map() - add memory area to the memory map
 *
 * @start:		start address of the memory area
 * @size:		length in bytes of the memory area
 * @memory_type:	type of memory added
 *
 * Return:		status code
 *
 * This function automatically aligns the start and size of the memory area
 * to EFI_PAGE_SIZE.
 */
efi_status_t efi_add_memory_map(u64 start, u64 size, int memory_type)
{
	u64 pages;

	pages = efi_size_in_pages(size + (start & EFI_PAGE_MASK));
	start &= ~EFI_PAGE_MASK;

	return efi_update_memory_map(start, pages, memory_type, false, false);
}

/**
 * efi_check_allocated() - validate address to be freed
 *
 * Check that the address is within allocated memory:
 *
 * * The address must be in a range of the memory map.
 * * The address may not point to EFI_CONVENTIONAL_MEMORY.
 *
 * Page alignment is not checked as this is not a requirement of
 * efi_free_pool().
 *
 * @addr:		address of page to be freed
 * @must_be_allocated:	return success if the page is allocated
 * Return:		status code
 */
static efi_status_t efi_check_allocated(u64 addr, bool must_be_allocated)
{
	struct efi_mem_list *item;

	list_for_each_entry(item, &efi_mem, link) {
		u64 start = item->desc.physical_start;
		u64 end = start + (item->desc.num_pages << EFI_PAGE_SHIFT);

		if (addr >= start && addr < end) {
			if (must_be_allocated ^
			    (item->desc.type == EFI_CONVENTIONAL_MEMORY))
				return EFI_SUCCESS;
			else
				return EFI_NOT_FOUND;
		}
	}

	return EFI_NOT_FOUND;
}

/**
 * efi_allocate_pages - allocate memory pages
 *
 * @type:		type of allocation to be performed
 * @memory_type:	usage type of the allocated memory
 * @pages:		number of pages to be allocated
 * @memory:		allocated memory
 * Return:		status code
 */
efi_status_t efi_allocate_pages(enum efi_allocate_type type,
				enum efi_memory_type memory_type,
				efi_uintn_t pages, uint64_t *memory)
{
	int err;
	u64 efi_addr, len;
	uint flags;
	efi_status_t ret;
	phys_addr_t addr;

	/* Check import parameters */
	if (memory_type >= EFI_PERSISTENT_MEMORY_TYPE &&
	    memory_type <= 0x6FFFFFFF)
		return EFI_INVALID_PARAMETER;
	if (!memory)
		return EFI_INVALID_PARAMETER;
	len = (u64)pages << EFI_PAGE_SHIFT;
	/* Catch possible overflow on 64bit systems */
	if (sizeof(efi_uintn_t) == sizeof(u64) &&
	    (len >> EFI_PAGE_SHIFT) != (u64)pages)
		return EFI_OUT_OF_RESOURCES;

	if (efi_exec_pool_bitmap && efi_is_exec_mem_type(memory_type)) {
		if (type != EFI_ALLOCATE_ADDRESS ||
		    efi_exec_pool_contains(*memory, pages) ||
		    memory_type == EFI_RUNTIME_SERVICES_CODE)
			return efi_exec_pool_alloc(type, memory_type, pages,
						   memory);
	}

	flags = LMB_NOOVERWRITE | LMB_NONOTIFY;
	switch (type) {
	case EFI_ALLOCATE_ANY_PAGES:
		/* Any page */
		err = lmb_alloc_mem(LMB_MEM_ALLOC_ANY, EFI_PAGE_SIZE, &addr,
				    len, flags);
		if (err)
			return EFI_OUT_OF_RESOURCES;
		break;
	case EFI_ALLOCATE_MAX_ADDRESS:
		/* Max address */
		addr = map_to_sysmem((void *)(uintptr_t)*memory);

		err = lmb_alloc_mem(LMB_MEM_ALLOC_MAX, EFI_PAGE_SIZE, &addr,
				    len, flags);
		if (err)
			return EFI_OUT_OF_RESOURCES;
		break;
	case EFI_ALLOCATE_ADDRESS:
		if (*memory & EFI_PAGE_MASK)
			return EFI_NOT_FOUND;

		addr = map_to_sysmem((void *)(uintptr_t)*memory);
		if (lmb_alloc_mem(LMB_MEM_ALLOC_ADDR, 0, &addr, len, flags))
			return EFI_NOT_FOUND;
		break;
	default:
		/* UEFI doesn't specify other allocation types */
		return EFI_INVALID_PARAMETER;
	}

	efi_addr = (u64)(uintptr_t)map_sysmem(addr, 0);
	/* Reserve that map in our memory maps */
	ret = efi_update_memory_map(efi_addr, pages, memory_type, true, false);
	if (ret != EFI_SUCCESS) {
		/* Map would overlap, bail out */
		lmb_free(addr, (u64)pages << EFI_PAGE_SHIFT, flags);
		unmap_sysmem((void *)(uintptr_t)efi_addr);
		if (type == EFI_ALLOCATE_ADDRESS)
			return EFI_NOT_FOUND;
		return EFI_OUT_OF_RESOURCES;
	}

	*memory = efi_addr;

	return EFI_SUCCESS;
}

/**
 * efi_free_pages() - free memory pages
 *
 * @memory:	start of the memory area to be freed
 * @pages:	number of pages to be freed
 * Return:	status code
 */
efi_status_t efi_free_pages(uint64_t memory, efi_uintn_t pages)
{
	u64 len;
	long status;
	efi_status_t ret;

	ret = efi_check_allocated(memory, true);
	if (ret != EFI_SUCCESS)
		return ret;

	if (efi_exec_pool_contains(memory, pages))
		return efi_exec_pool_free(memory, pages);

	/* Sanity check */
	if (!memory || (memory & EFI_PAGE_MASK) || !pages) {
		printf("%s: illegal free 0x%llx, 0x%zx\n", __func__,
		       memory, pages);
		return EFI_INVALID_PARAMETER;
	}

	len = (u64)pages << EFI_PAGE_SHIFT;
	/*
	 * The 'memory' variable for sandbox holds a pointer which has already
	 * been mapped with map_sysmem() from efi_allocate_pages(). Convert
	 * it back to an address LMB understands
	 */
	status = lmb_free(map_to_sysmem((void *)(uintptr_t)memory), len,
			  LMB_NOOVERWRITE);
	if (status)
		return EFI_NOT_FOUND;

	unmap_sysmem((void *)(uintptr_t)memory);

	return ret;
}

/**
 * efi_alloc_aligned_pages() - allocate aligned memory pages
 *
 * @len:		len in bytes
 * @memory_type:	usage type of the allocated memory
 * @align:		alignment in bytes
 * Return:		aligned memory or NULL
 */
void *efi_alloc_aligned_pages(u64 len, int memory_type, size_t align)
{
	u64 req_pages = efi_size_in_pages(len);
	u64 true_pages = req_pages + efi_size_in_pages(align) - 1;
	u64 free_pages;
	u64 aligned_mem;
	efi_status_t r;
	u64 mem;

	/* align must be zero or a power of two */
	if (align & (align - 1))
		return NULL;

	/* Check for overflow */
	if (true_pages < req_pages)
		return NULL;

	if (align < EFI_PAGE_SIZE) {
		r = efi_allocate_pages(EFI_ALLOCATE_ANY_PAGES, memory_type,
				       req_pages, &mem);
		return (r == EFI_SUCCESS) ? (void *)(uintptr_t)mem : NULL;
	}

	r = efi_allocate_pages(EFI_ALLOCATE_ANY_PAGES, memory_type,
			       true_pages, &mem);
	if (r != EFI_SUCCESS)
		return NULL;

	aligned_mem = ALIGN(mem, align);
	/* Free pages before alignment */
	free_pages = efi_size_in_pages(aligned_mem - mem);
	if (free_pages)
		efi_free_pages(mem, free_pages);

	/* Free trailing pages */
	free_pages = true_pages - (req_pages + free_pages);
	if (free_pages) {
		mem = aligned_mem + req_pages * EFI_PAGE_SIZE;
		efi_free_pages(mem, free_pages);
	}

	return (void *)(uintptr_t)aligned_mem;
}

/**
 * efi_allocate_pool - allocate memory from pool
 *
 * @pool_type:	type of the pool from which memory is to be allocated
 * @size:	number of bytes to be allocated
 * @buffer:	allocated memory
 * Return:	status code
 */
efi_status_t efi_allocate_pool(enum efi_memory_type pool_type, efi_uintn_t size, void **buffer)
{
	efi_status_t r;
	u64 addr;
	struct efi_pool_allocation *alloc;
	u64 num_pages = efi_size_in_pages(size +
					  sizeof(struct efi_pool_allocation));

	if (!buffer)
		return EFI_INVALID_PARAMETER;

	if (size == 0) {
		*buffer = NULL;
		return EFI_SUCCESS;
	}

	r = efi_allocate_pages(EFI_ALLOCATE_ANY_PAGES, pool_type, num_pages,
			       &addr);
	if (r == EFI_SUCCESS) {
		alloc = (struct efi_pool_allocation *)(uintptr_t)addr;
		alloc->num_pages = num_pages;
		alloc->checksum = checksum(alloc);
		*buffer = alloc->data;
	}

	return r;
}

/**
 * efi_alloc() - allocate boot services data pool memory
 *
 * Allocate memory from pool and zero it out.
 *
 * @size:	number of bytes to allocate
 * Return:	pointer to allocated memory or NULL
 */
void *efi_alloc(size_t size)
{
	void *buf;

	if (efi_allocate_pool(EFI_BOOT_SERVICES_DATA, size, &buf) !=
	    EFI_SUCCESS) {
		log_err("out of memory\n");
		return NULL;
	}
	memset(buf, 0, size);

	return buf;
}

/**
 * efi_realloc() - reallocate boot services data pool memory
 *
 * Reallocate memory from pool for a new size and copy the data from old one.
 *
 * @ptr:	pointer to old buffer
 * @size:	number of bytes to allocate
 * Return:	EFI status to indicate success or not
 */
efi_status_t efi_realloc(void **ptr, size_t size)
{
	efi_status_t ret;
	void *new_ptr;
	struct efi_pool_allocation *alloc;
	u64 num_pages = efi_size_in_pages(size +
					  sizeof(struct efi_pool_allocation));
	size_t old_size;

	if (!*ptr) {
		*ptr = efi_alloc(size);
		if (*ptr)
			return EFI_SUCCESS;
		return EFI_OUT_OF_RESOURCES;
	}

	ret = efi_check_allocated((uintptr_t)*ptr, true);
	if (ret != EFI_SUCCESS)
		return ret;

	alloc = container_of(*ptr, struct efi_pool_allocation, data);

	/* Check that this memory was allocated by efi_allocate_pool() */
	if (((uintptr_t)alloc & EFI_PAGE_MASK) ||
	    alloc->checksum != checksum(alloc)) {
		printf("%s: illegal realloc 0x%p\n", __func__, *ptr);
		return EFI_INVALID_PARAMETER;
	}

	/* Don't realloc. The actual size in pages is the same. */
	if (alloc->num_pages == num_pages)
		return EFI_SUCCESS;

	old_size = alloc->num_pages * EFI_PAGE_SIZE -
		sizeof(struct efi_pool_allocation);

	new_ptr = efi_alloc(size);
	if (!new_ptr)
		return EFI_OUT_OF_RESOURCES;

	/* copy old data to new alloced buffer */
	memcpy(new_ptr, *ptr, min(size, old_size));

	/* free the old buffer */
	efi_free_pool(*ptr);

	*ptr = new_ptr;

	return EFI_SUCCESS;
}

/**
 * efi_free_pool() - free memory from pool
 *
 * @buffer:	start of memory to be freed
 * Return:	status code
 */
efi_status_t efi_free_pool(void *buffer)
{
	efi_status_t ret;
	struct efi_pool_allocation *alloc;

	if (!buffer)
		return EFI_INVALID_PARAMETER;

	ret = efi_check_allocated((uintptr_t)buffer, true);
	if (ret != EFI_SUCCESS)
		return ret;

	alloc = container_of(buffer, struct efi_pool_allocation, data);

	/* Check that this memory was allocated by efi_allocate_pool() */
	if (((uintptr_t)alloc & EFI_PAGE_MASK) ||
	    alloc->checksum != checksum(alloc)) {
		printf("%s: illegal free 0x%p\n", __func__, buffer);
		return EFI_INVALID_PARAMETER;
	}
	/* Avoid double free */
	alloc->checksum = 0;

	ret = efi_free_pages((uintptr_t)alloc, alloc->num_pages);

	return ret;
}

/**
 * efi_get_memory_map() - get map describing memory usage.
 *
 * @memory_map_size:	on entry the size, in bytes, of the memory map buffer,
 *			on exit the size of the copied memory map
 * @memory_map:		buffer to which the memory map is written
 * @map_key:		key for the memory map
 * @descriptor_size:	size of an individual memory descriptor
 * @descriptor_version:	version number of the memory descriptor structure
 * Return:		status code
 */
efi_status_t efi_get_memory_map(efi_uintn_t *memory_map_size,
				struct efi_mem_desc *memory_map,
				efi_uintn_t *map_key,
				efi_uintn_t *descriptor_size,
				uint32_t *descriptor_version)
{
	size_t map_entries;
	efi_uintn_t map_size = 0;
	struct efi_mem_list *lmem;
	efi_uintn_t provided_map_size;

	if (!memory_map_size)
		return EFI_INVALID_PARAMETER;

	provided_map_size = *memory_map_size;

	map_entries = list_count_nodes(&efi_mem);

	map_size = map_entries * sizeof(struct efi_mem_desc);

	*memory_map_size = map_size;

	if (descriptor_size)
		*descriptor_size = sizeof(struct efi_mem_desc);

	if (descriptor_version)
		*descriptor_version = EFI_MEMORY_DESCRIPTOR_VERSION;

	if (provided_map_size < map_size)
		return EFI_BUFFER_TOO_SMALL;

	if (!memory_map)
		return EFI_INVALID_PARAMETER;

	/* Copy list into array */
	/* Return the list in ascending order */
	memory_map = &memory_map[map_entries - 1];
	list_for_each_entry(lmem, &efi_mem, link) {
		*memory_map = lmem->desc;
		memory_map--;
	}

	if (map_key)
		*map_key = efi_memory_map_key;

	return EFI_SUCCESS;
}

/**
 * efi_get_memory_map_alloc() - allocate map describing memory usage
 *
 * The caller is responsible for calling FreePool() if the call succeeds.
 *
 * @map_size:		size of the memory map
 * @memory_map:		buffer to which the memory map is written
 * Return:		status code
 */
efi_status_t efi_get_memory_map_alloc(efi_uintn_t *map_size,
				      struct efi_mem_desc **memory_map)
{
	efi_status_t ret;

	*memory_map = NULL;
	*map_size = 0;
	ret = efi_get_memory_map(map_size, *memory_map, NULL, NULL, NULL);
	if (ret == EFI_BUFFER_TOO_SMALL) {
		*map_size += sizeof(struct efi_mem_desc); /* for the map */
		ret = efi_allocate_pool(EFI_BOOT_SERVICES_DATA, *map_size,
					(void **)memory_map);
		if (ret != EFI_SUCCESS)
			return ret;
		ret = efi_get_memory_map(map_size, *memory_map,
					 NULL, NULL, NULL);
		if (ret != EFI_SUCCESS) {
			efi_free_pool(*memory_map);
			*memory_map = NULL;
		}
	}

	return ret;
}

/**
 * efi_add_known_memory() - add memory types to the EFI memory map
 *
 * This function is to be used to add different memory types other
 * than EFI_CONVENTIONAL_MEMORY to the EFI memory map. The conventional
 * memory is handled by the LMB module and gets added to the memory
 * map through the LMB module.
 *
 * This function may be overridden for architectures specific purposes.
 */
__weak void efi_add_known_memory(void)
{
}

void efi_restore_runtime_services(void)
{
	unsigned long runtime_start, runtime_end, runtime_pages;
	unsigned long runtime_mask = EFI_PAGE_MASK;

#if defined(__aarch64__)
	/*
	 * Runtime Services must be 64KiB aligned according to the
	 * "AArch64 Platforms" section in the UEFI spec (2.7+).
	 */
	runtime_mask = SZ_64K - 1;
#endif

	/*
	 * Add Runtime Services. We mark surrounding boottime code as runtime as
	 * well to fulfill the runtime alignment constraints but avoid padding.
	 */
	runtime_start = (uintptr_t)__efi_runtime_start & ~runtime_mask;
	runtime_end = (uintptr_t)__efi_runtime_stop;
	runtime_end = (runtime_end + runtime_mask) & ~runtime_mask;
	runtime_pages = (runtime_end - runtime_start) >> EFI_PAGE_SHIFT;
	efi_update_memory_map(runtime_start, runtime_pages,
			      EFI_RUNTIME_SERVICES_CODE, false, false);

	efi_psci_restore_memory();
}

/**
 * add_u_boot_and_runtime() - add U-Boot code to memory map
 *
 * Add memory regions for U-Boot's memory and for the runtime services code.
 */
static void add_u_boot_and_runtime(void)
{
	unsigned long uboot_start, uboot_pages;
	unsigned long uboot_stack_size = CONFIG_STACK_SIZE;
	enum efi_memory_type uboot_type = (gd->flags & GD_FLG_SKIP_RELOC) ?
		EFI_BOOT_SERVICES_DATA : EFI_BOOT_SERVICES_CODE;

	/* Add U-Boot */
	uboot_start = ((uintptr_t)map_sysmem(gd->start_addr_sp, 0) -
		       uboot_stack_size) & ~EFI_PAGE_MASK;
	uboot_pages = ((uintptr_t)map_sysmem(gd->ram_top - 1, 0) -
		       uboot_start + EFI_PAGE_MASK) >> EFI_PAGE_SHIFT;
	efi_update_memory_map(uboot_start, uboot_pages, uboot_type,
			      false, false);

	efi_restore_runtime_services();
}

int efi_memory_init(void)
{
	efi_psci_probe_fdt();

	efi_add_known_memory();

	add_u_boot_and_runtime();

	efi_exec_pool_init();

#ifdef CONFIG_EFI_LOADER_BOUNCE_BUFFER
	/* Request a 32bit 64MB bounce buffer region */
	uint64_t efi_bounce_buffer_addr = 0xffffffff;

	if (efi_allocate_pages(EFI_ALLOCATE_MAX_ADDRESS, EFI_BOOT_SERVICES_DATA,
			       (64 * 1024 * 1024) >> EFI_PAGE_SHIFT,
			       &efi_bounce_buffer_addr) != EFI_SUCCESS)
		return -1;

	efi_bounce_buffer = (void*)(uintptr_t)efi_bounce_buffer_addr;
#endif

	return 0;
}

int efi_map_update_notify(phys_addr_t addr, phys_size_t size,
			  enum lmb_map_op op)
{
	u64 efi_addr;
	u64 pages;
	efi_status_t status;

	efi_addr = (uintptr_t)map_sysmem(addr, 0);
	pages = efi_size_in_pages(size + (efi_addr & EFI_PAGE_MASK));
	efi_addr &= ~EFI_PAGE_MASK;

	status = efi_update_memory_map(efi_addr, pages,
				       op == LMB_MAP_OP_RESERVE ?
				       EFI_BOOT_SERVICES_DATA :
				       EFI_CONVENTIONAL_MEMORY,
				       false, false);
	if (status != EFI_SUCCESS) {
		log_err("LMB Map notify failure %lu\n",
			status & ~EFI_ERROR_MASK);
		return -1;
	}
	unmap_sysmem((void *)(uintptr_t)efi_addr);

	return 0;
}

