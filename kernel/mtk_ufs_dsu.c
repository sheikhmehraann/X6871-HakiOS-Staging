#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <miscfs/devfs/devfs.h>
#include <pexpert/pexpert.h>
#include <sys/buf.h>
#include <sys/conf.h>
#include <sys/disk.h>
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/ioctl.h>
#include <sys/mtk_emmc.h>
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/uio.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_unmappable(vm_offset_t phys_addr, vm_size_t size, unsigned int flags);
#define VM_WIMG_WCOMB           0x6
extern addr64_t kvtophys(vm_offset_t addr);
extern void flush_dcache(vm_offset_t va, unsigned length, int phys);

#define UFSHC_PHYS          0x112b0000ULL
#define UFSHC_SIZE          0x3000u
#define UFS_SECTOR          4096u
#define UFS_MAX_BLOCKS      64u

#define UFSHC_IS            0x20u
#define UFSHC_HCS           0x30u
#define UFSHC_HCE           0x34u
#define UFSHC_UTRLBA        0x50u
#define UFSHC_UTRLBAU       0x54u
#define UFSHC_UTRLDBR       0x58u
#define UFSHC_UTRLRSR       0x60u
#define UFSHC_UICCMD        0x90u
#define UFSHC_UICCMDARG1    0x94u
#define UFSHC_UICCMDARG2    0x98u
#define UFSHC_UICCMDARG3    0x9cu

#define UTRD_CT_UFS         (1u << 28)
#define UTRD_DD_IN          (2u << 25)
#define UPIU_COMMAND        0x01u
#define UPIU_FLAG_READ      0x40u
#define UCD_RESPONSE        512u
#define UCD_PRDT            1024u

#define LP_GEOMETRY_MAGIC   0x616c4467u
#define LP_HEADER_MAGIC     0x414c5030u
#define DSU_MAX_EXTENTS     4096u

struct dsu_ext {
	uint64_t sector;
	uint64_t count;
};

static vm_offset_t ufshc;
static lck_grp_t *ufs_lck_grp;
static lck_mtx_t *ufs_lock;
static uint32_t *utrd_buf;
static uint8_t *ucd_buf;
static uint8_t *dma_buf;
static uint64_t utrd_pa, ucd_pa, dma_pa;
static uint8_t ufs_lun = 2;

static uint64_t userdata_lba;
static uint64_t userdata_blocks;
static struct dsu_ext dsu_extents[DSU_MAX_EXTENTS];
static uint32_t dsu_extent_count;
static uint64_t dsu_total_bytes;

static int ufs_bmajor = -1, ufs_cmajor = -1;

static void
ufs_dcache_inv(vm_offset_t va, uint32_t len)
{
	vm_offset_t p = va & ~63ULL;
	vm_offset_t end = va + len;
	__asm__ volatile("dsb sy" ::: "memory");
	for (; p < end; p += 64) {
		__asm__ volatile("dc civac, %0" :: "r"(p) : "memory");
	}
	__asm__ volatile("dsb sy" ::: "memory");
}

static inline uint32_t
ufs_rd(uint32_t off)
{
	return *(volatile uint32_t *)(ufshc + off);
}

static inline void
ufs_wr(uint32_t off, uint32_t val)
{
	*(volatile uint32_t *)(ufshc + off) = val;
}

static uint64_t
le64(const uint8_t *p)
{
	uint64_t v = 0;
	for (int i = 7; i >= 0; i--) {
		v = (v << 8) | p[i];
	}
	return v;
}

static uint32_t
le32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static bool
ufs_init_link(void)
{
	if (!(ufs_rd(UFSHC_HCE) & 1u)) {
		ufs_wr(UFSHC_HCE, 1u);
		for (uint32_t i = 0; i < 1000000u; i++) {
			if (ufs_rd(UFSHC_HCE) & 1u) {
				break;
			}
			delay(1);
		}
		if (!(ufs_rd(UFSHC_HCE) & 1u)) {
			printf("ufs_dsu: HCE timeout\n");
			return false;
		}
	}
	if (!(ufs_rd(UFSHC_HCS) & 1u)) {
		for (int attempt = 0; attempt < 3; attempt++) {
			for (uint32_t i = 0; i < 100000u; i++) {
				if (ufs_rd(UFSHC_HCS) & (1u << 3)) {
					break;
				}
				delay(1);
			}
			ufs_wr(UFSHC_IS, ufs_rd(UFSHC_IS));
			ufs_wr(UFSHC_UICCMDARG1, 0);
			ufs_wr(UFSHC_UICCMDARG2, 0);
			ufs_wr(UFSHC_UICCMDARG3, 0);
			ufs_wr(UFSHC_UICCMD, 0x16u);
			for (uint32_t i = 0; i < 1000000u; i++) {
				if (ufs_rd(UFSHC_IS) & (1u << 10)) {
					break;
				}
				delay(1);
			}
			ufs_wr(UFSHC_IS, (1u << 10));
			if ((ufs_rd(UFSHC_UICCMDARG2) & 0xffu) == 0 && (ufs_rd(UFSHC_HCS) & 1u)) {
				break;
			}
			delay(10000);
		}
	}
	for (uint32_t i = 0; i < 1000000u; i++) {
		if ((ufs_rd(UFSHC_HCS) & 0x7u) == 0x7u) {
			return true;
		}
		delay(1);
	}
	printf("ufs_dsu: link/ready timeout HCS=0x%x\n", ufs_rd(UFSHC_HCS));
	return false;
}

static void
ufs_io_zero(volatile void *p, uint32_t bytes)
{
	volatile uint32_t *w = (volatile uint32_t *)p;
	for (uint32_t i = 0; i < bytes / 4; i++) {
		w[i] = 0;
	}
}

static void
ufs_io_read(void *dst, const volatile void *src, uint32_t bytes)
{
	uint8_t *d = (uint8_t *)dst;
	const volatile uint32_t *s = (const volatile uint32_t *)src;
	uint32_t words = bytes / 4;
	for (uint32_t i = 0; i < words; i++) {
		uint32_t v = s[i];
		d[0] = (uint8_t)v;
		d[1] = (uint8_t)(v >> 8);
		d[2] = (uint8_t)(v >> 16);
		d[3] = (uint8_t)(v >> 24);
		d += 4;
	}
}

static bool
ufs_wait_utrd(volatile uint32_t *utrd)
{
	uint32_t spin = 0;
	if (!(ufs_rd(UFSHC_UTRLRSR) & 1u)) {
		ufs_wr(UFSHC_UTRLBA, (uint32_t)(utrd_pa & 0xffffffffu));
		ufs_wr(UFSHC_UTRLBAU, (uint32_t)(utrd_pa >> 32));
		ufs_wr(UFSHC_UTRLRSR, 1u);
	}
	__asm__ volatile("dsb sy" ::: "memory");
	ufs_wr(UFSHC_UTRLDBR, 1u);
	while (ufs_rd(UFSHC_UTRLDBR) & 1u) {
		if (++spin > 20000000u) {
			return false;
		}
	}
	__asm__ volatile("dsb sy" ::: "memory");
	return (utrd[2] & 0xffu) == 0;
}

static bool
ufs_device_init(void)
{
	for (int i = 0; i < 10; i++) {
		ufs_io_zero(ucd_buf, 2048);
		ucd_buf[0] = 0x00u; /* NOP OUT */
		ufs_io_zero(utrd_buf, 32);
		utrd_buf[0] = UTRD_CT_UFS;
		utrd_buf[2] = 0x0fu;
		utrd_buf[4] = (uint32_t)(ucd_pa & 0xffffffffu);
		utrd_buf[5] = (uint32_t)(ucd_pa >> 32);
		utrd_buf[6] = ((UCD_RESPONSE / 4) & 0xffffu) | (((UCD_RESPONSE / 4) & 0xffffu) << 16);
		utrd_buf[7] = (UCD_PRDT / 4) << 16;
		if (ufs_wait_utrd(utrd_buf) && ucd_buf[UCD_RESPONSE] == 0x20u) {
			break;
		}
		delay(10000);
	}
	ufs_io_zero(ucd_buf, 2048);
	ucd_buf[0] = 0x16u; /* QUERY SET_FLAG fDeviceInit */
	ucd_buf[5] = 0x81u; /* Standard Write Request */
	ucd_buf[12] = 0x06u;
	ucd_buf[13] = 0x01u;
	ufs_io_zero(utrd_buf, 32);
	utrd_buf[0] = UTRD_CT_UFS;
	utrd_buf[2] = 0x0fu;
	utrd_buf[4] = (uint32_t)(ucd_pa & 0xffffffffu);
	utrd_buf[5] = (uint32_t)(ucd_pa >> 32);
	utrd_buf[6] = ((UCD_RESPONSE / 4) & 0xffffu) | (((UCD_RESPONSE / 4) & 0xffffu) << 16);
	utrd_buf[7] = (UCD_PRDT / 4) << 16;
	ufs_wait_utrd(utrd_buf);
	for (int i = 0; i < 100; i++) {
		ufs_io_zero(ucd_buf, 2048);
		ucd_buf[0] = 0x16u; /* QUERY READ_FLAG fDeviceInit */
		ucd_buf[5] = 0x01u; /* Standard Read Request */
		ucd_buf[12] = 0x05u;
		ucd_buf[13] = 0x01u;
		ufs_io_zero(utrd_buf, 32);
		utrd_buf[0] = UTRD_CT_UFS;
		utrd_buf[2] = 0x0fu;
		utrd_buf[4] = (uint32_t)(ucd_pa & 0xffffffffu);
		utrd_buf[5] = (uint32_t)(ucd_pa >> 32);
		utrd_buf[6] = ((UCD_RESPONSE / 4) & 0xffffu) | (((UCD_RESPONSE / 4) & 0xffffu) << 16);
		utrd_buf[7] = (UCD_PRDT / 4) << 16;
		if (ufs_wait_utrd(utrd_buf) && ucd_buf[UCD_RESPONSE + 23] == 0) {
			return true;
		}
		delay(10000);
	}
	return true;
}

static bool
ufs_read_blocks_once(uint8_t lun, uint64_t lba, uint32_t count, void *dst, uint8_t *scsi_status)
{
	uint32_t bytes = count * UFS_SECTOR;
	volatile uint8_t *cmd = ucd_buf;
	volatile uint32_t *prdt = (volatile uint32_t *)(ucd_buf + UCD_PRDT);
	uint32_t spin = 0;

	if (count == 0 || count > UFS_MAX_BLOCKS) {
		return false;
	}

	ufs_io_zero(cmd, 64);
	cmd[0] = UPIU_COMMAND;
	cmd[1] = UPIU_FLAG_READ;
	cmd[2] = lun;
	cmd[12] = (uint8_t)(bytes >> 24);
	cmd[13] = (uint8_t)(bytes >> 16);
	cmd[14] = (uint8_t)(bytes >> 8);
	cmd[15] = (uint8_t)bytes;
	cmd[16] = 0x28;
	cmd[18] = (uint8_t)(lba >> 24);
	cmd[19] = (uint8_t)(lba >> 16);
	cmd[20] = (uint8_t)(lba >> 8);
	cmd[21] = (uint8_t)lba;
	cmd[23] = (uint8_t)(count >> 8);
	cmd[24] = (uint8_t)count;

	prdt[0] = (uint32_t)(dma_pa & 0xffffffffu);
	prdt[1] = (uint32_t)(dma_pa >> 32);
	prdt[2] = 0;
	prdt[3] = bytes - 1;

	ufs_io_zero(utrd_buf, 32);
	utrd_buf[0] = UTRD_CT_UFS | UTRD_DD_IN;
	utrd_buf[2] = 0x0f;
	utrd_buf[4] = (uint32_t)(ucd_pa & 0xffffffffu);
	utrd_buf[5] = (uint32_t)(ucd_pa >> 32);
	utrd_buf[6] = ((UCD_RESPONSE / 4) & 0xffffu) | (((UCD_RESPONSE / 4) & 0xffffu) << 16);
	utrd_buf[7] = ((UCD_PRDT / 4) << 16) | 1u;

	__asm__ volatile("dsb sy" ::: "memory");

	if (!(ufs_rd(UFSHC_UTRLRSR) & 1u)) {
		ufs_wr(UFSHC_UTRLBA, (uint32_t)(utrd_pa & 0xffffffffu));
		ufs_wr(UFSHC_UTRLBAU, (uint32_t)(utrd_pa >> 32));
		ufs_wr(UFSHC_UTRLRSR, 1u);
	}
	ufs_wr(UFSHC_UTRLDBR, 1u);
	while (ufs_rd(UFSHC_UTRLDBR) & 1u) {
		if (++spin > 20000000u) {
			return false;
		}
	}
	__asm__ volatile("dsb sy" ::: "memory");

	if ((utrd_buf[2] & 0xffu) != 0) {
		*scsi_status = 0xff;
		return false;
	}
	*scsi_status = ucd_buf[UCD_RESPONSE + 7];
	if (*scsi_status != 0) {
		return false;
	}
	ufs_io_read(dst, dma_buf, bytes);
	return true;
}

static bool
ufs_read_blocks(uint8_t lun, uint64_t lba, uint32_t count, void *dst)
{
	uint8_t st = 0;
	for (int retry = 0; retry < 5; retry++) {
		if (ufs_read_blocks_once(lun, lba, count, dst, &st)) {
			return true;
		}
		if (st != 0x02) {
			break;
		}
	}
	return false;
}

static bool
find_gpt_part(uint8_t lun, const char *want, uint64_t *out_lba, uint64_t *out_blocks)
{
	uint8_t *sec = kalloc_data(UFS_SECTOR * 32, Z_WAITOK);
	if (sec == NULL) {
		return false;
	}
	if (!ufs_read_blocks(lun, 1, 1, sec) || memcmp(sec, "EFI PART", 8) != 0) {
		kfree_data(sec, UFS_SECTOR * 32);
		return false;
	}
	uint64_t ent_lba = le64(sec + 72);
	uint32_t nent = le32(sec + 80);
	uint32_t esz = le32(sec + 84);
	uint32_t blocks = (nent * esz + UFS_SECTOR - 1) / UFS_SECTOR;
	if (blocks == 0 || blocks > 32 || esz < 128) {
		kfree_data(sec, UFS_SECTOR * 32);
		return false;
	}
	if (!ufs_read_blocks(lun, ent_lba, blocks, sec)) {
		kfree_data(sec, UFS_SECTOR * 32);
		return false;
	}
	for (uint32_t i = 0; i < nent; i++) {
		const uint8_t *e = sec + i * esz;
		bool match = true;
		for (uint32_t j = 0; want[j] != '\0'; j++) {
			if (e[56 + j * 2] != (uint8_t)want[j] || e[56 + j * 2 + 1] != 0) {
				match = false;
				break;
			}
		}
		if (match && e[56 + strlen(want) * 2] == 0 && e[56 + strlen(want) * 2 + 1] == 0) {
			uint64_t first = le64(e + 32);
			uint64_t last = le64(e + 40);
			*out_lba = first;
			*out_blocks = last - first + 1;
			kfree_data(sec, UFS_SECTOR * 32);
			return true;
		}
	}
	kfree_data(sec, UFS_SECTOR * 32);
	return false;
}

static bool
parse_dsu_ext_arg(void)
{
	char arg[256];
	if (!PE_parse_boot_argn("dsu_ext", arg, sizeof(arg))) {
		return false;
	}
	const char *p = arg;
	uint32_t idx = 0;
	uint64_t total = 0;
	while (*p && idx < DSU_MAX_EXTENTS) {
		uint64_t sec = 0, cnt = 0;
		while (*p >= '0' && *p <= '9') {
			sec = sec * 10 + (uint64_t)(*p++ - '0');
		}
		if (*p != ':') {
			break;
		}
		p++;
		while (*p >= '0' && *p <= '9') {
			cnt = cnt * 10 + (uint64_t)(*p++ - '0');
		}
		if (cnt == 0) {
			break;
		}
		dsu_extents[idx].sector = sec;
		dsu_extents[idx].count = cnt;
		total += cnt * 512ULL;
		idx++;
		if (*p == ',') {
			p++;
		} else {
			break;
		}
	}
	if (idx == 0 || total == 0) {
		return false;
	}
	dsu_extent_count = idx;
	dsu_total_bytes = total;
	return true;
}

static bool
find_dsu_extents(void)
{
	uint64_t meta_lba = 0, meta_blocks = 0;
	if (!ufs_init_link()) {
		return false;
	}
	ufs_device_init();
	printf("ufs_dsu: HCS=0x%x UTRLRSR=0x%x\n", ufs_rd(UFSHC_HCS), ufs_rd(UFSHC_UTRLRSR));
	if (!find_gpt_part(ufs_lun, "metadata", &meta_lba, &meta_blocks) ||
	    !find_gpt_part(ufs_lun, "userdata", &userdata_lba, &userdata_blocks)) {
		printf("ufs_dsu: GPT lookup failed (meta=%llu userdata=%llu)\n", meta_lba, userdata_lba);
		return false;
	}
	printf("ufs_dsu: meta=%llu+%llu userdata=%llu+%llu\n", meta_lba, meta_blocks, userdata_lba, userdata_blocks);
	if (parse_dsu_ext_arg()) {
		printf("ufs_dsu: using dsu_ext boot-arg (%u extents)\n", dsu_extent_count);
		return true;
	}
	uint8_t *buf = kalloc_data(UFS_SECTOR * 16, Z_WAITOK);
	if (buf == NULL) {
		return false;
	}
	uint64_t userdata_512 = userdata_blocks * (UFS_SECTOR / 512u);
	uint64_t scan_limit = meta_blocks > 16384 ? 16384 : meta_blocks;
	for (uint64_t off = 0; off + 2 <= scan_limit; off += 15) {
		uint32_t chunk = (uint32_t)(scan_limit - off > 16 ? 16 : scan_limit - off);
		if (!ufs_read_blocks(ufs_lun, meta_lba + off, chunk, buf)) {
			continue;
		}
		for (uint32_t b = 0; b + 2 <= chunk; b++) {
			const uint8_t *p = buf + b * UFS_SECTOR;
			if (le32(p) != LP_GEOMETRY_MAGIC || le32(p + 4096) != LP_HEADER_MAGIC) {
				continue;
			}
			const uint8_t *h = p + 4096;
			uint32_t hsz = le32(h + 8), tsz = le32(h + 44);
			uint32_t po = le32(h + 80), pn = le32(h + 84), ps = le32(h + 88);
			uint32_t eo = le32(h + 92), en = le32(h + 96), es = le32(h + 100);
			if (hsz < 128 || hsz > 256 || ps < 52 || es < 24 || tsz > (chunk - b - 1) * UFS_SECTOR) {
				continue;
			}
			const uint8_t *t = h + hsz;
			for (uint32_t i = 0; i < pn; i++) {
				const uint8_t *e = t + po + (size_t)i * ps;
				if (memcmp(e, "system_gsi\0", 11) != 0) {
					continue;
				}
				uint32_t first = le32(e + 40), n = le32(e + 44);
				if (n == 0 || n > DSU_MAX_EXTENTS || first + n > en) {
					continue;
				}
				uint64_t total = 0;
				for (uint32_t x = 0; x < n; x++) {
					const uint8_t *ex = t + eo + (size_t)(first + x) * es;
					uint64_t cnt = le64(ex);
					uint32_t typ = le32(ex + 8);
					uint64_t sec = le64(ex + 12);
					if (typ != 0 || sec + cnt > userdata_512) {
						total = 0;
						break;
					}
					dsu_extents[x].sector = sec;
					dsu_extents[x].count = cnt;
					total += cnt * 512ULL;
				}
				if (total > 0) {
					dsu_extent_count = n;
					dsu_total_bytes = total;
					kfree_data(buf, UFS_SECTOR * 16);
					return true;
				}
			}
		}
	}
	kfree_data(buf, UFS_SECTOR * 16);
	return false;
}

static bool
dsu_read_bytes(uint64_t off, uint32_t len, void *dst)
{
	uint8_t *blk = kalloc_data(UFS_SECTOR, Z_WAITOK);
	if (blk == NULL) {
		return false;
	}
	uint8_t *out = (uint8_t *)dst;
	while (len > 0) {
		uint64_t sec512 = off / 512ULL;
		uint64_t ext_base = 0;
		bool found = false;
		for (uint32_t i = 0; i < dsu_extent_count; i++) {
			if (sec512 >= ext_base && sec512 < ext_base + dsu_extents[i].count) {
				uint64_t rel_512 = dsu_extents[i].sector + (sec512 - ext_base);
				uint64_t ufs_lba = userdata_lba + (rel_512 >> 3);
				uint32_t in_sec_off = (uint32_t)((rel_512 & 7u) * 512u + (off % 512ULL));
				if (in_sec_off == 0 && len >= UFS_SECTOR) {
					uint64_t rem_512 = dsu_extents[i].count - (sec512 - ext_base);
					uint32_t ext_blks = (uint32_t)(rem_512 >> 3);
					uint32_t want_blks = len / UFS_SECTOR;
					if (want_blks > ext_blks) {
						want_blks = ext_blks;
					}
					if (want_blks > UFS_MAX_BLOCKS) {
						want_blks = UFS_MAX_BLOCKS;
					}
					if (want_blks > 0) {
						uint32_t take = want_blks * UFS_SECTOR;
						if (!ufs_read_blocks(ufs_lun, ufs_lba, want_blks, out)) {
							kfree_data(blk, UFS_SECTOR);
							return false;
						}
						out += take;
						off += take;
						len -= take;
						found = true;
						break;
					}
				}
				uint32_t take = UFS_SECTOR - in_sec_off;
				if (take > len) {
					take = len;
				}
				if (!ufs_read_blocks(ufs_lun, ufs_lba, 1, blk)) {
					kfree_data(blk, UFS_SECTOR);
					return false;
				}
				memcpy(out, blk + in_sec_off, take);
				out += take;
				off += take;
				len -= take;
				found = true;
				break;
			}
			ext_base += dsu_extents[i].count;
		}
		if (!found) {
			kfree_data(blk, UFS_SECTOR);
			return false;
		}
	}
	kfree_data(blk, UFS_SECTOR);
	return true;
}

static int ufs_open(__unused dev_t dev, int flags, __unused int devtype, __unused struct proc *p) { return (flags & FWRITE) ? EROFS : 0; }
static int ufs_close(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p) { return 0; }
static int ufs_size(__unused dev_t dev) { return 512; }

static void
ufs_strategy(struct buf *bp)
{
	uint64_t off = (uint64_t)buf_blkno(bp) * 512ULL;
	uint32_t len = (uint32_t)buf_count(bp);
	void *addr = (void *)buf_dataptr(bp);
	bool mapped = false;
	if (!(buf_flags(bp) & B_READ)) {
		buf_seterror(bp, EROFS);
		buf_biodone(bp);
		return;
	}
	if (off + len > dsu_total_bytes) {
		buf_seterror(bp, EINVAL);
		buf_biodone(bp);
		return;
	}
	if (addr == NULL && len > 0) {
		caddr_t va = NULL;
		if (buf_map(bp, &va) != 0 || va == NULL) {
			buf_seterror(bp, EIO);
			buf_biodone(bp);
			return;
		}
		addr = va;
		mapped = true;
	}
	lck_mtx_lock(ufs_lock);
	bool ok = dsu_read_bytes(off, len, addr);
	lck_mtx_unlock(ufs_lock);
	if (mapped) {
		buf_unmap(bp);
	}
	buf_setresid(bp, ok ? 0 : len);
	if (!ok) {
		buf_seterror(bp, EIO);
	}
	buf_biodone(bp);
}

static int
ufs_ioctl(__unused dev_t dev, u_long cmd, caddr_t data, __unused int flags, __unused struct proc *p)
{
	switch (cmd) {
	case DKIOCGETBLOCKSIZE:
		*(uint32_t *)data = 512;
		return 0;
	case DKIOCSETBLOCKSIZE:
		return *(uint32_t *)data == 512 ? 0 : EINVAL;
	case DKIOCGETBLOCKCOUNT:
		*(uint64_t *)data = dsu_total_bytes / 512ULL;
		return 0;
	case DKIOCISWRITABLE:
		*(uint32_t *)data = 0;
		return 0;
	case DKIOCGETMAXBLOCKCOUNTREAD:
		*(uint64_t *)data = (UFS_MAX_BLOCKS * UFS_SECTOR) / 512u;
		return 0;
	default:
		return ENOTTY;
	}
}

static int
ufs_read(dev_t dev, struct uio *uio, __unused int ioflag)
{
	return physio(ufs_strategy, NULL, dev, B_READ, (u_int (*)(buf_t))ufs_size, uio, 512);
}

static const struct bdevsw ufs_bdevsw = {
	.d_open = ufs_open, .d_close = ufs_close, .d_strategy = ufs_strategy,
	.d_ioctl = ufs_ioctl, .d_dump = eno_dump, .d_psize = ufs_size, .d_type = D_DISK,
};

static const struct cdevsw ufs_cdevsw = {
	.d_open = ufs_open, .d_close = ufs_close, .d_read = ufs_read, .d_write = eno_rdwrt,
	.d_ioctl = ufs_ioctl, .d_stop = eno_stop, .d_reset = eno_reset, .d_ttys = NULL,
	.d_select = eno_select, .d_mmap = eno_mmap, .d_strategy = eno_strat,
	.d_reserved_1 = eno_getc, .d_reserved_2 = eno_putc, .d_type = D_DISK,
};

#define UFS_DMA_PHYS        0x49000000ULL
#define UFS_DMA_TOTAL       0x42000u

int
mtk_emmc_root(dev_t *root)
{
	if (ufs_bmajor >= 0) {
		*root = makedev(ufs_bmajor, 0);
		return 0;
	}
	ufshc = ml_io_map(UFSHC_PHYS, UFSHC_SIZE);
	vm_offset_t dma_va = ml_io_map_unmappable(UFS_DMA_PHYS, UFS_DMA_TOTAL, VM_WIMG_WCOMB);
	if (!ufshc || !dma_va) {
		return ENXIO;
	}
	utrd_buf = (uint32_t *)dma_va;
	ucd_buf = (uint8_t *)(dma_va + 0x1000u);
	dma_buf = (uint8_t *)(dma_va + 0x2000u);
	utrd_pa = UFS_DMA_PHYS;
	ucd_pa = UFS_DMA_PHYS + 0x1000ULL;
	dma_pa = UFS_DMA_PHYS + 0x2000ULL;
	ufs_lck_grp = lck_grp_alloc_init("mtk_ufs", LCK_GRP_ATTR_NULL);
	ufs_lock = lck_mtx_alloc_init(ufs_lck_grp, LCK_ATTR_NULL);

	if (!find_dsu_extents()) {
		printf("ufs_dsu: system_gsi not found in metadata/userdata\n");
		return ENXIO;
	}
	printf("ufs_dsu: system_gsi %llu bytes (%u extents)\n", dsu_total_bytes, dsu_extent_count);
	ufs_bmajor = bdevsw_add(-1, &ufs_bdevsw);
	if (ufs_bmajor < 0 || (ufs_cmajor = cdevsw_add_with_bdev(-1, &ufs_cdevsw, ufs_bmajor)) < 0) {
		return ENXIO;
	}
	*root = makedev(ufs_bmajor, 0);
	return 0;
}

void
mtk_emmc_devfs(void)
{
	if (ufs_bmajor >= 0 && ufs_cmajor >= 0) {
		devfs_make_node(makedev(ufs_bmajor, 0), DEVFS_BLOCK, UID_ROOT, GID_OPERATOR, 0640, "emmc0");
		devfs_make_node(makedev(ufs_cmajor, 0), DEVFS_CHAR, UID_ROOT, GID_OPERATOR, 0640, "remmc0");
	}
}
