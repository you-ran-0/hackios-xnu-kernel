#ifndef _ANNIBALE_UFS_RW_INC_
#define _ANNIBALE_UFS_RW_INC_

/*
 * Bytes [offset, offset + len) of partition part into dst, whatever their alignment, through the
 * loader: the native blocks that cover them are read a buffer at a time and the wanted bytes
 * copied out.
 */
static int
ufs_read_mailbox(uint32_t part, uint64_t offset, uint8_t *dst, uint64_t len)
{
	uint64_t nbs = ufs_page->part[part].block_size, per = ufs_buffer_size / nbs;
	static uint8_t *bounce;
	int error = 0;

	if (bounce == NULL) {
		bounce = kalloc_data(ufs_buffer_size, Z_WAITOK);
		if (bounce == NULL) {
			return ENOMEM;
		}
	}
	lck_mtx_lock(&ufs_lock);
	if (ufshc_list_in()) {
		/* this kernel's own transfer list is in the controller: UEFI's driver must not be asked to ring */
		if (ufs_mailbox_refused++ < 4) {
			printf("ufs: %s: not asked of the loader while this kernel's own transfer list is in\n",
			    ufs_page->part[part].name);
		}
		lck_mtx_unlock(&ufs_lock);
		return EIO;
	}
	while (len > 0 && error == 0) {
		uint64_t first = offset / nbs, skip = offset % nbs;
		uint64_t count = (skip + len + nbs - 1) / nbs, take;

		if (count > per) {
			count = per;
		}
		take = count * nbs - skip;
		if (take > len) {
			take = len;
		}
		if (skip == 0 && take == count * nbs) {
			error = ufs_request(BLOCK_OP_READ, part, first, count, dst, NULL);   /* whole blocks: straight in */
		} else {
			error = ufs_request(BLOCK_OP_READ, part, first, count, bounce, NULL);
			if (error == 0) {
				memcpy(dst, bounce + skip, (size_t)take);
			}
		}
		offset += take;
		dst += take;
		len -= take;
	}
	lck_mtx_unlock(&ufs_lock);
	return error;
}

/* The same, through this kernel's own driver: the partition's unit, from where it begins there */
static int
ufs_read_native(uint32_t part, uint64_t offset, uint8_t *dst, uint64_t len)
{
	if (part >= ufs_parts || ufs_lun[part] == 0xff) {
		return ENXIO;
	}
	return ufshc_read(ufs_lun[part], ufs_lun_offset[part] + offset, dst, len);
}

/* The switches of lists, with the loader's mailbox held: nothing is asked of UEFI meanwhile */
static int
ufs_native_in(bool prove)
{
	int error;

	lck_mtx_lock(&ufs_lock);
	/* (a loader that did not answer may still be inside UEFI's driver) */
	error = ufs_dead ? EIO : ufshc_switch_in(prove);
	lck_mtx_unlock(&ufs_lock);
	return error;
}

static int
ufs_native_out(const char *why)
{
	int error;

	lck_mtx_lock(&ufs_lock);
	error = ufshc_switch_out(why);
	lck_mtx_unlock(&ufs_lock);
	return error;
}

/* The way chosen (ufs_native=, kern.annibale.ufs_native); if this kernel's own fails, the loader's */
static int
ufs_read(uint32_t part, uint64_t offset, uint8_t *dst, uint64_t len)
{
	if (ufs_native_on && ufs_lun[part] != 0xff) {
		int error = ufs_read_native(part, offset, dst, len);

		if (error == 0) {
			return 0;
		}
		if (ufs_native_on) {
			ufs_native_on = false;
			ufs_native_fallbacks++;
			printf("ufs: %s: bytes %llu..%llu: this kernel's own read failed (%d); through the loader from now on\n",
			    ufs_page->part[part].name, offset, offset + len - 1, error);
		}
		ufs_native_out("a read failed");
	}
	return ufs_read_mailbox(part, offset, dst, len);
}

/* Writes go to darwin_var and darwin_nvram only, in whole blocks, inside the partition. */
static int
ufs_write_allowed(uint32_t part, uint64_t offset, uint64_t len)
{
	uint64_t nbs;

	if (!ufs_ready || part >= ufs_parts ||
	    ((int)part != ufs_darwin_var_part && (int)part != ufs_darwin_nvram_part)) {
		ufs_write_refused++;
		return EROFS;
	}
	nbs = ufs_page->part[part].block_size;
	if (len == 0 || offset % nbs != 0 || len % nbs != 0) {
		return EINVAL;
	}
	if (offset > ufs_part_bytes(part) || len > ufs_part_bytes(part) - offset) {
		ufs_write_refused++;
		return EROFS;
	}
	return 0;
}

/*
 * Whole blocks [offset, offset + len) of ufs_darwin_var, from src.
 * Writes are routed directly through ufshc_write to native hardware multi-slot queues
 * when ufs_native_on is active, or through the loader's Block I/O mailbox otherwise.
 */
static int
ufs_write_fua(uint32_t part, uint64_t offset, const uint8_t *src, uint64_t len, bool fua)
{
	uint64_t nbs, per;
	int error = ufs_write_allowed(part, offset, len);

	if (error != 0) {
		return error;
	}
	nbs = ufs_page->part[part].block_size;
	if (ufs_native_on && ufs_lun[part] != 0xff) {
		return ufshc_write(ufs_lun[part], ufs_lun_offset[part] + offset, src, len, fua);
	}
	per = ufs_buffer_size / nbs;
	lck_mtx_lock(&ufs_lock);
	while (len > 0 && error == 0) {
		uint64_t count = len / nbs;
		if (count > per) {
			count = per;
		}
		error = ufs_request(BLOCK_OP_WRITE, part, offset / nbs, count, NULL, src);
		offset += count * nbs;
		src += count * nbs;
		len -= count * nbs;
	}
	lck_mtx_unlock(&ufs_lock);
	if (error != 0) {
		ufs_write_errors++;
	}
	return error;
}

static int
ufs_write(uint32_t part, uint64_t offset, const uint8_t *src, uint64_t len)
{
	return ufs_write_fua(part, offset, src, len, false);
}

/* ---- the devices ---- */

static int
ufs_open(dev_t dev, int flags, __unused int devtype, __unused proc_t p)
{
	uint32_t part = (uint32_t)minor(dev);

	if (!ufs_ready || part >= ufs_parts || (ufs_page->part[part].flags & BLOCK_PART_UNIT)) {
		return ENXIO;
	}
	if ((flags & FWRITE) && (ufs_darwin_var_part < 0 || part != (uint32_t)ufs_darwin_var_part)) {
		return EROFS;           /* block devices of this driver never write unless it's darwin_var */
	}
	return 0;
}

/* The same, for the character devices: darwin_var may be opened for writes. */
static int
ufs_copen(dev_t dev, int flags, int devtype, proc_t p)
{
	return ufs_open(dev, flags, devtype, p);
}

static int
ufs_close(__unused dev_t dev, __unused int flags, __unused int devtype, __unused proc_t p)
{
	return 0;
}

static int
ufs_cclose(dev_t dev, int flags, int devtype, proc_t p)
{
	return ufs_close(dev, flags, devtype, p);
}

static void
ufs_strategy(buf_t bp)
{
	uint32_t part = (uint32_t)minor(buf_device(bp));
	uint64_t offset, len, size;
	int error;

	if (!ufs_ready || part >= ufs_parts) {
		buf_seterror(bp, ENXIO);
		buf_biodone(bp);
		return;
	}
	size = ufs_part_bytes(part);
	offset = (uint64_t)buf_blkno(bp) * ufs_bsize[part];
	len = buf_count(bp);
	if (offset >= size) {
		buf_seterror(bp, offset == size ? 0 : EINVAL);
		buf_setresid(bp, buf_count(bp));
		buf_biodone(bp);
		return;
	}
	if (offset + len > size) {
		len = size - offset;
	}

	bool is_read = (buf_flags(bp) & B_READ) != 0;

	if (!is_read && (ufs_darwin_var_part < 0 || part != (uint32_t)ufs_darwin_var_part)) {
		buf_seterror(bp, EROFS);         /* this device never writes */
		buf_biodone(bp);
		return;
	}

	if (ufs_native_on && ufs_lun[part] != 0xff) {
		int err = ufshc_strategy_async(bp, ufs_lun[part], ufs_lun_offset[part] + offset, !is_read);
		if (err == 0) {
			return; /* Completed asynchronously via GICv3 SPI 297 interrupt and completion thread */
		}
	}

	/* Synchronous fallback */
	caddr_t data = (caddr_t)buf_dataptr(bp);
	bool mapped = false;
	if (data == NULL) {
		if (buf_map(bp, &data) != 0 || data == NULL) {
			buf_seterror(bp, ENOMEM);
			buf_setresid(bp, buf_count(bp));
			buf_biodone(bp);
			return;
		}
		mapped = true;
	}

	if (!is_read) {
		error = ufs_write_fua(part, offset, (const uint8_t *)data, len, (buf_flags(bp) & B_FUA) != 0);
	} else {
		error = ufs_read(part, offset, (uint8_t *)data, len);
	}
	if (mapped) {
		buf_unmap(bp);
	}
	buf_setresid(bp, (uint32_t)(buf_count(bp) - (error ? 0 : len)));
	if (error) {
		buf_seterror(bp, error);
	}
	buf_biodone(bp);
}

static int
ufs_ioctl(dev_t dev, u_long cmd, caddr_t data, __unused int fflag, __unused proc_t p)
{
	uint32_t part = (uint32_t)minor(dev), native;

	if (!ufs_ready || part >= ufs_parts) {
		return ENXIO;
	}
	native = ufs_page->part[part].block_size;
	switch (cmd) {
	case DKIOCGETBLOCKSIZE:
		*(uint32_t *)data = ufs_bsize[part];
		return 0;
	case DKIOCSETBLOCKSIZE:
		/*
		 * spec_open() sets the block size to 512 to count the device in 512-byte blocks and
		 * then back, and treats a refusal as a broken device; reads are by byte here, so any
		 * power of two from 512 to the native block size will do.
		 */
		if (*(uint32_t *)data < 512 || *(uint32_t *)data > native ||
		    (*(uint32_t *)data & (*(uint32_t *)data - 1)) != 0) {
			return EINVAL;
		}
		ufs_bsize[part] = *(uint32_t *)data;
		return 0;
	case DKIOCGETPHYSICALBLOCKSIZE:
		*(uint32_t *)data = native;
		return 0;
	case DKIOCGETBLOCKCOUNT:
		*(uint64_t *)data = ufs_part_bytes(part) / ufs_bsize[part];
		return 0;
	case DKIOCISWRITABLE:
		if (ufs_darwin_var_part >= 0 && part == (uint32_t)ufs_darwin_var_part) {
			*(uint32_t *)data = 1;
			return 0;
		}
		*(uint32_t *)data = 0;  /* read only for other partitions */
		return 0;
	case DKIOCGETMAXBLOCKCOUNTREAD:
		*(uint64_t *)data = ufs_buffer_size / ufs_bsize[part];
		return 0;
	case DKIOCSYNCHRONIZECACHE:
		if (ufs_darwin_var_part < 0 || part != (uint32_t)ufs_darwin_var_part) {
			return EROFS;
		}
		if (ufs_native_on && ufs_lun[part] != 0xff) {
			return ufshc_sync_cache(ufs_lun[part]);
		}
		return 0;
	case DKIOCUNMAP: {
		dk_unmap_t *unmap = (dk_unmap_t *)data;
		uint32_t bsz = ufs_bsize[part] ? ufs_bsize[part] : 4096u;
		if (ufs_darwin_var_part < 0 || part != (uint32_t)ufs_darwin_var_part) {
			return EROFS;
		}
		if (unmap == NULL || unmap->extents == NULL || unmap->extentsCount == 0) {
			return 0;
		}
		if (ufs_native_on && ufs_lun[part] != 0xff) {
			for (uint32_t i = 0; i < unmap->extentsCount; i++) {
				uint64_t off = unmap->extents[i].offset;
				uint64_t elen = unmap->extents[i].length;
				if (off % bsz != 0 || elen % bsz != 0) {
					return EINVAL;
				}
				uint64_t lba = (ufs_lun_offset[part] + off) / bsz;
				uint32_t blocks = (uint32_t)(elen / bsz);
				int err = ufshc_unmap(ufs_lun[part], lba, blocks);
				if (err != 0) {
					return err;
				}
			}
			return 0;
		}
		return 0;
	}
	case DKIOCGETFEATURES: {
		uint32_t features = 0;
		if (ufs_darwin_var_part >= 0 && part == (uint32_t)ufs_darwin_var_part) {
			features |= DK_FEATURE_FORCE_UNIT_ACCESS | DK_FEATURE_UNMAP | DK_FEATURE_BARRIER;
		}
		*(uint32_t *)data = features;
		return 0;
	}
	default:
		return ENOTTY;
	}
}

static int
ufs_psize(dev_t dev)
{
	uint32_t part = (uint32_t)minor(dev);

	return ufs_ready && part < ufs_parts ? (int)ufs_bsize[part] : -1;
}

/*
 * A read of /dev/rufs_NAME: a bufferful at a time into memory of this kernel's and out to the
 * reader with uiomove. Not physio, which hands the driver the reader's own address to copy to --
 * and this kernel may not touch user memory itself (PAN): the copy has to go through uiomove.
 * Nothing of this driver is held while it does, for a fault in the reader's memory can come back
 * here as a read of the storage.
 */
static int
ufs_cread(dev_t dev, struct uio *uio, __unused int ioflag)
{
	uint32_t part = (uint32_t)minor(dev);
	uint64_t size;
	uint8_t *bounce;
	int error = 0;

	if (!ufs_ready || part >= ufs_parts) {
		return ENXIO;
	}
	size = ufs_part_bytes(part);
	if (uio_offset(uio) < 0) {
		return EINVAL;
	}
	bounce = kalloc_data(ufs_buffer_size, Z_WAITOK);
	if (bounce == NULL) {
		return ENOMEM;
	}
	while (error == 0 && uio_resid(uio) > 0 && (uint64_t)uio_offset(uio) < size) {
		uint64_t at = (uint64_t)uio_offset(uio), want = (uint64_t)uio_resid(uio);

		if (want > ufs_buffer_size) {
			want = ufs_buffer_size;
		}
		if (want > size - at) {
			want = size - at;
		}
		error = ufs_read(part, at, bounce, want);
		if (error == 0) {
			error = uiomove((caddr_t)bounce, (int)want, uio);
		}
	}
	kfree_data(bounce, ufs_buffer_size);
	return error;
}

/*
 * A write to /dev/rufs_darwin_var: whole blocks, out of user memory
 * a bufferful at a time and into the partition.
 */
static int
ufs_cwrite(dev_t dev, struct uio *uio, __unused int ioflag)
{
	uint32_t part = (uint32_t)minor(dev);
	uint64_t nbs;
	uint8_t *bounce;
	int error = 0;

	if (!ufs_ready || part >= ufs_parts) {
		return ENXIO;
	}
	if (ufs_darwin_var_part < 0 || part != (uint32_t)ufs_darwin_var_part) {
		return EROFS;
	}
	nbs = ufs_page->part[part].block_size;
	if (uio_offset(uio) < 0 || (uint64_t)uio_offset(uio) % nbs != 0 || (uint64_t)uio_resid(uio) % nbs != 0) {
		return EINVAL;
	}
	bounce = kalloc_data(ufs_buffer_size, Z_WAITOK);
	if (bounce == NULL) {
		return ENOMEM;
	}
	while (error == 0 && uio_resid(uio) > 0) {
		user_ssize_t want = uio_resid(uio);
		off_t at = uio_offset(uio);

		if (want > (user_ssize_t)ufs_buffer_size) {
			want = (user_ssize_t)ufs_buffer_size;
		}
		error = uiomove((caddr_t)bounce, (int)want, uio);
		if (error == 0) {
			error = ufs_write(part, (uint64_t)at, bounce, (uint64_t)want);
			if (error != 0) {
				uio_setoffset(uio, at);
				uio_setresid(uio, uio_resid(uio) + want);
			}
		}
	}
	kfree_data(bounce, ufs_buffer_size);
	return error;
}

bool
annibale_ufs_var_info(uint64_t *size_bytes_out)
{
	int part = ufs_darwin_var_part;

	if (!ufs_ready || part < 0 || (uint32_t)part >= ufs_parts) {
		return false;
	}
	if (size_bytes_out != NULL) {
		*size_bytes_out = ufs_part_bytes((uint32_t)part);
	}
	return true;
}

extern boolean_t ml_get_interrupts_enabled(void);

/* Bytes of partition part; with interrupts off only a write, polled, through this kernel's own driver. */
static int
ufs_part_io(uint32_t part, bool write, uint64_t offset, void *buf, uint64_t len)
{
	if (!ml_get_interrupts_enabled()) {
		/* loader_panic_sync_ufs: no lock and no sleep, which only the native controller can do */
		int error = write ? ufs_write_allowed(part, offset, len) : EBUSY;

		if (error == 0 && !(ufs_native_on && ufs_lun[part] != 0xff)) {
			error = EBUSY;
		}
		return error != 0 ? error :
		       ufshc_write_polled(ufs_lun[part], ufs_lun_offset[part] + offset, (const uint8_t *)buf, len);
	}
	if (write) {
		return ufs_write(part, offset, (const uint8_t *)buf, len);
	}
	return ufs_read(part, offset, (uint8_t *)buf, len);
}

int
annibale_ufs_var_io(bool write, uint64_t offset, void *buf, uint64_t len)
{
	int part = ufs_darwin_var_part;

	if (!ufs_ready || part < 0 || (uint32_t)part >= ufs_parts) {
		return ENXIO;
	}
	return ufs_part_io((uint32_t)part, write, offset, buf, len);
}

int
annibale_ufs_part_read(const char *part_name, uint64_t offset, void *buf, uint64_t len)
{
	if (!ufs_ready || part_name == NULL || buf == NULL || len == 0) {
		return ENXIO;
	}
	for (uint32_t i = 0; i < ufs_parts; i++) {
		if ((ufs_page->part[i].flags & BLOCK_PART_UNIT) == 0 &&
		    strcmp(ufs_page->part[i].name, part_name) == 0) {
			uint64_t pbytes = ufs_part_bytes(i);
			if (offset >= pbytes || len > pbytes - offset) {
				return EINVAL;
			}
			return ufs_read(i, offset, (uint8_t *)buf, len);
		}
	}
	return ENOENT;
}

static bool
ufs_fat83_name(const char *name, char out11[11])
{
	memset(out11, ' ', 11);
	const char *dot = strchr(name, '.');
	size_t base_len = dot ? (size_t)(dot - name) : strlen(name);
	if (base_len == 0 || base_len > 8) return false;
	for (size_t i = 0; i < base_len; i++) {
		char c = name[i];
		out11[i] = (c >= 'a' && c <= 'z') ? (char)(c - 32) : c;
	}
	if (dot != NULL) {
		const char *ext = dot + 1;
		size_t ext_len = strlen(ext);
		if (ext_len > 3) return false;
		for (size_t i = 0; i < ext_len; i++) {
			char c = ext[i];
			out11[8 + i] = (c >= 'a' && c <= 'z') ? (char)(c - 32) : c;
		}
	}
	return true;
}

static bool
ufs_lfn_eq(const char *a, const char *b)
{
	while (*a != '\0' && *b != '\0') {
		char ca = (*a >= 'A' && *a <= 'Z') ? (char)(*a + 32) : *a;
		char cb = (*b >= 'A' && *b <= 'Z') ? (char)(*b + 32) : *b;
		if (ca != cb) return false;
		a++;
		b++;
	}
	return *a == '\0' && *b == '\0';
}

static void
ufs_lfn_feed(const uint8_t *ent, char lfn[256])
{
	static const uint8_t offs[13] = { 1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30 };
	unsigned ord = ent[0] & 0x1fu;
	if ((ent[0] & 0x40u) != 0) {
		memset(lfn, 0, 256);
	}
	if (ord == 0 || ord > 19) return;
	unsigned base = (ord - 1u) * 13u;
	for (unsigned k = 0; k < 13u && base + k < 255u; k++) {
		uint16_t ch = (uint16_t)(ent[offs[k]] | (ent[offs[k] + 1] << 8));
		if (ch == 0x0000u || ch == 0xffffu) {
			lfn[base + k] = '\0';
			break;
		}
		lfn[base + k] = (ch < 128u) ? (char)ch : '?';
	}
}

/*
 * One directory of a FAT16 volume (dir_clus 0: the root directory): the entry called `name`, by its
 * 8.3 or its long name in either case, a directory or a file as asked. `sec` is 4096 bytes to read into.
 */
static bool
ufs_fat16_lookup(const char *part, uint32_t fat_off, uint32_t root_off, uint32_t root_sz, uint32_t data_off,
    uint32_t csize, uint8_t *sec, uint16_t dir_clus, const char *name, bool want_dir, uint16_t *clus, uint32_t *size)
{
	char target11[11], lfn[256] = { 0 };
	bool has_83 = ufs_fat83_name(name, target11);
	uint16_t cur = dir_clus;

	for (unsigned hop = 0; hop < 4096; hop++) {
		uint64_t base = dir_clus == 0 ? root_off : data_off + (uint64_t)(cur - 2u) * csize;
		uint32_t span = dir_clus == 0 ? root_sz : csize;

		for (uint32_t off = 0; off < span; off += 4096) {
			uint32_t ask = span - off > 4096 ? 4096 : span - off;
			if (annibale_ufs_part_read(part, base + off, sec, ask) != 0) return false;
			for (uint32_t e = 0; e < ask; e += 32) {
				if (sec[e] == 0x00) return false;
				if (sec[e] == 0xe5) { lfn[0] = '\0'; continue; }
				if (sec[e + 11] == 0x0f) { ufs_lfn_feed(sec + e, lfn); continue; }
				if ((sec[e + 11] & 0x08) == 0 && ((sec[e + 11] & 0x10) != 0) == want_dir &&
				    ((has_83 && memcmp(sec + e, target11, 11) == 0) || (lfn[0] != '\0' && ufs_lfn_eq(lfn, name)))) {
					*clus = (uint16_t)(sec[e + 26] | (sec[e + 27] << 8));
					memcpy(size, sec + e + 28, 4);
					return true;
				}
				lfn[0] = '\0';
			}
		}
		if (dir_clus == 0) return false;
		uint8_t fe[2];
		if (annibale_ufs_part_read(part, fat_off + (uint32_t)cur * 2u, fe, 2) != 0) return false;
		cur = (uint16_t)(fe[0] | (fe[1] << 8));
		if (cur < 2 || cur >= 0xfff8) return false;
	}
	return false;
}

/*
 * A file of the modem firmware volume by its path from the volume's root, components separated by
 * '/': its size, and its bytes when dst_buf is given. The first of the four partitions that has it.
 */
typedef bool (*annibale_fat16_sink_t)(void *ctx, uint64_t offset, const uint8_t *data, uint32_t len);

static bool
ufs_fat16_path_read_impl(const char *path, uint64_t *size_out, volatile void *dst_buf, uint64_t dst_cap,
    annibale_fat16_sink_t sink, void *sink_ctx)
{
	static const char *const parts[4] = {
		"modem_a", "modemfirmware_a", "modem_b", "modemfirmware_b"
	};

	uint8_t *sec = kalloc_data(8192, Z_WAITOK);
	if (sec == NULL) return false;

	for (unsigned p = 0; p < 4; p++) {
		if (annibale_ufs_part_read(parts[p], 0, sec, 512) != 0) continue;
		uint16_t bps = (uint16_t)(sec[11] | (sec[12] << 8));
		uint8_t spc = sec[13];
		uint16_t rsvd = (uint16_t)(sec[14] | (sec[15] << 8));
		uint8_t nfats = sec[16];
		uint16_t root_ents = (uint16_t)(sec[17] | (sec[18] << 8));
		uint16_t spf = (uint16_t)(sec[22] | (sec[23] << 8));
		if ((bps != 512 && bps != 4096) || spc == 0 || nfats == 0 || root_ents == 0 || spf == 0) continue;

		uint32_t fat_off = (uint32_t)rsvd * bps;
		uint32_t root_off = fat_off + (uint32_t)nfats * spf * bps;
		uint32_t root_sz = (uint32_t)root_ents * 32u;
		uint32_t data_off = root_off + ((root_sz + bps - 1u) & ~(bps - 1u));
		uint32_t csize = (uint32_t)spc * bps;

		uint16_t file_clus = 0, cur;
		uint32_t file_sz = 0;
		bool found = true;
		for (const char *at = path; found && *at != '\0';) {
			char name[256];
			size_t n = 0;

			while (at[n] != '\0' && at[n] != '/') n++;
			if (n == 0 || n >= sizeof(name)) { found = false; break; }
			memcpy(name, at, n);
			name[n] = '\0';
			found = ufs_fat16_lookup(parts[p], fat_off, root_off, root_sz, data_off, csize, sec, file_clus, name,
			    at[n] == '/', &file_clus, &file_sz) && file_clus >= 2;
			at += n + (at[n] == '/' ? 1u : 0u);
		}
		if (!found || file_sz == 0) continue;
		if (size_out != NULL) *size_out = file_sz;
		if (dst_buf == NULL && sink == NULL) {
			kfree_data(sec, 8192);
			return true;
		}
		if (file_sz > dst_cap) break;

		uint32_t rem = file_sz, written = 0;
		uint32_t io_cap = 262144u;
		uint8_t *io_buf = kalloc_data(io_cap, Z_WAITOK);
		if (io_buf == NULL) {
			io_buf = sec;
			io_cap = 4096u;
		}
		uint8_t *fat_sec = sec + 4096;
		uint32_t fat_sec_base = UINT32_MAX;
		cur = file_clus;
		volatile uint8_t *out = (volatile uint8_t *)dst_buf;
		for (unsigned hop = 0; hop < 8192 && rem > 0 && cur >= 2 && cur < 0xfff8; hop++) {
			uint32_t run = 1;
			uint16_t nxt = cur;
			bool run_broke = false;
			while (rem > run * csize && run < 256) {
				uint32_t ent_off = fat_off + (uint32_t)nxt * 2u;
				uint32_t aligned = ent_off & ~4095u;
				if (aligned != fat_sec_base) {
					if (annibale_ufs_part_read(parts[p], aligned, fat_sec, 4096) != 0) break;
					fat_sec_base = aligned;
				}
				uint32_t idx = ent_off - aligned;
				uint16_t c2 = (uint16_t)(fat_sec[idx] | (fat_sec[idx + 1] << 8));
				if (c2 != nxt + 1) {
					nxt = c2;
					run_broke = true;
					break;
				}
				nxt = c2;
				run++;
			}
			if (!run_broke) {
				uint32_t ent_off = fat_off + (uint32_t)nxt * 2u;
				uint32_t aligned = ent_off & ~4095u;
				if (aligned != fat_sec_base &&
				    annibale_ufs_part_read(parts[p], aligned, fat_sec, 4096) == 0) {
					fat_sec_base = aligned;
				}
				if (aligned == fat_sec_base) {
					uint32_t idx = ent_off - aligned;
					nxt = (uint16_t)(fat_sec[idx] | (fat_sec[idx + 1] << 8));
				} else {
					nxt = 0xffff;
				}
			}
			uint32_t chunk = run * csize;
			if (chunk > rem) chunk = rem;
			uint64_t disk_off = data_off + (uint64_t)(cur - 2u) * csize;
			for (uint32_t off = 0; off < chunk; off += io_cap) {
				uint32_t ask = chunk - off > io_cap ? io_cap : chunk - off;
				if (annibale_ufs_part_read(parts[p], disk_off + off, io_buf, ask) != 0) {
					rem = 1;
					cur = 0xffff;
					break;
				}
				if (sink != NULL) {
					if (!sink(sink_ctx, (uint64_t)written + off, io_buf, ask)) {
						rem = 1;
						cur = 0xffff;
						break;
					}
					continue;
				}
				volatile uint8_t *dst_p = out + written + off;
				uint32_t b = 0;
				while (b < ask && (((uintptr_t)(dst_p + b)) & 7UL) != 0) {
					dst_p[b] = io_buf[b];
					b++;
				}
				while (b + 8u <= ask) {
					uint64_t w;
					memcpy(&w, io_buf + b, sizeof(w));
					*(volatile uint64_t *)(dst_p + b) = w;
					b += 8u;
				}
				while (b < ask) {
					dst_p[b] = io_buf[b];
					b++;
				}
			}
			if (cur == 0xffff) break;
			written += chunk;
			rem -= chunk;
			cur = nxt;
		}
		if (io_buf != sec) {
			kfree_data(io_buf, io_cap);
		}
		if (rem == 0) {
			kfree_data(sec, 8192);
			return true;
		}
	}
	kfree_data(sec, 8192);
	return false;
}

bool
annibale_ufs_fat16_path_read(const char *path, uint64_t *size_out, volatile void *dst_buf, uint64_t dst_cap)
{
	return ufs_fat16_path_read_impl(path, size_out, dst_buf, dst_cap, NULL, NULL);
}

/* A firmware image by name: image/NAME on that volume. */
bool
annibale_ufs_fat16_fw_read(const char *name, uint64_t *size_out, volatile void *dst_buf, uint64_t dst_cap)
{
	char path[160];

	if ((size_t)snprintf(path, sizeof(path), "image/%s", name) >= sizeof(path)) {
		return false;
	}
	return annibale_ufs_fat16_path_read(path, size_out, dst_buf, dst_cap);
}

bool
annibale_ufs_fat16_fw_stream(const char *name, uint64_t *size_out, uint64_t dst_cap,
    annibale_fat16_sink_t sink, void *sink_ctx)
{
	char path[160];

	if (sink == NULL || (size_t)snprintf(path, sizeof(path), "image/%s", name) >= sizeof(path)) {
		return false;
	}
	return ufs_fat16_path_read_impl(path, size_out, NULL, dst_cap, sink, sink_ctx);
}

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void annibale_spmi_lock(void);
extern void annibale_spmi_unlock(void);
extern void PESetUTCTimeOfDay(clock_sec_t secs, clock_usec_t usecs);
extern void clock_initialize_calendar(void);

#define UFS_RTC_EPOCH_END 4102444800ULL /* 2100-01-01 UTC */

static bool
ufs_spmi_rtc_seconds(uint32_t *seconds)
{
	if (!annibale_platform_is_annibale()) return false;
	vm_offset_t core = ml_io_map(0x0c400000UL, 0x3000UL);
	vm_offset_t obsrv = ml_io_map(0x0c440000UL, 0x80000UL);
	if (core == 0 || obsrv == 0) return false;
	if ((*(volatile uint32_t *)core & 0xf0000000u) < 0x70000000u) return false;
	uint32_t max_ch = *(volatile uint32_t *)(core + 4) & 0x7ffu;
	if (max_ch == 0 || max_ch > 1024u) max_ch = 1024u;
	uint32_t rtc_ch = max_ch;
	for (uint32_t n = 0; n < max_ch; n++) {
		uint32_t map = *(volatile uint32_t *)(core + 0x2000UL + 4UL * n);
		uint32_t ppid = (map >> 8) & 0xfffu;
		if (ppid == 0x061u || ppid == 0x060u) {
			rtc_ch = n;
			if (ppid == 0x061u) break;
		}
	}
	if (rtc_ch >= max_ch) return false;
	vm_offset_t ch = obsrv + 0x20UL * rtc_ch;
	uint32_t st = 0;
	annibale_spmi_lock();
	*(volatile uint32_t *)(ch + 0x00) = (13u << 27) | (0x48u << 4) | 3u;
	for (unsigned i = 0; i < 4000; i++) {
		st = *(volatile uint32_t *)(ch + 0x08);
		if (st & 1u) break;
	}
	bool ok = (st & 0xfu) == 1u;
	if (ok) {
		*seconds = *(volatile uint32_t *)(ch + 0x18);
	}
	annibale_spmi_unlock();
	return ok;
}

static uint32_t
ufs_ext4_block0(uint32_t ino, uint32_t inodes_per_grp, uint16_t inode_sz, uint16_t desc_sz)
{
	uint8_t gd[32], ibuf[256];
	uint32_t grp = (ino - 1u) / inodes_per_grp;
	uint32_t idx = (ino - 1u) % inodes_per_grp;
	if (annibale_ufs_part_read("persist", 4096ULL + (uint64_t)grp * desc_sz, gd, sizeof(gd)) != 0) return 0;
	uint32_t itable = 0;
	memcpy(&itable, gd + 8, 4);
	if (itable == 0) return 0;
	if (annibale_ufs_part_read("persist", (uint64_t)itable * 4096ULL + (uint64_t)idx * inode_sz, ibuf, sizeof(ibuf)) != 0) return 0;
	uint32_t flags = 0, blk = 0;
	memcpy(&flags, ibuf + 0x20, 4);
	if ((flags & 0x80000u) != 0) {
		uint16_t magic = 0, entries = 0, depth = 0;
		memcpy(&magic, ibuf + 0x28, 2);
		memcpy(&entries, ibuf + 0x28 + 2, 2);
		memcpy(&depth, ibuf + 0x28 + 6, 2);
		if (magic != 0xf30au || entries == 0 || depth != 0) return 0;
		memcpy(&blk, ibuf + 0x28 + 12 + 8, 4);
	} else {
		memcpy(&blk, ibuf + 0x28, 4);
	}
	return blk;
}

static uint32_t
ufs_ext4_lookup(uint8_t *sec, uint32_t dir_ino, const char *name,
    uint32_t inodes_per_grp, uint16_t inode_sz, uint16_t desc_sz)
{
	uint32_t blk = ufs_ext4_block0(dir_ino, inodes_per_grp, inode_sz, desc_sz);
	if (blk == 0 || annibale_ufs_part_read("persist", (uint64_t)blk * 4096ULL, sec, 4096) != 0) return 0;
	size_t nlen = strlen(name);
	for (uint32_t off = 0; off + 8u <= 4096u; ) {
		uint32_t entry_ino = 0;
		uint16_t rec_len = 0;
		memcpy(&entry_ino, sec + off, 4);
		memcpy(&rec_len, sec + off + 4, 2);
		uint8_t elen = sec[off + 6];
		if (rec_len < 8u || off + rec_len > 4096u) break;
		if (entry_ino != 0 && elen == nlen && memcmp(sec + off + 8, name, nlen) == 0) {
			return entry_ino;
		}
		off += rec_len;
	}
	return 0;
}

static void
annibale_ufs_sync_rtc(void)
{
	/* The host can supply UTC seconds for a USB boot when the RTC offset is stale. */
	char boot_epoch[12];
	if (PE_parse_boot_arg_str("boot_epoch", boot_epoch, sizeof(boot_epoch))) {
		char *end;
		unsigned long epoch = strtoul(boot_epoch, &end, 10);
		if (end == boot_epoch + 10 && *end == '\0' &&
		    epoch >= 1700000000UL && epoch < UFS_RTC_EPOCH_END) {
			PESetUTCTimeOfDay((clock_sec_t)epoch, 0);
			clock_initialize_calendar();
			printf("ufs: RTC synced: boot_epoch -> UTC %lu\n", epoch);
			return;
		}
	}
	if (!annibale_platform_is_annibale()) {
		return;
	}

	uint8_t *sec = kalloc_data(4096, Z_WAITOK);
	if (sec == NULL) return;
	if (annibale_ufs_part_read("persist", 0, sec, 4096) == 0) {
		uint16_t magic = 0, inode_sz = 0, desc_sz = 32;
		uint32_t log_bs = 0, inodes_per_grp = 0, incompat = 0;
		memcpy(&log_bs, sec + 1024 + 0x18, 4);
		memcpy(&inodes_per_grp, sec + 1024 + 0x28, 4);
		memcpy(&magic, sec + 1024 + 0x38, 2);
		memcpy(&inode_sz, sec + 1024 + 0x58, 2);
		memcpy(&incompat, sec + 1024 + 0x60, 4);
		if ((incompat & 0x80u) != 0) {
			memcpy(&desc_sz, sec + 1024 + 0xfe, 2);
		}
		if (magic == 0xef53u && log_bs == 2u && inodes_per_grp != 0 &&
		    inode_sz >= 128u && inode_sz <= 1024u && desc_sz >= 32u && desc_sz <= 1024u) {
			uint32_t time_ino = ufs_ext4_lookup(sec, 2u, "time", inodes_per_grp, inode_sz, desc_sz);
			uint32_t ats_ino = time_ino ? ufs_ext4_lookup(sec, time_ino, "ats_2", inodes_per_grp, inode_sz, desc_sz) : 0;
			if (ats_ino == 0 && time_ino != 0) {
				ats_ino = ufs_ext4_lookup(sec, time_ino, "ats_1", inodes_per_grp, inode_sz, desc_sz);
			}
			uint32_t ats_blk = ats_ino ? ufs_ext4_block0(ats_ino, inodes_per_grp, inode_sz, desc_sz) : 0;
			uint64_t ats_ms = 0;
			if (ats_blk != 0 && annibale_ufs_part_read("persist", (uint64_t)ats_blk * 4096ULL, &ats_ms, 8) == 0 &&
			    ats_ms > 1700000000000ULL) {
				uint32_t rtc_secs;
				if (!ufs_spmi_rtc_seconds(&rtc_secs)) {
					printf("ufs: PMK8550 RTC read failed; retaining the platform clock\n");
				} else {
					uint64_t seconds = ats_ms / 1000ULL + rtc_secs;
					if (seconds >= UFS_RTC_EPOCH_END) {
						printf("ufs: RTC and persist offset exceed the UTC range; retaining the platform clock\n");
					} else {
						clock_sec_t utc_sec = (clock_sec_t)seconds;
						clock_usec_t utc_usec = (clock_usec_t)((ats_ms % 1000ULL) * 1000ULL);
						PESetUTCTimeOfDay(utc_sec, utc_usec);
						clock_initialize_calendar();
						printf("ufs: RTC synced: PMK8550=%u s, persist /time/ats=%llu ms -> UTC %lu.%06u\n",
						    rtc_secs, ats_ms, (unsigned long)utc_sec, (unsigned)utc_usec);
					}
				}
			}
		}
	}
	kfree_data(sec, 4096);
}

static const struct bdevsw ufs_bdevsw = {
	.d_open     = ufs_open,
	.d_close    = ufs_close,
	.d_strategy = ufs_strategy,
	.d_ioctl    = ufs_ioctl,
	.d_dump     = eno_dump,
	.d_psize    = ufs_psize,
	.d_type     = D_DISK,
};

static const struct cdevsw ufs_cdevsw = {
	.d_open       = ufs_copen,
	.d_close      = ufs_cclose,
	.d_read       = ufs_cread,
	.d_write      = ufs_cwrite,
	.d_ioctl      = ufs_ioctl,
	.d_stop       = eno_stop,
	.d_reset      = eno_reset,
	.d_ttys       = NULL,
	.d_select     = eno_select,
	.d_mmap       = eno_mmap,
	.d_strategy   = eno_strat,
	.d_reserved_1 = eno_getc,
	.d_reserved_2 = eno_putc,
	.d_type       = D_DISK,
};

#endif /* _ANNIBALE_UFS_RW_INC_ */
