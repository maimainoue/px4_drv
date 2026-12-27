// fzfw.c

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "fzfw.h"

int fzfw_validate(const uint8_t *buf, size_t len, size_t expect_size)
{
	if (!buf || len != expect_size)
		return -1;
	if (memcmp(buf, FZFW_MAGIC, FZFW_MAGIC_SIZE))
		return -1;
	return 0;
}

static int load_file(const char *path, uint8_t **buf, size_t *size)
{
	FILE *fp;
	long sz;
	uint8_t *b;

#if defined(_WIN32) || defined(_WIN64)
	if (fopen_s(&fp, path, "rb") || !fp)
#else
	fp = fopen(path, "rb");
	if (!fp)
#endif
		return -1;
	if (fseek(fp, 0, SEEK_END) || (sz = ftell(fp)) < 0 || fseek(fp, 0, SEEK_SET)) {
		fclose(fp);
		return -1;
	}
	b = (uint8_t *)malloc(sz ? (size_t)sz : 1);
	if (!b) {
		fclose(fp);
		return -1;
	}
	if (sz > 0 && fread(b, (size_t)sz, 1, fp) < 1) {
		free(b);
		fclose(fp);
		return -1;
	}
	fclose(fp);
	*buf = b;
	*size = (size_t)sz;
	return 0;
}

/* サブディレクトリ候補。パッケージは Driver.zip を展開すると
 * Driver/x64 と Driver/x86 の双方に同じ 2 本が入る。 */
static const char * const fzfw_subdirs[] = {
	"",
	"Driver",
	"Driver/x64",
	"Driver/x86",
};

static int load_one(const char *pkg_dir, const char *name, size_t expect_size,
		    uint8_t **buf, size_t *size)
{
	size_t i;

	for (i = 0; i < sizeof(fzfw_subdirs) / sizeof(fzfw_subdirs[0]); i++) {
		char path[1024];
		uint8_t *b = NULL;
		size_t sz = 0;

		if (fzfw_subdirs[i][0])
			snprintf(path, sizeof(path), "%s/%s/%s", pkg_dir, fzfw_subdirs[i], name);
		else
			snprintf(path, sizeof(path), "%s/%s", pkg_dir, name);
		if (load_file(path, &b, &sz))
			continue;
		if (fzfw_validate(b, sz, expect_size)) {
			free(b);
			continue;
		}
		*buf = b;
		*size = sz;
		return 0;
	}
	return -1;
}

int fzfw_extract(const char *pkg_dir, uint8_t **idle, size_t *idle_len,
		 uint8_t **trc, size_t *trc_len)
{
	uint8_t *ib = NULL, *tb = NULL;
	size_t il = 0, tl = 0;

	if (!pkg_dir || !idle || !idle_len || !trc || !trc_len)
		return -1;
	if (load_one(pkg_dir, "gvmvpfz_idle.bin", FZFW_IDLE_SIZE, &ib, &il))
		return -1;
	if (load_one(pkg_dir, "gvmvpfz_trc.bin", FZFW_TRC_SIZE, &tb, &tl)) {
		free(ib);
		return -1;
	}
	*idle = ib;
	*idle_len = il;
	*trc = tb;
	*trc_len = tl;
	return 0;
}
