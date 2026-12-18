// dt181fw.c
//
// StationTV LE.app から PIX-DT181-PU0 のファームウェア束 (P181A1) を
// 組み立てる。素材の出どころはすべてアプリの中:
//   - fpga: PDLayerPixy のファイルオフセット 0x37ac59 に Base64 で
//     埋め込まれたビットストリーム (932,900 文字)
//   - bootstrap: PDLayerPixy の仮想アドレス 0x14a4bd + 0x10ce98f から
//     読む 16 バイト (Mach-O のセグメント対応で解決する)
//   - validation: アプリ内のフレームワークとプラグイン 24 ファイルを
//     決まった順序で連結した MD5 (16 バイト) に、Contents/Resources/
//     tag.dat (48 バイト) を連結した 64 バイト
//
// PDLayerPixy の SHA-256 が対応版 (StationTV LE 2.3.3.1) と一致しない
// 場合は組み立てない。各セクションも manifest の大きさと SHA-256 で
// 検証し、1 つでも合わなければ失敗にする。

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dt181fw.h"
#include "sha256.h"
#include "md5.h"

/* 対応する PDLayerPixy (StationTV LE 2.3.3.1) の SHA-256 */
#define DT181_PD_SHA256	"c10c313ede85952d261f787af9b1084cd101292e6c1e11dfd46b446ad7d4e190"

/* Base64 埋め込みビットストリームの位置と長さ (PDLayerPixy 内) */
#define DT181_BASE64_OFFSET	0x37ac59
#define DT181_BASE64_LENGTH	932900

/* bootstrap を読む仮想アドレス */
#define DT181_BOOTSTRAP_ADDR	(0x14a4bd + 0x10ce98f)

/* Contents/Resources/tag.dat の大きさ */
#define DT181_TAG_SIZE	48

const struct dt181_expect dt181_expect_default = {
	DT181_FPGA_SIZE,
	DT181_BOOTSTRAP_SIZE,
	DT181_VALIDATION_SIZE,
	"e481f33e9fa092593246330461ce9616be26938de4078a9a0157f8e13efd686e",
	"d3d17f344c73a86c158a657cb646106c84fb397157b1141aae9dc70127b45426",
	"21499c18a876951686ecb36829de7b26621428cba8d13d1e73bd7df8b10e4815"
};

/* validation の MD5 の対象。順序が検証値そのものなので変えない。 */
static const char *dt181_frameworks[] = {
	"AliasFile", "CorePixy", "LoginItemsManager", "LogUtility",
	"PDLayerPixy", "Pixy", "PixyGraph", "px_mpegvd", "SerialKeyUtility",
	"SkinManager", "Sparkle", "TSReceiver", "TVCore", "WDLibrary"
};

static const char *dt181_plugins[] = {
	"AACDec", "AudioOutputter", "DataSource", "DefaultPixy",
	"OpenGLViewVideoOutputter", "TSDemuxer", "TSFileSource",
	"TSRecorder", "VideoDec"
};

#define DT181_FRAMEWORK_NUM	(sizeof(dt181_frameworks) / sizeof(dt181_frameworks[0]))
#define DT181_PLUGIN_NUM	(sizeof(dt181_plugins) / sizeof(dt181_plugins[0]))

static uint32_t le32_load(const uint8_t *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static void le32_store(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
	p[2] = (uint8_t)(v >> 16);
	p[3] = (uint8_t)(v >> 24);
}

static int load_file(const char *path, uint8_t **buf, size_t *size)
{
	FILE *fp;
	long sz;
	uint8_t *b;

#if defined(_WIN32) || defined(_WIN64)
	if (fopen_s(&fp, path, "rb") || !fp) {
#else
	fp = fopen(path, "rb");
	if (!fp) {
#endif
		fprintf(stderr, "Couldn't open file '%s' to read.\n", path);
		return -1;
	}

	if (fseek(fp, 0, SEEK_END) || (sz = ftell(fp)) < 0 || fseek(fp, 0, SEEK_SET)) {
		fprintf(stderr, "Failed to seek in file '%s'.\n", path);
		fclose(fp);
		return -1;
	}

	b = (uint8_t *)malloc(sz > 0 ? (size_t)sz : 1);
	if (!b) {
		fprintf(stderr, "No enough memory.\n");
		fclose(fp);
		return -1;
	}

	if (sz > 0 && fread(b, (size_t)sz, 1, fp) < 1) {
		fprintf(stderr, "Failed to read from file '%s'.\n", path);
		free(b);
		fclose(fp);
		return -1;
	}

	fclose(fp);
	*buf = b;
	*size = (size_t)sz;
	return 0;
}

/* path の組み立て。収まらない場合は失敗にする (切り捨てたパスで
 * 別ファイルを読まないため)。 */
static int join_path(char *dst, size_t dst_size, const char *base, const char *suffix)
{
	int n = snprintf(dst, dst_size, "%s/%s", base, suffix);

	if (n < 0 || (size_t)n >= dst_size) {
		fprintf(stderr, "Path is too long: '%s/%s'\n", base, suffix);
		return -1;
	}
	return 0;
}

static int base64_value(int c)
{
	if (c >= 'A' && c <= 'Z')
		return c - 'A';
	if (c >= 'a' && c <= 'z')
		return c - 'a' + 26;
	if (c >= '0' && c <= '9')
		return c - '0' + 52;
	if (c == '+')
		return 62;
	if (c == '/')
		return 63;
	return -1;
}

int dt181_base64_decode(const char *in, size_t in_len, uint8_t *out, size_t out_cap, size_t *out_len)
{
	size_t i, o = 0, pad = 0;

	if (in_len % 4) {
		fprintf(stderr, "Invalid Base64 length: %zu\n", in_len);
		return -1;
	}

	if (in_len >= 2 && in[in_len - 2] == '=')
		pad++;
	if (in_len >= 1 && in[in_len - 1] == '=')
		pad++;

	*out_len = (in_len / 4) * 3 - pad;
	if (out && out_cap < *out_len) {
		fprintf(stderr, "Base64 output buffer is too small: %zu < %zu\n", out_cap, *out_len);
		return -1;
	}

	for (i = 0; i < in_len; i += 4) {
		uint32_t v = 0;
		int j, padded = 0;

		for (j = 0; j < 4; j++) {
			char c = in[i + j];

			v <<= 6;
			if (c == '=') {
				/* '=' は末尾のパディングにだけ現れ、その後ろに
				 * データが続く形は受け付けない */
				if (i + 4 != in_len || j < 2) {
					fprintf(stderr, "Invalid Base64 padding.\n");
					return -1;
				}
				padded = 1;
			} else {
				int d = base64_value((uint8_t)c);

				if (d < 0 || padded) {
					fprintf(stderr, "Invalid Base64 character: 0x%02x\n", (uint8_t)c);
					return -1;
				}
				v |= (uint32_t)d;
			}
		}

		if (out) {
			if (o < *out_len)
				out[o] = (uint8_t)(v >> 16);
			if (o + 1 < *out_len)
				out[o + 1] = (uint8_t)(v >> 8);
			if (o + 2 < *out_len)
				out[o + 2] = (uint8_t)v;
		}
		o += 3;
	}

	return 0;
}

int dt181_macho_read(const uint8_t *bin, size_t bin_size, uint32_t address, uint32_t size, uint8_t *out)
{
	uint32_t ncmds, i;
	size_t offset;

	if (bin_size < 4 || bin[0] != 0xce || bin[1] != 0xfa || bin[2] != 0xed || bin[3] != 0xfe) {
		fprintf(stderr, "Not a 32-bit little-endian Mach-O.\n");
		return -1;
	}
	if (bin_size < 28) {
		fprintf(stderr, "Mach-O header is too short: %zu bytes\n", bin_size);
		return -1;
	}

	ncmds = le32_load(bin + 16);
	offset = 28;
	for (i = 0; i < ncmds; i++) {
		uint32_t cmd, cmdsize;

		if (offset + 8 > bin_size) {
			fprintf(stderr, "Load command beyond end of file (offset %zu).\n", offset);
			return -1;
		}
		cmd = le32_load(bin + offset);
		cmdsize = le32_load(bin + offset + 4);
		if (cmdsize < 8) {
			fprintf(stderr, "Invalid load command size: %u\n", cmdsize);
			return -1;
		}

		if (cmd == 1) {	/* LC_SEGMENT */
			uint32_t vmaddr, fileoff, filesize;
			uint64_t start;

			if (offset + 40 > bin_size) {
				fprintf(stderr, "LC_SEGMENT beyond end of file (offset %zu).\n", offset);
				return -1;
			}
			/* コマンド先頭から: segname[16] の後が vmaddr、
			 * 続いて vmsize、fileoff、filesize */
			vmaddr = le32_load(bin + offset + 24);
			fileoff = le32_load(bin + offset + 32);
			filesize = le32_load(bin + offset + 36);
			if ((uint64_t)vmaddr <= address &&
			    (uint64_t)address + size <= (uint64_t)vmaddr + filesize) {
				start = (uint64_t)fileoff + (address - vmaddr);
				if (start + size > bin_size) {
					fprintf(stderr, "Address 0x%x is out of file range.\n", address);
					return -1;
				}
				memcpy(out, bin + start, size);
				return 0;
			}
		}
		offset += cmdsize;
	}

	fprintf(stderr, "Address 0x%x is outside any file-backed segment.\n", address);
	return -1;
}

static int check_section(const char *name, const uint8_t *body, size_t len,
			 size_t expect_size, const char *expect_sha256)
{
	char hex[65];

	if (len != expect_size) {
		fprintf(stderr, "Section '%s' size mismatch: %zu (expected %zu)\n", name, len, expect_size);
		return -1;
	}
	sha256_hex(body, len, hex);
	if (strcmp(hex, expect_sha256)) {
		fprintf(stderr, "Section '%s' SHA-256 mismatch.\n", name);
		return -1;
	}
	return 0;
}

int dt181_pack(const uint8_t *fpga, size_t fpga_len,
	       const uint8_t *bootstrap, size_t bootstrap_len,
	       const uint8_t *validation, size_t validation_len,
	       const struct dt181_expect *expect,
	       uint8_t *out, size_t out_cap, size_t *out_len)
{
	static const uint8_t magic[8] = { 'P', '1', '8', '1', 'A', '1', 0, 0 };
	size_t total = 8 + 12 + fpga_len + bootstrap_len + validation_len;
	uint8_t *p = out;

	if (check_section("fpga", fpga, fpga_len, expect->fpga_size, expect->fpga_sha256) ||
	    check_section("bootstrap", bootstrap, bootstrap_len, expect->bootstrap_size, expect->bootstrap_sha256) ||
	    check_section("validation", validation, validation_len, expect->validation_size, expect->validation_sha256))
		return -1;

	if (out_cap < total) {
		fprintf(stderr, "Bundle output buffer is too small: %zu < %zu\n", out_cap, total);
		return -1;
	}

	memcpy(p, magic, 8);
	p += 8;
	le32_store(p, (uint32_t)fpga_len);
	le32_store(p + 4, (uint32_t)bootstrap_len);
	le32_store(p + 8, (uint32_t)validation_len);
	p += 12;
	memcpy(p, fpga, fpga_len);
	p += fpga_len;
	memcpy(p, bootstrap, bootstrap_len);
	p += bootstrap_len;
	memcpy(p, validation, validation_len);

	*out_len = total;
	return 0;
}

/* ファイルを MD5 へ流し込む。ファイルが無い場合は失敗にする
 * (1 つでも欠けると validation が別物になるため)。 */
static int md5_update_file(struct md5_ctx *ctx, const char *path)
{
	uint8_t buf[65536];
	FILE *fp;
	size_t n;

#if defined(_WIN32) || defined(_WIN64)
	if (fopen_s(&fp, path, "rb") || !fp) {
#else
	fp = fopen(path, "rb");
	if (!fp) {
#endif
		fprintf(stderr, "Couldn't open file '%s' to read.\n", path);
		return -1;
	}
	while ((n = fread(buf, 1, sizeof(buf), fp)) > 0)
		md5_update(ctx, buf, n);
	if (ferror(fp)) {
		fprintf(stderr, "Failed to read from file '%s'.\n", path);
		fclose(fp);
		return -1;
	}
	fclose(fp);
	return 0;
}

int dt181_build_bundle(const char *app_dir, uint8_t **out, size_t *out_len)
{
	int ret = -1;
	char path[4096], suffix[1024];
	uint8_t *pd = NULL, *fpga = NULL, *bundle = NULL;
	uint8_t bootstrap[DT181_BOOTSTRAP_SIZE];
	uint8_t validation[DT181_VALIDATION_SIZE];
	size_t pd_size, fpga_len, bundle_len, i;
	struct md5_ctx md5;
	uint8_t digest[16];
	uint8_t *tag = NULL;
	size_t tag_size;
	char hex[65];

	if (join_path(path, sizeof(path), app_dir,
		      "Contents/Frameworks/PDLayerPixy.framework/Versions/A/PDLayerPixy"))
		return -1;
	if (load_file(path, &pd, &pd_size))
		return -1;

	/* 版のゲート。オフセットと検証値はこの版で確認した値なので、
	 * 別版の PDLayerPixy はここで止める。 */
	sha256_hex(pd, pd_size, hex);
	if (strcmp(hex, DT181_PD_SHA256)) {
		fprintf(stderr, "PDLayerPixy is not from StationTV LE 2.3.3.1 (sha256 %s).\n", hex);
		goto exit;
	}

	/* fpga: Base64 埋め込みをデコードする */
	if (pd_size < DT181_BASE64_OFFSET + DT181_BASE64_LENGTH) {
		fprintf(stderr, "PDLayerPixy is shorter than the embedded Base64: %zu bytes\n", pd_size);
		goto exit;
	}
	if (dt181_base64_decode((const char *)pd + DT181_BASE64_OFFSET, DT181_BASE64_LENGTH,
				NULL, 0, &fpga_len))
		goto exit;
	fpga = (uint8_t *)malloc(fpga_len);
	if (!fpga) {
		fprintf(stderr, "No enough memory.\n");
		goto exit;
	}
	if (dt181_base64_decode((const char *)pd + DT181_BASE64_OFFSET, DT181_BASE64_LENGTH,
				fpga, fpga_len, &fpga_len))
		goto exit;

	/* bootstrap: 仮想アドレスから読む */
	if (dt181_macho_read(pd, pd_size, DT181_BOOTSTRAP_ADDR, DT181_BOOTSTRAP_SIZE, bootstrap))
		goto exit;

	/* validation: 24 ファイルの MD5 + tag.dat */
	md5_init(&md5);
	for (i = 0; i < DT181_FRAMEWORK_NUM; i++) {
		const char *n = dt181_frameworks[i];

		if (snprintf(suffix, sizeof(suffix), "Contents/Frameworks/%s.framework/Versions/A/%s", n, n) >= (int)sizeof(suffix) ||
		    join_path(path, sizeof(path), app_dir, suffix) ||
		    md5_update_file(&md5, path))
			goto exit;
	}
	if (join_path(path, sizeof(path), app_dir,
		      "Contents/Resources/PxMoveFilter.bundle/Contents/MacOS/PxMoveFilter") ||
	    md5_update_file(&md5, path))
		goto exit;
	for (i = 0; i < DT181_PLUGIN_NUM; i++) {
		const char *n = dt181_plugins[i];

		if (snprintf(suffix, sizeof(suffix),
			     "Contents/Frameworks/PDLayerPixy.framework/Versions/A/Resources/PixyPlugins/%s.pixy/Contents/MacOS/%s",
			     n, n) >= (int)sizeof(suffix) ||
		    join_path(path, sizeof(path), app_dir, suffix) ||
		    md5_update_file(&md5, path))
			goto exit;
	}
	md5_final(&md5, digest);
	memcpy(validation, digest, 16);

	if (join_path(path, sizeof(path), app_dir, "Contents/Resources/tag.dat") ||
	    load_file(path, &tag, &tag_size))
		goto exit;
	if (tag_size != DT181_TAG_SIZE) {
		fprintf(stderr, "tag.dat size mismatch: %zu (expected %d)\n", tag_size, DT181_TAG_SIZE);
		goto exit;
	}
	memcpy(validation + 16, tag, DT181_TAG_SIZE);

	/* すべての検証が済んでから束を作る */
	bundle = (uint8_t *)malloc(DT181_BUNDLE_SIZE);
	if (!bundle) {
		fprintf(stderr, "No enough memory.\n");
		goto exit;
	}
	if (dt181_pack(fpga, fpga_len, bootstrap, sizeof(bootstrap),
		       validation, sizeof(validation), &dt181_expect_default,
		       bundle, DT181_BUNDLE_SIZE, &bundle_len))
		goto exit;

	*out = bundle;
	*out_len = bundle_len;
	bundle = NULL;
	ret = 0;

exit:
	free(pd);
	free(fpga);
	free(tag);
	free(bundle);
	return ret;
}
