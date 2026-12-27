// fzfw.h
//
// I-O DATA GV-MVP/FZ 系のファームウェア 2 本 (idle / trc) を、公式
// サポートソフトのドライバパッケージから検証して取り出す。
// 検証値は docs/20261224_fz_design.md の D2 と、プロトコルメモ
// (PROTOCOL.md の §12) で実機確認した値を使う。

#pragma once

#include <stdint.h>
#include <stddef.h>

#define FZFW_IDLE_SIZE	232000
#define FZFW_TRC_SIZE	834944
#define FZFW_MAGIC	"MB8AC018"
#define FZFW_MAGIC_SIZE	8

/* 1 本分の検証。大きさが expect_size と一致し、先頭が
 * FZFW_MAGIC であるときだけ 0 を返す。 */
int fzfw_validate(const uint8_t *buf, size_t len, size_t expect_size);

/* ドライバパッケージのディレクトリから idle / trc を探して検証し、
 * 読み込んだ内容を返す。探す場所はディレクトリ直下と、パッケージ内の
 * Driver、Driver/x64、Driver/x86 の各サブディレクトリ。
 * 成功時は *idle / *trc (呼び出し側が free する) と長さを返す。
 * すべての検証が終わるまで出力は作らない。 */
int fzfw_extract(const char *pkg_dir, uint8_t **idle, size_t *idle_len,
		 uint8_t **trc, size_t *trc_len);
