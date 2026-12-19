// dt181fw.h
//
// PIX-DT181-PU0 のファームウェア束 (P181A1 形式) を、公式アプリ
// StationTV LE.app から組み立てる。抽出元の対応表と検証値は
// docs/20261218_dt181_design.md の D2 と、参照実装 (recpixy の
// appassets / bundle) で実機確認した値を使う。

#pragma once

#include <stdint.h>
#include <stddef.h>

#define DT181_FPGA_SIZE		699673
#define DT181_BOOTSTRAP_SIZE	16
#define DT181_VALIDATION_SIZE	64
#define DT181_BUNDLE_SIZE	(8 + 12 + DT181_FPGA_SIZE + DT181_BOOTSTRAP_SIZE + DT181_VALIDATION_SIZE)

/* セクションごとの期待値。dt181_pack() は大きさと SHA-256 がこれと
 * 一致するセクションだけを受け付ける。試験では合成した期待値を渡せる。 */
struct dt181_expect {
	size_t fpga_size;
	size_t bootstrap_size;
	size_t validation_size;
	char fpga_sha256[65];
	char bootstrap_sha256[65];
	char validation_sha256[65];
};

/* 対応するアプリ (StationTV LE 2.3.3.1) の manifest 値 */
extern const struct dt181_expect dt181_expect_default;

/* Base64 をデコードする。空白や不正な文字、途中の '=' は失敗にする。
 * out が NULL の場合はデコード後の長さだけを *out_len へ返す。 */
int dt181_base64_decode(const char *in, size_t in_len, uint8_t *out, size_t out_cap, size_t *out_len);

/* 32 ビットリトルエンディアンの Mach-O の LC_SEGMENT をたどり、
 * 仮想アドレス address から size バイトを out へ読み出す。
 * 範囲外や形式不正は失敗にする。 */
int dt181_macho_read(const uint8_t *bin, size_t bin_size, uint32_t address, uint32_t size, uint8_t *out);

/* 3 セクションを検証して P181A1 形式 (マジック、3 つの LE32 長、本体) へ
 * 並べる。検証に失敗した場合は out へ何も書かない。 */
int dt181_pack(const uint8_t *fpga, size_t fpga_len,
	       const uint8_t *bootstrap, size_t bootstrap_len,
	       const uint8_t *validation, size_t validation_len,
	       const struct dt181_expect *expect,
	       uint8_t *out, size_t out_cap, size_t *out_len);

/* StationTV LE.app のディレクトリから束を組み立てる。
 * 成功時は *out (呼び出し側が free する) と *out_len へ束を返す。
 * すべての検証が終わるまで出力は作らない。 */
int dt181_build_bundle(const char *app_dir, uint8_t **out, size_t *out_len);
