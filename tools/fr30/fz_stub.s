/* SPDX-License-Identifier: MIT
 * フック窓 (0xE9A74、44 バイト) へ置くジャンプスタブ。
 * BODY は組み立て時に --defsym BODY=<配置アドレス> で与える。
 * 残りのバイトはホスト側で NOP (0x9fa0) 埋めする。
 */
	.text
	.global stub
stub:
	ldi:20	#BODY, r12
	jmp	@r12
