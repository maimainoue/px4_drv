/* SPDX-License-Identifier: MIT
 * DT295 のフック (0xEA6FC、8 バイト) に置くジャンプ。
 * px4_drv の program_hook {9f 8c 00 0e 10 00 97 0c} と一致するはず、
 * という照合のために組み立てる。
 */
	.text
	.global stub
stub:
	ldi:32	#0xe1000, r12
	jmp	@r12
