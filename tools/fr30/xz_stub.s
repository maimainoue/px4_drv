/* SPDX-License-Identifier: MIT
 * GV-MVP/XZ 系のフック (0xE9F48、8 バイト) に置くジャンプ。
 * recmb86 の xzStub と px4_drv の program_hook
 * {9b ec 10 00 97 0c e3 0e} と一致するはず、という照合のために
 * 組み立てる。末尾の 2 バイト (e3 0e) は、フックの直後の boot0 の
 * 語で、原状とパッチの両方にそのまま残る分。
 */
	.text
	.global stub
stub:
	ldi:20	#0xe1000, r12
	jmp	@r12
	.byte	0xe3, 0x0e
