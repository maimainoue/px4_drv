/* SPDX-License-Identifier: MIT
 * torne (CECH-ZD1) のフック (0xE9E08、8 バイト) に置くジャンプ。
 * recmb86 の torneStub {9b ec 10 00 97 0c e3 0e} と一致するはず、
 * という照合のために組み立てる。末尾の 2 バイト (e3 0e) は、
 * フックの直後の boot0 の語で、原状とパッチの両方にそのまま残る分。
 */
	.text
	.global stub
stub:
	ldi:20	#0xe1000, r12
	jmp	@r12
	.byte	0xe3, 0x0e
