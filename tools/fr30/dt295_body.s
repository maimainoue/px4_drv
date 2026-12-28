/* SPDX-License-Identifier: MIT
 * PIX-DT295 / PIX-DT195 (MB86M01 系) boot0 の hook (0xEA6FC) に置く
 * 機材内プログラム本体。配置は 0xE1000、512 バイト以内。
 *
 * 契約は px4_drv の機材内プログラム (tools/fr30/dt295_pump.s) で
 * 実証済みの作法に倣う:
 *   - 入口の条件: 制御ブロック (r11 相対) の wValue 下位バイト
 *     (+0x46) が 0x7D、wLength (+0x48) が 64、アドレス (+0) が
 *     staging 0xC4620、先頭語が 'DNT1' のときだけ処理する
 *   - 条件に合わない転送は元の処理へ素通しする (マスク付き書き込み
 *     は 0xEA704、それ以外は 0xEA75A へ復帰)
 *   - 処理後は状態段 0xEA8C8 へ飛ぶ (r8–r11 がそこで復元される)
 *   - 判定までの素通し側は r0/r1/r12/r13 だけを使う。処理側は
 *     r2–r13 を使ってよい。r14/r15 は変えない
 *
 * パケット (staging 0xC4620、64 バイト、big-endian):
 *   +0 'DNT1'、+4 連番、+8 操作番号 (応答では状態)、+12 引数、
 *   +20 ABI 版、+24 結果データ。
 *   操作 1 = PING (状態 0、+12 に 1、+20 に 1)
 *   操作 3 = MEMTEST (リング先頭へ 0xDEADBEEF を書いて読み戻し、
 *            読み値を +24 へ、一致すれば状態 0、しなければ 6)
 *   操作 4 = PUMP (+12 パケット数、+16 待ちの上限、+20 読み出し位置。
 *            リング (0x8138EC00 から 0x30000 バイト) から EP1
 *            (bulk IN 0x81) へ 512 バイト単位で送る。
 *            状態 0 = 完了、1 = 待ちの上限、3 = 引数不正。
 *            応答 +12 に送った数、+16 に次の読み出し位置)
 *   未知の操作は状態 5
 *
 * EP1 の送信 (px4_drv の実証済みの手順):
 *   - 状態 0xFDBD0C の bit2 が立っている間だけ、FIFO (0xFDBD84) へ
 *     128 語書いてコマンドを送れる
 *   - コマンド: バイトレーン 0xFD814C へ 8 を書いて 0xFDBD0C へ 4 を
 *     書き、0xFD814C へ 0xF を戻す
 *   - コマンド直後は状態の更新が遅れて見えることがあるので、
 *     状態を 16 回読んでから次の判定をする
 *   - 取り込みブロック (0x19xxxxx) と 0xF10118 へは書かない
 */
	.text
	.global body
body:
	/* --- 入口の条件 (素通し側: r0/r1/r12/r13 のみ) --- */
	ldi:8	#0x46, r13
	ldub	@(r13, r11), r0
	ldi:8	#0x7d, r1
	cmp	r1, r0
	bne	orig
	ldi:8	#0x48, r13
	lduh	@(r13, r11), r0
	ldi:8	#0x40, r1
	cmp	r1, r0
	bne	orig
	ld	@r11, r0
	ldi:20	#0xc4620, r1
	cmp	r1, r0
	bne	orig
	ldi:32	#0xc4620, r12
	ld	@r12, r0
	ldi:32	#0x444e5431, r1		/* 'DNT1' */
	cmp	r1, r0
	bne	orig

	/* --- 操作の振り分け (staging +8 の操作番号) --- */
	ldi:8	#0x8, r13
	ld	@(r13, r12), r0
	ldi:8	#0x1, r1
	cmp	r1, r0
	beq	op_ping
	ldi:8	#0x3, r1
	cmp	r1, r0
	bne	not_memtest
	ldi:32	#op_memtest, r12
	jmp	@r12
not_memtest:
	ldi:8	#0x4, r1
	cmp	r1, r0
	bne	not_pump
	ldi:32	#op_pump, r12
	jmp	@r12
not_pump:
	ldi:8	#0x5, r0
	ldi:8	#0x8, r13
	st	r0, @(r13, r12)
	bra	finish

op_ping:
	ldi:8	#0x1, r0
	ldi:8	#0xc, r13
	st	r0, @(r13, r12)		/* +12 = 1 */
	ldi:8	#0x1, r0
	ldi:8	#0x14, r13
	st	r0, @(r13, r12)		/* +20 = ABI 1 */
	ldi:8	#0x0, r0
	bra	store_status

	/* --- 素通し (元の処理へ) --- */
orig:
	ldi:8	#0x46, r13
	ldub	@(r13, r11), r0
	cmp	#1, r0
	beq	to_mask
	ldi:32	#0xea75a, r12
	jmp	@r12
to_mask:
	ldi:32	#0xea704, r12
	jmp	@r12

finish:
	ldi:32	#0xea8c8, r12
	jmp	@r12

	/* 状態 (r0) を +8 へ書いて finish へ */
store_status:
	ldi:32	#0xc4620, r12
	ldi:8	#0x8, r13
	st	r0, @(r13, r12)
	ldi:32	#finish, r12
	jmp	@r12

op_memtest:
	ldi:32	#0x8138ec00, r12
	ldi:32	#0xdeadbeef, r0
	st	r0, @r12
	ld	@r12, r0
	ldi:32	#0xc4620, r12
	ldi:8	#0x18, r13
	st	r0, @(r13, r12)		/* +24 = 読み戻した値 */
	ldi:32	#0xdeadbeef, r1
	cmp	r1, r0
	beq	mt_ok
	ldi:8	#0x6, r0
	bra	store_status
mt_ok:
	ldi:8	#0x0, r0
	bra	store_status

op_pump:
	/* r3 = 残り、r2 = 読み出し位置、r11 = 送った数、r13 = 結果 */
	ldi:32	#0xc4620, r12
	ldi:8	#0xc, r13
	ld	@(r13, r12), r3		/* +12 = パケット数 */
	ldi:8	#0x14, r13
	ld	@(r13, r12), r2		/* +20 = 読み出し位置 */
	cmp	#0, r3
	bne	pump_setup
	ldi:8	#0x3, r0		/* 引数不正 */
	bra	store_status
pump_setup:
	ldi:32	#0xfdbd84, r4		/* EP1 の FIFO */
	ldi:32	#0xfdbd0c, r5		/* EP1 の状態とコマンド */
	ldi:32	#0xfd814c, r7		/* バイトレーン */
	ldi:32	#0x8138ec00, r8		/* リングの先頭 */
	ldi:32	#0x813bec00, r9		/* リングの終わり */
	ldi:8	#4, r10			/* 状態の bit2 */
	ldi:8	#0, r11			/* 送った数 */
	ldi:8	#0, r13			/* 結果 */
packet:
	cmp	#0, r3
	beq	pump_done
	ldi:32	#0xc4620, r12
	ldi:8	#0x10, r13
	ld	@(r13, r12), r6		/* +16 = 待ちの上限 */
	ldi:8	#0, r13			/* 結果を戻す (成功側) */
wait_ready:
	ld	@r5, r1
	mov	r1, r0
	and	r10, r0
	bne	ready
	add2	#-1, r6
	bne	wait_ready
	ldi:8	#1, r13			/* 待ちの上限 */
	bra	pump_done
ready:
	ldi:8	#0x80, r1		/* 128 語 = 512 バイト */
copy:
	ld	@r2, r0
	st	r0, @r4
	add	#4, r2
	add2	#-1, r1
	bne	copy
	cmp	r9, r2
	bne	no_wrap
	mov	r8, r2
no_wrap:
	ldi:8	#8, r0
	st	r0, @r7
	ldi:8	#4, r0
	st	r0, @r5
	ldi:8	#0xf, r0
	st	r0, @r7
	ldi:8	#16, r1			/* 状態の更新を待つ */
settle:
	ld	@r5, r0
	add2	#-1, r1
	bne	settle
	add	#1, r11
	add2	#-1, r3
	ldi:32	#packet, r12
	jmp	@r12
pump_done:
	mov	r13, r0			/* 結果を退避 (r13 はこの後オフセットに使う) */
	ldi:32	#0xc4620, r12
	ldi:8	#0xc, r13
	st	r11, @(r13, r12)	/* +12 = 送った数 */
	ldi:8	#0x10, r13
	st	r2, @(r13, r12)		/* +16 = 次の読み出し位置 */
	ldi:32	#store_status, r12
	jmp	@r12
	.balign	4
