/* SPDX-License-Identifier: MIT
 * GV-MVP/XZ 系 (MB86H58A) boot0 の hook (0xE9F48) に置く機材内
 * プログラム本体。配置は 0xE1000、本体は郵便受け (0xE1180) の
 * 手前までの 0x180 バイト未満。
 *
 * 契約は px4_drv の機材内プログラム (tools/fr30/xz_e3.s) が
 * 実証した作法に倣う:
 *   - 書き込みは 1 回 4 バイトまでなので、引数は本体の領域内の
 *     郵便受け (0xE1180) へ 4 バイトずつ置き、起動はアドレス
 *     0xE11FC への wValue 下位 0x7D の書き込みで行う
 *     (作業領域 r10 = 0xC4600 の +0x40 が wValue 下位、
 *     +0x44 がアドレス)。起動書き込みのデータは使わない
 *   - 条件に合わない転送は元の分岐へ素通しする
 *     (wValue 下位 == 1 なら 0xE9F50、それ以外は 0xE9F6C)
 *   - 処理後は 0xE9FB6 へ飛ぶ (EP0 の応答を返して抜ける共通の
 *     出口。r8–r11 がそこで復元される)。判定までの素通し側は
 *     r0/r1/r12/r13 だけを使う。処理側は r2–r13 を使ってよい。
 *     r14/r15 は変えない
 *
 * 郵便受け (すべて 32 ビット、big-endian):
 *   +0x00 操作、+0x04 引数0、+0x08 引数1、+0x0C 引数2、
 *   +0x10 リング先頭、+0x14 リング終わり (の次)
 *   +0x20 結果 (ホストが起動前に 0xFFFFFFFF を入れ、本体が
 *   書き換える。変わらなければ本体を通っていない)
 *   +0x24 応答1、+0x28 応答2、+0x40〜 読み出した語 (最大 12 語)
 * 操作:
 *   0x13 読み出し: 引数0 アドレス、引数1 語数 (1〜12)。
 *        結果 0、語は +0x40 から
 *   0x14 書き込み: 引数0 アドレス、引数1 値。
 *        結果 0、応答1 に読み戻した値
 *   0x11 ポンプ: 引数0 個数、引数1 待ちの上限、引数2 読み出し
 *        位置 (CPU アドレス)。リングから EP1 (bulk IN 0x81) へ
 *        512 バイトのパケットで送る。結果 0 = 完了、
 *        1 = 待ちの上限。応答1 に送った数、応答2 に次の位置
 *
 * EP1 の送信 (DT295 / FZ と同じ実証済みの手順):
 *   - 状態 0xFDBD0C の bit2 が立っている間だけ、FIFO
 *     (0xFDBD84) へ 128 語書いてコマンドを送れる
 *   - コマンド: バイトレーン 0xFD814C へ 8 を書いて 0xFDBD0C へ
 *     4 を書き、0xFD814C へ 0xF を戻す
 *   - コマンド直後は状態を 16 回読んでから次の判定をする
 */
	.text
	.global body
body:
	/* --- 起動条件の判定 (素通し側: r0/r1/r12/r13 のみ) --- */
	ldi:8	#0x40, r13
	ldub	@(r13, r10), r0
	ldi:8	#0x7d, r1
	cmp	r1, r0
	bne	orig
	ldi:8	#0x44, r13
	ld	@(r13, r10), r0
	ldi:20	#0xe11fc, r1
	cmp	r1, r0
	bne	orig
	ldi:20	#0xe1180, r12
	ld	@r12, r0		/* 操作番号 */
	ldi:8	#0x13, r1
	cmp	r1, r0
	beq	op_read
	ldi:8	#0x14, r1
	cmp	r1, r0
	beq	op_write
	ldi:8	#0x11, r1
	cmp	r1, r0
	bne	orig
	ldi:32	#op_pump, r12		/* 遠いので絶対ジャンプ */
	jmp	@r12
orig:
	ldi:8	#0x40, r13
	ldub	@(r13, r10), r0
	cmp	#1, r0
	bne	to_copy
	ldi:32	#0xe9f50, r12
	jmp	@r12
to_copy:
	ldi:32	#0xe9f6c, r12
	jmp	@r12
finish:
	ldi:32	#0xe9fb6, r12
	jmp	@r12

/* 操作 0x13: 読み出し */
op_read:
	ldi:20	#0xe1184, r12
	ld	@r12, r2		/* アドレス */
	ldi:20	#0xe1188, r12
	ld	@r12, r3		/* 語数 */
	ldi:20	#0xe11c0, r4		/* 応答の置き場 (+0x40) */
read_loop:
	cmp	#0, r3
	beq	read_done
	ld	@r2, r0
	st	r0, @r4
	add	#4, r2
	add	#4, r4
	add2	#-1, r3
	bra	read_loop
read_done:
	ldi:20	#0xe11a0, r12
	ldi:8	#0, r0
	st	r0, @r12
	ldi:32	#finish, r12
	jmp	@r12

/* 操作 0x14: 書き込み */
op_write:
	ldi:20	#0xe1184, r12
	ld	@r12, r2		/* アドレス */
	ldi:20	#0xe1188, r12
	ld	@r12, r3		/* 値 */
	st	r3, @r2
	ld	@r2, r5			/* 読み戻し */
	ldi:20	#0xe11a4, r12
	st	r5, @r12		/* 応答1 */
	ldi:20	#0xe11a0, r12
	ldi:8	#0, r0
	st	r0, @r12
	ldi:32	#finish, r12
	jmp	@r12

/* 操作 0x11: ポンプ */
op_pump:
	ldi:20	#0xe1184, r12
	ld	@r12, r3		/* 個数 */
	ldi:20	#0xe118c, r12
	ld	@r12, r2		/* 読み出し位置 */
	ldi:20	#0xe1190, r12
	ld	@r12, r8		/* リング先頭 */
	ldi:20	#0xe1194, r12
	ld	@r12, r9		/* リング終わり */
	ldi:32	#0xfdbd84, r4		/* EP1 の FIFO */
	ldi:32	#0xfdbd0c, r5		/* EP1 の状態とコマンド */
	ldi:32	#0xfd814c, r7		/* バイトレーン */
	ldi:8	#4, r10			/* 状態の bit2 のマスク */
	ldi:8	#0, r11			/* 送ったパケット数 */
	ldi:8	#0, r13			/* 結果 */
packet:
	cmp	#0, r3
	beq	pump_done
	ldi:20	#0xe1188, r12
	ld	@r12, r6		/* 待ちの上限 */
wait_ready:
	ld	@r5, r1
	mov	r1, r0
	and	r10, r0
	bne	ready
	add2	#-1, r6
	bne	wait_ready
	ldi:8	#1, r13
	bra	pump_done
ready:
	ldi:8	#0x80, r1		/* 128 語 */
copy:
	ld	@r2, r0
	st	r0, @r4
	add	#4, r2
	add2	#-1, r1
	bne	copy
	cmp	r9, r2			/* リングの終わりで折り返す */
	bne	no_wrap
	mov	r8, r2
no_wrap:
	ldi:8	#8, r0			/* コマンド */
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
	bra	packet
pump_done:
	ldi:20	#0xe11a4, r12
	st	r11, @r12		/* 応答1: 送った数 */
	ldi:20	#0xe11a8, r12
	st	r2, @r12		/* 応答2: 次の読み出し位置 */
	ldi:20	#0xe11a0, r12
	st	r13, @r12		/* 結果 */
	ldi:32	#finish, r12
	jmp	@r12
