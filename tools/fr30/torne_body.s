/* SPDX-License-Identifier: MIT
 * torne (CECH-ZD1、MB86H47A) boot0 の hook (0xE9E08) に置く
 * 機材内プログラム本体。配置は 0xE1000、本体は郵便受け
 * (0xE1180) の手前までの 0x180 バイト未満。
 *
 * 契約は XZ と同じ郵便受け方式 (引数と結果は 0xE1180、
 * 起動はアドレス 0xE11FC への wValue 下位 0x7D の書き込み)。
 * boot0 の版が違うための差は次の 3 点だけ:
 *   - フックは OUT ハンドラのアドレス変換の直前 0xE9E08
 *     (全ての OUT 転送が通る)。起動でない転送は、置き換えた
 *     本来の命令 (アドレスの読みと範囲検査の即値) を再現して 0xE9E10 へ戻る
 *   - 起動のときは作業領域のマーカバイト (+0x40) を消して
 *     から操作を実行する (bRequest=7 等の別の OUT 転送が
 *     古いマーカで誤発しないため)
 *   - 処理後はハンドラの完了列 0xEA062 へ飛ぶ
 * 郵便受けと操作の意味は xz_body.s と同じ。 */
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
	ldi:8	#0x40, r13
	ldi:8	#0, r0
	stb	r0, @(r13, r10)		/* マーカを消す */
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
	/* 置き換えた本来の命令 (アドレスの読みと範囲検査の
	 * 即値) を再現して、継続位置 0xE9E10 へ戻る */
	ldi:8	#0x44, r13
	ld	@(r13, r10), r4
	ldi:20	#0x80000, r0
	ldi:32	#0xe9e10, r12
	jmp	@r12
finish:
	ldi:32	#0xea062, r12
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
	nop
