// SPDX-License-Identifier: GPL-2.0-only
// MB86 共通層の XZ 系コアを C++ から使えること (extern "C" とリンク) を確かめる。
// ホスト層 (C++) が共通の C 層を呼ぶため。制御転送が失敗する ops で、失敗がそのまま返ることも確かめる。
#include "mb86_core.h"
#include "mb86_card.h"
#include "xz_target.h"
#include "xz_mailbox.h"
#include "xz_board.h"
#include "xz_frontend.h"
#include "fz_board.h"

static int control(void *, u8, u16, u16, void *, u16, unsigned int)
{
	return -1;
}

static void sleep_stub(void *, unsigned int)
{
}

static u64 now_stub(void *)
{
	return 0;
}

static void log_callback(void *, int, const char *, ...)
{
}

int main()
{
	mb86_ops ops{};
	ops.control = control;
	ops.msleep = sleep_stub;
	ops.now_ms = now_stub;
	ops.log = log_callback;
	/* 郵便受け方式は組の間のロックを使わない (ホストの XzDevice と同じ) */
	ops.lock = nullptr;
	ops.unlock = nullptr;
	mb86_bridge bridge{};
	mb86_bridge_init(&bridge, &ops, nullptr);
	/* 起動直後の照合は、制御転送の失敗をそのまま返し、何も書かない */
	if (mb86_check_fresh(&bridge, &mb86_xz_target) != -1)
		return 1;
	if (bridge.program_installed)
		return 2;
	u32 value = 0;
	if (mb86_read32(&bridge, 0x80000, &value) != -1)
		return 3;
	bool present = false;
	if (mb86_card_detect(&bridge, &mb86_xz_target, &present) != -1)
		return 4;
	bool locked = false;
	if (mb86_xz_fe_locked(&bridge, &locked) != -1)
		return 5;
	/* 機材内プログラムを導入していない間は、郵便受けの操作は機材へ触れずに断る */
	u32 sent = 0, next = 0;
	if (mb86_xz_pump(&bridge, 16, 5000000u, MB86_XZ_RING_CPU, &sent, &next) != -EINVAL)
		return 6;
	if (sent || next)
		return 7;
	/* 導入していないときの復元は何も書かずに成功する (空の保存領域を書き戻さない) */
	if (mb86_prog_remove(&bridge) != 0)
		return 8;
	return 0;
}
