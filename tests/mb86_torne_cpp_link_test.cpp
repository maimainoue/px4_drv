// SPDX-License-Identifier: GPL-2.0-only
// MB86 共通層の torne コアを C++ から使えること (extern "C" とリンク) を確かめる。
// ホスト層 (C++) が共通の C 層を呼ぶため。制御転送が失敗する ops で、失敗がそのまま返ることも確かめる。
#include "mb86_core.h"
#include "mb86_card.h"
#include "torne_target.h"
#include "torne_board.h"
#include "torne_frontend.h"
#include "torne_mailbox.h"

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
	ops.lock = nullptr;
	ops.unlock = nullptr;
	mb86_bridge bridge{};
	mb86_bridge_init(&bridge, &ops, nullptr);
	/* 起動直後の照合は、制御転送の失敗をそのまま返し、何も書かない */
	if (mb86_check_fresh(&bridge, &mb86_torne_target) != -1)
		return 1;
	if (bridge.program_installed)
		return 2;
	u32 value = 0;
	if (mb86_read32(&bridge, 0x80000, &value) != -1)
		return 3;
	/* 検出は mb86_card (torne は記述子側で極性が反転)、リセットと電源切断は torne 専用列 */
	bool present = false;
	if (mb86_card_detect(&bridge, &mb86_torne_target, &present) != -1)
		return 4;
	if (mb86_torne_card_reset(&bridge) != -1)
		return 5;
	if (mb86_torne_card_power_down(&bridge) != -1)
		return 6;
	/* DiB フロントエンドの状態読みも、失敗がそのまま返る */
	mb86_torne_fe fe{};
	bool locked = false;
	int cnr_x100 = 0;
	if (mb86_torne_fe_status(&bridge, &fe, &locked, &cnr_x100, nullptr) != -1)
		return 7;
	/* 郵便受けの PUMP は、機材内プログラムが未導入の間は -EINVAL で断る (郵便受けの前提条件) */
	u32 sent = 0, next = 0;
	if (mb86_torne_pump(&bridge, 16, 0x200000, MB86_TORNE_RING_CPU, &sent, &next) != -EINVAL)
		return 8;
	if (mb86_torne_cap_wptr(&bridge, &value) != -1)
		return 9;
	return 0;
}
