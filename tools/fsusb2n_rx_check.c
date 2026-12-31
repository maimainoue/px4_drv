// SPDX-License-Identifier: GPL-2.0-only
/*
 * 慶安 KTV-FSUSB2N / KTV-FSPCIE (USB 0511:0029、EM2874) の実機試験ツール (libusb 直結、段階 2)。
 *
 * driver/common の共通層 (em2874、fsusb2n_rx) を libusb の制御転送へつなぎ、選局から TS の受信までの周期を
 * 繰り返して、ロックまでの時間、同期喪失、transport error indicator、continuity counter、受信の間隔を数える。
 * 内蔵カードは、ATR の取得と、T=1 の IFS、B-CAS の初期化条件設定 (90 30 00 00 00) の往復を行う。
 * 選局できるのは UHF 13〜62ch (fsusb2n_tuner.h)。--channels で周期ごとに切り替える。
 *
 * カーネルのドライバー (px4_usb) がこの機器へ結び付いていないことと、他のプロセスが機器を開いていないことが前提。
 * 他のプロセスは止めない。インターフェースの確保は、受信しない周期 (--seconds 0) でも行い、結び付いていれば失敗して戻る
 * (制御転送だけでも、カーネルのドライバーが管理するブリッジの状態を初期化して停止するため)。
 *
 * build: cc -O2 -Wall -Wextra -I driver/common/bridge -I driver/common/fsusb2n tools/fsusb2n_rx_check.c \
 *            driver/common/fsusb2n/fsusb2n_rx.c driver/common/fsusb2n/fsusb2n_tuner.c driver/common/bridge/em2874.c driver/common/bridge/em2874_card.c \
 *            $(pkg-config --cflags --libs libusb-1.0) -o fsusb2n_rx_check
 * usage: fsusb2n_rx_check [--cycles N] [--seconds S] [--save PREFIX] [--apdu N] [--apdu-interval MS] [--no-card] [--channels LIST] [--overwrite]
 *   --cycles N         選局から停止までの周期の数 (既定 1)
 *   --seconds S        各周期の受信の秒数 (既定 5。0 で受信しない)
 *   --save PREFIX      各周期の TS を PREFIX_NN.ts へ保存する (tools/ts_check.py で再検査できる)
 *   --overwrite        --save の既存のファイルを上書きする (既定では、既存のファイルがあれば、その周期を失敗にする)
 *   --apdu N           各周期で、ATR の後に B-CAS の初期化条件設定を N 回往復する (受信の前。単独の試験)
 *   --apdu-interval MS APDU の間隔 (既定 0)

 *   --channels LIST    周期ごとに選局する UHF のチャンネル (例 27、または 13,27,62)。周期の数より短い列は繰り返す (既定 27)
 *   --no-card          カードのリセットを行わない (観測した順序の外。受信だけが成立するかの確認用)
 * 終了コード: 0 = すべての周期で、失敗、TS の乱れが 0。1 = 試験の周期で、失敗か乱れが検出された (取り消しが完了しない場合を含む)。
 *   2 = 引数が不正、機器を開けない、またはインターフェースの確保など USB の準備に失敗した。
 */
/* 保存先の位置 (ftello) を 32 ビット環境でも 64 ビットで扱う */
#define _FILE_OFFSET_BITS 64
#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <getopt.h>
#include <libusb.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "../driver/common/ts/ts_sync.h"
#include "em2874.h"
#include "fsusb2n_rx.h"
#include "fsusb2n_tuner.h"

#define VID 0x0511
#define PID 0x0029
#define TS_EP 0x84
#define TS_IFACE 0
#define TS_ALT_START 1
#define TS_ALT_STOP 0
/* 同時に出す転送の本数と 1 本の長さ。実測で決め直す (D7) 前の、暫定の値 */
#define TS_URBS 8
#define TS_URB_SIZE (512 * 64)
#define LOCK_TIMEOUT_MS 5000
/* 最後の受信から終了までの空白が、これ以上なら、受信が途中で止まったとして失敗にする (通常の転送の間隔の最大は 109 ms 以下) */
#define RX_STALL_MS 1000.0
/* 停止の取り消しの完了を待つ上限。届かなければ、機器が転送を返さないものとして報告する */
#define RX_CANCEL_WAIT_MS 5000
/* receive() が、取り消しの完了しない転送を残して戻った。転送の通知は、その周期の ts_stat と保存先を参照するため、解放しない。 */
static bool rx_leaked;
#define PKT 188

static double now_msf(void)
{
	struct timespec t;

	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec * 1000.0 + t.tv_nsec / 1e6;
}

/* ---- em2874 の操作表 ---- */

struct ctx {
	libusb_device_handle *h;
	bool claimed;
	unsigned long controls, control_fails;
};

static int op_control(void *priv, u8 rt, u8 rq, u16 value, u16 index, void *buf, u16 len,
		      u32 timeout_ms)
{
	struct ctx *c = priv;
	int r;

	c->controls++;
	r = libusb_control_transfer(c->h, rt, rq, value, index, buf, len, timeout_ms);
	if (r < 0) {
		c->control_fails++;
		switch (r) {
		case LIBUSB_ERROR_NO_DEVICE:
			return -ENODEV;
		case LIBUSB_ERROR_TIMEOUT:
			return -ETIMEDOUT;
		case LIBUSB_ERROR_PIPE:
			return -EPIPE;
		default:
			return -EIO;
		}
	}
	return r;
}

static u64 op_now_ms(void *priv)
{
	(void)priv;
	return (u64)now_msf();
}

static void op_msleep(void *priv, u32 ms)
{
	(void)priv;
	usleep((useconds_t)ms * 1000);
}

static void op_log(void *priv, int level, const char *fmt, ...)
{
	va_list ap;

	(void)priv;
	if (level > EM2874_LOG_INFO)
		return;
	va_start(ap, fmt);
	vfprintf(stderr, fmt, ap);
	va_end(ap);
}

static const struct em2874_ops ops = {
	.control = op_control,
	.now_ms = op_now_ms,
	.msleep = op_msleep,
	.log = op_log,
};

/* ---- TS の検査 ---- */

struct ts_stat {
	unsigned long packets;
	/* 長時間の試験 (--seconds は最大 24 時間) で、32 ビットの unsigned long は約 36 分で周回する */
	uint64_t bytes;
	unsigned long sync_loss;
	/* 同期の前に捨てたバイト数。長時間の試験でも周回しないよう、bytes と同じ 64 ビットで数える */
	uint64_t sync_skipped;
	unsigned long tei, cc_err, bad_af, transfers;
	double start_ms, end_ms, first_ms, last_ms, max_gap_ms, tail_gap_ms;
	bool save_failed;
	/* 受信の開始直後に、機器の FIFO に残った前のチャンネルの TS として捨てる残りのバイト数 (FSUSB2N_TS_START_DISCARD_BYTES) */
	size_t discard_remaining;
	/* 未同期の間は、次の同期バイトを確かめるため、最大 2 パケット - 1 バイトを持ち越す */
	u8 leftover[2 * PKT];
	size_t leftover_len;
	bool synced;
	int last_cc[0x2000];
	/* 同じ CC の重複を、内容の一致と 1 回だけの許可で判定するための、PID ごとの直前のパケットと重複の履歴 */
	u8 last_pkt[0x2000][PKT];
	bool last_dup[0x2000];
	/* 直前のパケットにペイロードがあったか。重複は、直前にもペイロードがある場合だけ許す (tools/ts_check.py と同じ) */
	bool last_payload[0x2000];
	FILE *save;
};

static void ts_packet(struct ts_stat *s, const u8 *p)
{
	unsigned int pid = ((p[1] & 0x1f) << 8) | p[2];
	bool payload = (p[3] & 0x10) != 0;
	bool adapt = (p[3] & 0x20) != 0;
	int cc = p[3] & 0x0f;

	s->packets++;
	if (p[1] & 0x80) {
		/* TEI の立ったパケットの PID は信用できないため、連続性の検査へ使わない */
		s->tei++;
		return;
	}
	/* adaptation_field_control が 0 (予約) のパケットは破棄対象 (H.222.0)。CC の履歴は変えず、形式の誤りとして数える */
	if (!adapt && !payload) {
		s->bad_af++;
		return;
	}
	/* adaptation field の長さがパケット内へ収まることを確かめてから読む (tools/ts_check.py の bad_af と同じ条件)。NULL PID も検査する */
	if (adapt && ((!payload && p[4] != 183) || (payload && p[4] > 182))) {
		s->bad_af++;
		return;
	}
	/* PCR (0x10)、OPCR (0x08)、splice_countdown (0x04) のフラグが立つのに、フラグの 1 バイトと、立ったフィールド (6、6、1 バイト) が入らない長さは、形式の誤り。CC の履歴を更新しない */
	if (adapt && p[4] >= 1 && p[4] < 1 + ((p[5] & 0x10) ? 6 : 0) + ((p[5] & 0x08) ? 6 : 0) + ((p[5] & 0x04) ? 1 : 0)) {
		s->bad_af++;
		return;
	}
	/*
	 * splice_countdown の後に続く transport_private_data (長さ 1 バイトと、その長さの領域) と adaptation_field_extension
	 * (長さ 1 バイトと、その長さの領域) が、adaptation field の中へ収まらないものは、形式の誤り。CC の履歴を更新しない
	 */
	if (adapt && p[4] >= 1 && (p[5] & 0x03)) {
		unsigned int pos = 6 + ((p[5] & 0x10) ? 6 : 0) + ((p[5] & 0x08) ? 6 : 0) + ((p[5] & 0x04) ? 1 : 0);
		const unsigned int end = 5 + p[4];
		bool bad = false;

		if (p[5] & 0x02) {
			if (pos >= end || pos + 1 + p[pos] > end)
				bad = true;
			else
				pos += 1 + p[pos];
		}
		if (!bad && (p[5] & 0x01)) {
			if (pos >= end || pos + 1 + p[pos] > end) {
				bad = true;
			} else if (p[pos] < 1) {
				/* 拡張の長さが 0 のものは、拡張のフラグ (1 バイト) を持たない */
				bad = true;
			} else {
				/* 拡張のフラグ (1 バイト) の後に、LTW (2 バイト)、piecewise rate (3 バイト)、seamless splice (5 バイト) が続く */
				const u8 ef = p[pos + 1];
				const unsigned int need = 1 + ((ef & 0x80) ? 2 : 0) + ((ef & 0x40) ? 3 : 0) + ((ef & 0x20) ? 5 : 0);

				if (p[pos] < need)
					bad = true;
				/* af_descriptor_not_present_flag (bit 4) が 0 のときは、af_descriptor() が 1 件以上続く (最短は、タグと長さの 2 バイト) */
				else if (!(ef & 0x10) && p[pos] < need + 2)
					bad = true;
			}
		}
		if (bad) {
			s->bad_af++;
			return;
		}
	}
	/* 正常な NULL パケットは、CC の検査から除く */
	if (pid == 0x1fff)
		return;
	u8 cmp[PKT];

	memcpy(cmp, p, PKT);
	/* 重複の比較は、PCR (adaptation field のフラグ 0x10 が立つとき 6 バイト) を除く (tools/ts_check.py の comparable と同じ) */
	if (adapt && p[4] >= 7 && p[4] <= 183 && (p[5] & 0x10))
		memset(cmp + 6, 0, 6);
	if (adapt && p[4] >= 1 && (p[5] & 0x80)) { /* discontinuity_indicator */
		/*
		 * 不連続のパケット自身は直前と比べず、その CC と内容を、次のパケットの基準にする (ペイロードの有無によらない)。
		 * 内容を更新しないと、同じ PID と CC の次のパケットが、不連続より前のパケットと比べられる。
		 * 同じ CC と内容の不連続パケットが続くときも、重複は 1 回だけ許す (3 つ目からは誤り)。
		 */
		const bool same = payload && s->last_cc[pid] == cc && s->last_payload[pid] && !memcmp(cmp, s->last_pkt[pid], PKT);

		if (same && s->last_dup[pid])
			s->cc_err++;
		/* 同じ内容が続く間は、重複済みの状態を保つ。戻すと、4 つ目が再び許される。 */
		s->last_dup[pid] = same;
		s->last_cc[pid] = cc;
		s->last_payload[pid] = payload;
		if (payload)
			memcpy(s->last_pkt[pid], cmp, PKT);
		return;
	}
	if (!payload) {
		/* ペイロードのないパケットは、CC が増えない (直前と同じ値) */
		if (s->last_cc[pid] >= 0 && cc != s->last_cc[pid])
			s->cc_err++;
		s->last_cc[pid] = cc;
		s->last_dup[pid] = false;
		s->last_payload[pid] = false;
		return;
	}
	if (s->last_cc[pid] >= 0 && cc != ((s->last_cc[pid] + 1) & 15)) {
		/* 同じ CC は、内容が一致するパケットの重複を、1 回だけ許す (H.222.0)。内容が違う、または 2 回続く場合は誤り */
		bool same_pkt = cc == s->last_cc[pid] && s->last_payload[pid] && !memcmp(cmp, s->last_pkt[pid], PKT);

		if (!same_pkt || s->last_dup[pid])
			s->cc_err++;
		/* 同じ内容が続く間は、重複済みの状態を保つ (3 つ目以降は、それぞれ誤り) */
		s->last_dup[pid] = same_pkt;
	} else {
		s->last_dup[pid] = false;
	}
	s->last_cc[pid] = cc;
	s->last_payload[pid] = true;
	memcpy(s->last_pkt[pid], cmp, PKT);
}

/* 188 バイトの境界を保ち、同期を失ったら 0x47 を探し直す。前回の端数は、次の入力の前へ連結する。 */
static void ts_feed(struct ts_stat *s, const u8 *data, size_t len)
{
	u8 buf[TS_URB_SIZE + 2 * PKT];
	size_t n = 0, pos = 0;

	memcpy(buf, s->leftover, s->leftover_len);
	n = s->leftover_len;
	memcpy(buf + n, data, len);
	n += len;
	s->leftover_len = 0;
	while (n - pos >= PKT) {
		if (!px4_ts_has_plain_sync(buf[pos])) {
			if (s->synced) {
				s->sync_loss++;
				s->synced = false;
			}
			s->sync_skipped++;
			pos++;
			continue;
		}
		/*
		 * 同期の前は、188 バイト間隔の 3 つ目の 0x47 まで確かめてから確定する (tools/ts_check.py と同じ)。ペイロードの偶然の
		 * 0x47 が 1 つ続くだけで、正常な入力を同期喪失と誤判定しないため。確認に足りない端数は、次の入力へ持ち越す。
		 */
		if (!s->synced) {
			if (n - pos < 2 * PKT + 1)
				break;
			if (!px4_ts_has_plain_sync(buf[pos + PKT]) || !px4_ts_has_plain_sync(buf[pos + 2 * PKT])) {
				s->sync_skipped++;
				pos++;
				continue;
			}
		}
		s->synced = true;
		ts_packet(s, buf + pos);
		pos += PKT;
	}
	s->leftover_len = n - pos;
	memcpy(s->leftover, buf + pos, s->leftover_len);
}

struct urb_ctx {
	struct ts_stat *s;
	struct libusb_transfer *xfer;
	bool *stop;
	int *errors;
};

static void LIBUSB_CALL on_ts(struct libusb_transfer *x)
{
	struct urb_ctx *u = x->user_data;
	double now = now_msf();

	if (x->status == LIBUSB_TRANSFER_COMPLETED || x->status == LIBUSB_TRANSFER_TIMED_OUT) {
		/* 受信時間の後に処理したデータは、パケット数、統計、成功の判定へ入れない */
		if (u->s->end_ms && now > u->s->end_ms) {
			u->xfer = NULL;
			return;
		}
		if (x->actual_length > 0) {
			struct ts_stat *s = u->s;
			unsigned char *data = x->buffer;
			size_t length = (size_t)x->actual_length;

			if (!s->first_ms) {
				s->first_ms = now;
				/* 受信の開始から最初のデータまでの空白も、受信停止の判定に含める */
				if (now - s->start_ms > s->max_gap_ms)
					s->max_gap_ms = now - s->start_ms;
			} else if (now - s->last_ms > s->max_gap_ms) {
				s->max_gap_ms = now - s->last_ms;
			}
			s->last_ms = now;
			s->transfers++;
			s->bytes += (uint64_t)x->actual_length;
			/* 解析と保存の前に、前のチャンネルの FIFO の TS を捨てる (ドライバーと同じ。周期をまたいで旧チャンネルの TS を混ぜない) */
			if (s->discard_remaining) {
				const size_t discard = s->discard_remaining < length ? s->discard_remaining : length;

				s->discard_remaining -= discard;
				data += discard;
				length -= discard;
			}
			if (length) {
				ts_feed(s, data, length);
				if (s->save && fwrite(data, 1, length, s->save) != length)
					s->save_failed = true;
			}
		}
		if (*u->stop) {
			u->xfer = NULL;
		} else if (libusb_submit_transfer(x) < 0) {
			(*u->errors)++;
			u->xfer = NULL;
		}
		return;
	}
	if (x->status != LIBUSB_TRANSFER_CANCELLED)
		(*u->errors)++;
	u->xfer = NULL;
}

/* 指定の秒数だけ受信する。戻り値は、転送の提出または完了のエラーの数 */
static int receive(libusb_context *lc, libusb_device_handle *h, struct ts_stat *s, double seconds)
{
	/*
	 * 取り消しの完了が届かないまま戻ると、完了の通知が解放済みの領域を参照する。転送の状態は、関数が戻った後も残るよう
	 * static に置く (この試験は、受信を単一のスレッドで逐次に行う)。
	 */
	static struct urb_ctx u[TS_URBS];
	static struct libusb_transfer *all[TS_URBS];
	static unsigned char *bufs[TS_URBS];
	static bool stop;
	static int errors;
	int i;
	double end = now_msf() + seconds * 1000.0, drain_end;
	bool leaked = false;

	rx_leaked = false;
	stop = false;
	errors = 0;
	s->start_ms = now_msf();
	s->end_ms = end;
	s->discard_remaining = FSUSB2N_TS_START_DISCARD_BYTES;
	for (i = 0; i < TS_URBS; i++) {
		bufs[i] = malloc(TS_URB_SIZE);
		u[i].s = s;
		u[i].stop = &stop;
		u[i].errors = &errors;
		u[i].xfer = all[i] = bufs[i] ? libusb_alloc_transfer(0) : NULL;
		/* 割り当てに失敗したスロットは未提出として数える (提出済みの転送は、後の取り消しと完了待ちで解放する) */
		if (!u[i].xfer) {
			errors++;
			continue;
		}
		libusb_fill_bulk_transfer(u[i].xfer, h, TS_EP, bufs[i], TS_URB_SIZE, on_ts, &u[i], 1000);
		if (libusb_submit_transfer(u[i].xfer) < 0) {
			errors++;
			libusb_free_transfer(u[i].xfer);
			u[i].xfer = all[i] = NULL;
		}
	}
	for (;;) {
		bool active = false;
		int r;
		double left = end - now_msf();
		struct timeval tv = { 0, 100000 };

		/* 有効な転送がなくなったら、残りの時間を待たない (転送の失敗は errors に数えてある) */
		for (i = 0; i < TS_URBS; i++)
			if (u[i].xfer)
				active = true;
		if (left <= 0 || !active)
			break;
		/* 待ちは、残りの受信時間を超えない */
		if (left < 100.0)
			tv.tv_usec = (suseconds_t)(left * 1000.0);
		r = libusb_handle_events_timeout(lc, &tv);
		/* 割り込みは再試行する。それ以外の失敗は記録し、受信を打ち切って、転送の後処理へ進む */
		if (r < 0 && r != LIBUSB_ERROR_INTERRUPTED) {
			fprintf(stderr, "libusb_handle_events failed: %s\n", libusb_error_name(r));
			errors++;
			break;
		}
	}
	/* 最後の受信から終了までの空白。途中で止まった受信を、max_gap と成功の判定へ反映する。期限後のスレッドの再開は含めない。 */
	if (s->first_ms) {
		const double now = now_msf();
		const double tail_end = now < end ? now : end;

		s->tail_gap_ms = tail_end - s->last_ms;
		if (s->tail_gap_ms > s->max_gap_ms)
			s->max_gap_ms = s->tail_gap_ms;
	}
	stop = true;
	for (i = 0; i < TS_URBS; i++)
		if (u[i].xfer)
			libusb_cancel_transfer(u[i].xfer);
	/* 取り消しの完了を待つ。完了するまで、バッファを解放しない。待ちには上限を設け、届かなければエラーとして報告する */
	drain_end = now_msf() + RX_CANCEL_WAIT_MS;
	for (;;) {
		struct timeval tv = { 0, 100000 };
		bool any = false;
		int r;

		for (i = 0; i < TS_URBS; i++)
			if (u[i].xfer)
				any = true;
		if (!any)
			break;
		if (now_msf() > drain_end) {
			fprintf(stderr, "transfer cancellation did not complete within %d ms\n", RX_CANCEL_WAIT_MS);
			errors++;
			leaked = true;
			/*
			 * 以降の標準出力 (周期とサマリー) は、パイプが満杯で読み手が止まっていても待たない。この状態で待つと、
			 * 取り消しが終わらない異常の終了を止める。非ブロックにできないときは、出力を諦めて終える。
			 */
			{
				int fl = fcntl(STDOUT_FILENO, F_GETFL);

				if (fl < 0 || fcntl(STDOUT_FILENO, F_SETFL, fl | O_NONBLOCK) < 0)
					_exit(1);
			}
			break;
		}
		/* イベントの待ちは、期限の残りを超えない (最後の通知が期限を過ぎて届く周期を、期限内として扱わない) */
		{
			const double left = drain_end - now_msf();

			if (left < 100.0)
				tv.tv_usec = (suseconds_t)(left > 1.0 ? left * 1000.0 : 1000.0);
		}
		r = libusb_handle_events_timeout(lc, &tv);
		if (r < 0 && r != LIBUSB_ERROR_INTERRUPTED) {
			fprintf(stderr, "libusb_handle_events failed during cancellation: %s\n", libusb_error_name(r));
			errors++;
		}
	}
	/* 全転送が完了しても、期限の後に届いたものは、取り消しの遅れとして周期を失敗にする (領域は完了済みで、解放できる) */
	if (!leaked && now_msf() > drain_end) {
		fprintf(stderr, "transfer cancellation completed after %d ms\n", RX_CANCEL_WAIT_MS);
		errors++;
	}
	rx_leaked = leaked;
	for (i = 0; i < TS_URBS; i++) {
		/* 完了していない転送の領域は、通知が届く可能性があるため、解放しない (試験を終えれば OS が回収する) */
		if (leaked && u[i].xfer)
			continue;
		if (all[i])
			libusb_free_transfer(all[i]);
		free(bufs[i]);
	}
	return errors;
}

/* ---- T=1 (試験用の最小限。IFS と I ブロックの往復だけ) ---- */

static u8 lrc(const u8 *p, size_t n)
{
	u8 x = 0;

	while (n--)
		x ^= *p++;
	return x;
}

static int exchange(struct em2874 *dev, const u8 *tx, u8 txlen, u8 *rx, u8 *rxlen)
{
	int ret = em2874_card_write(dev, tx, txlen);

	if (ret)
		return ret;
	return em2874_card_read(dev, rx, rxlen);
}

/* IFS 要求 (S ブロック) の往復 */
static int t1_ifs(struct em2874 *dev)
{
	/* 通知する IFSD は、ブリッジが 1 ブロックで受けられる INF の長さ (ブロックの上限からヘッダー 3 バイトと LRC 1 バイトを除く) に合わせる */
	const u8 ifsd = EM2874_CARD_BLOCK_MAX - 4;
	u8 req[5] = { 0x00, 0xc1, 0x01, ifsd, 0 };
	u8 rx[EM2874_CARD_BLOCK_MAX], n = sizeof(rx);
	int ret;

	req[4] = lrc(req, 4);
	ret = exchange(dev, req, sizeof(req), rx, &n);
	if (ret)
		return ret;
	/* NAD (rx[0]) は 0x00 (host/core/smart_card.cpp と同じ)。LRC が一致しても、別の NAD の応答は成功にしない */
	if (n != 5 || rx[0] != 0x00 || rx[1] != 0xe1 || rx[2] != 0x01 || rx[3] != ifsd || lrc(rx, n - 1) != rx[n - 1])
		return -EBADMSG;
	return 0;
}

/* B-CAS の初期化条件設定。応答の INF の末尾が SW 90 00 であること。seq は I ブロックの送信順序番号 */
static int bcas_init_cond(struct em2874 *dev, unsigned int seq, unsigned int *resp_len)
{
	u8 req[10] = { 0x00, 0, 0x05, 0x90, 0x30, 0x00, 0x00, 0x00, 0 };
	u8 rx[EM2874_CARD_BLOCK_MAX], n = sizeof(rx);
	int ret;

	req[1] = (u8)((seq & 1) << 6);
	req[8] = lrc(req, 8);
	ret = exchange(dev, req, 9, rx, &n);
	if (ret)
		return ret;
	if (n < 6 || rx[0] != 0x00 || lrc(rx, n - 1) != rx[n - 1] || (size_t)rx[2] + 4 != n)
		return -EBADMSG;
	/*
	 * I ブロック (PCB の bit7 が 0) で、後続のブロックがない (M ビット、0x20 が 0) 応答だけを成功にする。連結応答は受け取らないため、
	 * 最初のブロックだけで成功を返さない。応答の送信順序番号は、実機で確認していないため検査しない。
	 */
	if ((rx[1] & 0x80) || (rx[1] & 0x20))
		return -EPROTO;
	if (rx[n - 3] != 0x90 || rx[n - 2] != 0x00)
		return -EIO;
	/*
	 * 応答の送信順序番号 N(S) (PCB の bit6) は、リセットの後の最初の I ブロックが 0 で、受理するたびに反転する (要求の seq と同じ数え方)。
	 * 受理済みの応答が繰り返されても、成功にしない (host/core/smart_card.cpp の受信連番の照合と同じ)。
	 */
	if (((rx[1] >> 6) & 1) != (seq & 1))
		return -EPROTO;
	/*
	 * 初期化条件設定の応答データは、SW を含めて 57 バイト以上で、データの先頭から 4 バイト目の 2 バイト (戻りコード) が
	 * 0x2100 (macos/src/tools/b25/b_cas_card.c と同じ)。カードが設定を拒否した応答を、90 00 だけで成功にしない。
	 */
	if (n < 3 + 57 + 1 || rx[3 + 4] != 0x21 || rx[3 + 5] != 0x00)
		return -EBADMSG;
	*resp_len = n;
	return 0;
}

/* ---- 周期 ---- */

#define MAX_CHANNELS 64

struct opts {
	int channels[MAX_CHANNELS];
	int n_channels;
	int cycles;
	double seconds;
	const char *save;
	int apdu;
	int apdu_interval_ms;
	bool no_card;
	/* 既定では、既存の保存ファイルを上書きしない */
	bool overwrite;
};

struct cycle_result {
	int channel;
	bool ok;
	double lock_ms;
	u8 lock_state;
	/* 取り消しの完了が届かない転送が残った。次の周期へ進まない (旧転送の通知が、新しい周期の状態を壊す)。 */
	bool fatal;
};

static int run_cycle(struct em2874 *dev, struct ctx *c, libusb_context *lc, const struct opts *o,
		     int index, struct cycle_result *res)
{
	struct ts_stat *s = calloc(1, sizeof(*s));
	double t0 = now_msf();
	int ret, rx_errors = 0, apdu_fail = 0, apdu_tried = 0;
	bool alt0_failed = false;
	char path[256];
	bool ts_started = false, tune_attempted = false;

	memset(res, 0, sizeof(*res));
	res->channel = o->channels[index % o->n_channels];
	if (!s)
		return -ENOMEM;
	memset(s->last_cc, -1, sizeof(s->last_cc));
	ret = em2874_init_bridge(dev);
	if (ret) {
		fprintf(stderr, "cycle %d: init_bridge failed (%d)\n", index, ret);
		goto out;
	}
	if (!o->no_card) {
		u8 atr[EM2874_CARD_BLOCK_MAX], n = sizeof(atr);
		double t = now_msf();

		ret = em2874_card_reset(dev);
		if (ret) {
			fprintf(stderr, "cycle %d: card_reset failed (%d)\n", index, ret);
			goto out;
		}
		em2874_card_read(dev, atr, &n);
		printf("cycle %d: ATR %u bytes in %.1f ms:", index, n, now_msf() - t);
		for (unsigned int i = 0; i < n; i++)
			printf(" %02x", atr[i]);
		printf("\n");
		ret = t1_ifs(dev);
		if (ret) {
			fprintf(stderr, "cycle %d: IFS failed (%d)\n", index, ret);
			goto out;
		}
		if (o->apdu) {
			double sum = 0, mx = 0, mn = 1e9;
			unsigned int resp = 0, seq = 0, apdu_ok = 0;

			double last_done = 0;

			for (int i = 0; i < o->apdu; i++) {
				double a, d;

				/* 間隔は、前の APDU (復旧を含む) が終わった時刻から、各送信の直前に守る。初回の前と最後の後は待たない */
				if (i > 0 && o->apdu_interval_ms) {
					double remain = last_done + o->apdu_interval_ms - now_msf();

					if (remain > 0)
						usleep((useconds_t)(remain * 1000));
				}
				a = now_msf();

				apdu_tried++;
				ret = bcas_init_cond(dev, seq, &resp);
				d = now_msf() - a;
				if (ret) {
					apdu_fail++;
					fprintf(stderr, "cycle %d: APDU %d failed (%d)\n", index, i, ret);
					/* T=1 の再送は共通の smart_card.cpp の担当。ここでは、失敗を数えて、リセットからやり直す */
					/* リセットと IFS の後の I ブロックは、送信順序番号が 0 から始まる */
					seq = 0;
					ret = em2874_card_reset(dev);
					if (ret) {
						fprintf(stderr, "cycle %d: card reset after APDU failure failed (%d), stopping APDUs\n", index, ret);
						break;
					}
					ret = t1_ifs(dev);
					if (ret) {
						fprintf(stderr, "cycle %d: IFS after card reset failed (%d), stopping APDUs\n", index, ret);
						break;
					}
					last_done = now_msf();
					continue;
				}
				seq++;
				apdu_ok++;
				sum += d;
				if (d > mx)
					mx = d;
				if (d < mn)
					mn = d;
				last_done = now_msf();
			}
			printf("cycle %d: APDU requested=%d attempted=%d fail=%d resp_len=%u min=%.1f avg=%.1f max=%.1f ms\n", index,
			       o->apdu, apdu_tried, apdu_fail, resp, apdu_ok ? mn : 0,
			       apdu_ok ? sum / apdu_ok : 0, mx);
		}
	}
	ret = fsusb2n_rx_identify(dev);
	if (ret) {
		fprintf(stderr, "cycle %d: identify failed (%d)\n", index, ret);
		goto out;
	}
	/* チューナーを識別できた後に、選局を試みた場合だけ、終了で standby を送る (識別に失敗した個体へは書かない) */
	tune_attempted = true;
	ret = fsusb2n_rx_tune(dev, (unsigned int)res->channel);
	if (ret) {
		fprintf(stderr, "cycle %d: tune failed (%d)\n", index, ret);
		goto out;
	}
	{
		double t = now_msf();

		ret = fsusb2n_rx_wait_lock(dev, LOCK_TIMEOUT_MS, &res->lock_state);
		res->lock_ms = now_msf() - t;
		if (ret) {
			fprintf(stderr, "cycle %d: wait_lock failed (%d), state=%u\n", index, ret, res->lock_state);
			goto out;
		}
	}
	if (o->seconds > 0) {
		if (o->save) {
			/* 切り詰められたパスのファイルを、意図しない名前で作らない */
			if (snprintf(path, sizeof(path), "%s_%02d.ts", o->save, index) >= (int)sizeof(path)) {
				fprintf(stderr, "cycle %d: save path is too long\n", index);
				ret = -ENAMETOOLONG;
				goto out;
			}
			/* 既定は新規作成だけ (x)。同じ接頭辞の前回の保存を、受信が始まる前に消さない */
			s->save = fopen(path, o->overwrite ? "wb" : "wbx");
			if (!s->save) {
				fprintf(stderr, "cycle %d: cannot open %s for saving\n", index, path);
				ret = -EIO;
				goto out;
			}
		}
		/* 観測した順序: 選局の後に 0x5f を書き、直後に SET_INTERFACE の alt 1 */
		ret = em2874_ts_enable(dev, true);
		if (ret)
			goto out;
		ts_started = true;
		const int r = libusb_set_interface_alt_setting(c->h, TS_IFACE, TS_ALT_START);

		if (r < 0) {
			/* 切断は、利用不可として記録して -ENODEV を返す (停止の後の周期サマリーが -EIO にならない) */
			if (r == LIBUSB_ERROR_NO_DEVICE) {
				em2874_set_available(dev, false);
				ret = -ENODEV;
			} else {
				ret = -EIO;
			}
			goto out;
		}
		rx_errors = receive(lc, c->h, s, o->seconds);
	}
out:
	/* 停止は、受信の成否にかかわらず、観測した順序で行う */
	/* 取り消しが済んでいない転送が残るときは、同じ libusb コンテキストで同期転送を始めると、完了通知が届かず戻れなくなる */
	if ((ts_started || dev->bridge_ready) && !rx_leaked) {
		/* 観測した順序 (設計文書 D5): 0x5f を 00、ブリッジの終了列の後に SET_INTERFACE の alt 0 */
		int r1 = em2874_ts_enable(dev, false);
		int r3 = tune_attempted ? fsusb2n_rx_standby(dev) : 0;
		int r4 = em2874_shutdown(dev);
		int r2 = c->claimed ? libusb_set_interface_alt_setting(c->h, TS_IFACE, TS_ALT_STOP) : 0;

		/* 切断を示す結果は、次の周期へ進まないよう、利用不可として記録する */
		if (r2 == LIBUSB_ERROR_NO_DEVICE)
			em2874_set_available(dev, false);
		/* alt 0 へ戻せたことを確認できないまま次の周期を始めると、停止済みの状態から測定できない */
		if (r2)
			alt0_failed = true;

		if (r1 || r2 || r3 || r4)
			fprintf(stderr, "cycle %d: stop errors ts_disable=%d alt0=%d standby=%d shutdown=%d\n",
				index, r1, r2, r3, r4);
		if (!ret)
			ret = r1 ? r1 : r2 ? (r2 == LIBUSB_ERROR_NO_DEVICE ? -ENODEV : -EIO) : r3 ? r3 : r4;
	}
	res->fatal = rx_leaked || alt0_failed;
	if (rx_leaked) {
		/* 未完了の転送が、この周期の統計と保存先を参照する。閉じても解放してもいけないため、残して、継続不能として戻る */
		fprintf(stderr, "cycle %d: stopping the run (pending transfers still reference this cycle)\n", index);
		if (!ret)
			ret = -EIO;
		res->ok = false;
		return ret;
	}
	if (s->save) {
		/* 取り消しで切れた最後の端数を、ファイルから除く (ts_check.py が、端数を同期喪失として数えるため) */
		if (fflush(s->save))
			s->save_failed = true;
		/* 位置の取得と切り詰め、閉じる処理のどれかが失敗した保存は、完全とは言えない (部分パケットが残り得る) */
		{
			const off_t pos = ftello(s->save);

			if (pos < (off_t)s->leftover_len || ftruncate(fileno(s->save), pos - (off_t)s->leftover_len) < 0) {
				fprintf(stderr, "cycle %d: finalizing the saved TS failed\n", index);
				s->save_failed = true;
			}
		}
		if (fclose(s->save))
			s->save_failed = true;
	}
	printf("cycle %d: ch=%d ret=%d lock=%.0f ms (state %u) packets=%lu bytes=%" PRIu64 " transfers=%lu sync_loss=%lu "
	       "skipped=%" PRIu64 " tei=%lu cc=%lu bad_af=%lu save_failed=%d max_gap=%.1f ms urb_errors=%d total=%.0f ms\n",
	       index, res->channel, ret, res->lock_ms, res->lock_state, s->packets, s->bytes, s->transfers, s->sync_loss,
	       s->sync_skipped, s->tei, s->cc_err, s->bad_af, s->save_failed, s->max_gap_ms, rx_errors, now_msf() - t0);
	/* 受信した場合は、パケットがあり、乱れが 0 のときだけ成功 (途中で回復した受信停止も、max_gap が RX_STALL_MS 以上なら失敗) */
	res->ok = !ret && !apdu_fail && !rx_errors && !s->sync_loss && !s->tei && !s->cc_err && !s->bad_af && !s->save_failed &&
		  /* 開始の FIFO の破棄で生じる先頭の部分パケットは最大 187 バイト。それ以上を同期の前に捨てた受信は失敗 */
		  s->sync_skipped < PKT &&
		  (o->seconds <= 0 || (s->packets > 0 && s->max_gap_ms < RX_STALL_MS)) &&
		  /* 保存した TS を tools/ts_check.py が同期させるには、3 パケット (同期バイトが 188 バイト間隔で 3 つ) が要る */
		  (!o->save || o->seconds <= 0 || s->packets >= 3);
	free(s);
	return ret;
}

/* 数値引数は、全体が数値で範囲内のときだけ受け付ける (atoi() は "abc" を 0 にし、試験を空で成功させる) */
static int parse_int(const char *arg, long min, long max, int *out)
{
	char *end;
	long v;

	errno = 0;
	v = strtol(arg, &end, 10);
	if (errno || end == arg || *end || v < min || v > max) {
		fprintf(stderr, "invalid numeric argument: %s\n", arg);
		return -1;
	}
	*out = (int)v;
	return 0;
}

static int parse_double(const char *arg, double min, double max, double *out)
{
	char *end;
	double v;

	errno = 0;
	v = strtod(arg, &end);
	if (errno || end == arg || *end || !(v >= min && v <= max)) {
		fprintf(stderr, "invalid numeric argument: %s\n", arg);
		return -1;
	}
	*out = v;
	return 0;
}

int main(int argc, char **argv)
{
	static const struct option longopts[] = {
		{ "cycles", 1, 0, 'c' }, { "seconds", 1, 0, 's' }, { "save", 1, 0, 'S' },
		{ "apdu", 1, 0, 'a' }, { "apdu-interval", 1, 0, 'i' }, { "no-card", 0, 0, 'n' }, { "channels", 1, 0, 'C' }, { "overwrite", 0, 0, 'o' }, { 0, 0, 0, 0 },
	};
	struct opts o = { { FSUSB2N_CHANNEL_UHF27 }, 1, 1, 5.0, NULL, 0, 0, false, false };
	struct ctx c = { 0 };
	libusb_context *lc = NULL;
	struct em2874 dev;
	int opt, failed = 0, i, ran = 0;

	while ((opt = getopt_long(argc, argv, "", longopts, NULL)) != -1) {
		switch (opt) {
		case 'c': if (parse_int(optarg, 1, 1000000, &o.cycles)) return 2; break;
		case 's': if (parse_double(optarg, 0, 86400, &o.seconds)) return 2; break;
		case 'S': o.save = optarg; break;
		case 'a': if (parse_int(optarg, 0, 1000000, &o.apdu)) return 2; break;
		case 'i': if (parse_int(optarg, 0, 60000, &o.apdu_interval_ms)) return 2; break;
		case 'n': o.no_card = true; break;
		case 'o': o.overwrite = true; break;
		case 'C': {
			char *rest = optarg;

			o.n_channels = 0;
			while (*rest && o.n_channels < MAX_CHANNELS) {
				char *end;
				long v = strtol(rest, &end, 10);

				if (end == rest || v < FSUSB2N_CHANNEL_UHF_MIN || v > FSUSB2N_CHANNEL_UHF_MAX) {
					fprintf(stderr, "invalid channel list\n");
					return 2;
				}
				o.channels[o.n_channels++] = (int)v;
				/* 番号の後は、文字列の末尾か、次の番号が続くカンマだけ (27+28 や 27, を受け付けない) */
				if (*end == ',' && end[1] != '\0')
					rest = end + 1;
				else if (*end == '\0')
					rest = end;
				else {
					fprintf(stderr, "invalid channel list\n");
					return 2;
				}
			}
			if (!o.n_channels || *rest) {
				fprintf(stderr, "invalid channel list\n");
				return 2;
			}
			break;
		}
		default: return 2;
		}
	}
	/* 位置引数は受け付けない (--seconds 0 --no-card 62 は、62 を無視して既定の 27ch を試験してしまう) */
	if (optind != argc) {
		fprintf(stderr, "unexpected argument: %s (use --channels to select channels)\n", argv[optind]);
		return 2;
	}
	/* --no-card はカード処理を省くため、APDU を 1 回も送らずに成功してしまう組み合わせを拒否する */
	if (o.no_card && o.apdu > 0) {
		fprintf(stderr, "--no-card cannot be combined with a positive --apdu\n");
		return 2;
	}
	/*
	 * 保存先がファイルサイズの上限 (RLIMIT_FSIZE) に達すると、既定では SIGXFSZ でプロセスが終了し、転送の取り消しと機器の停止へ
	 * 進めない。無視して、書き込みのエラーを save_failed の経路で処理する。
	 */
	if (o.save)
		signal(SIGXFSZ, SIG_IGN);
	/* --seconds 0 は受信しないため、保存のファイルを作らずに成功してしまう組み合わせを拒否する */
	if (o.seconds <= 0 && o.save) {
		fprintf(stderr, "--save requires a positive --seconds\n");
		return 2;
	}
	if (libusb_init(&lc) < 0)
		return 2;
	c.h = libusb_open_device_with_vid_pid(lc, VID, PID);
	if (!c.h) {
		fprintf(stderr, "device %04x:%04x not found or not accessible\n", VID, PID);
		return 2;
	}
	/* px4_usb がこの機器へ結び付いていると、制御転送だけでもカーネルのドライバーの状態を壊す。受信しない周期でも、確保で排他を確かめる */
	if (libusb_claim_interface(c.h, TS_IFACE) < 0) {
		fprintf(stderr, "claim_interface failed\n");
		return 2;
	}
	c.claimed = true;
	em2874_init(&dev, &ops, &c, 0);
	for (i = 0; i < o.cycles; i++) {
		struct cycle_result r;

		ran++;
		if (run_cycle(&dev, &c, lc, &o, i, &r) || !r.ok)
			failed++;
		if (r.fatal)
			break;
		/* 切断の後は、続けない */
		if (!dev.available)
			break;
	}
	printf("summary: cycles=%d failed=%d controls=%lu control_fails=%lu\n", ran, failed, c.controls,
	       c.control_fails);
	/*
	 * 未完了の転送が残るときは、解放処理 (SET_INTERFACE を送る libusb_release_interface を含む) へ進まない。
	 * 完了通知が届かないまま同じコンテキストで同期転送を始めると、戻れなくなる。プロセスの終了に任せる。
	 */
	if (rx_leaked) {
		/* _exit() は stdio のバッファを書き出さない。標準出力がリダイレクトされていても、サマリーを残す */
		/* 標準出力は、取り消しの未完了を検出した時点で非ブロックにしてある (満杯のパイプでは出力を落とす) */
		fflush(stdout);
		_exit(1);
	}
	if (o.seconds > 0)
		libusb_release_interface(c.h, TS_IFACE);
	libusb_close(c.h);
	libusb_exit(lc);
	return failed ? 1 : 0;
}
