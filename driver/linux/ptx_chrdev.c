// SPDX-License-Identifier: GPL-2.0-only
/*
 * Character device operator for PTX devices (ptx_chrdev.c)
 *
 * Copyright (c) 2018-2021 nns779
 */

#include "print_format.h"
#include "ptx_chrdev.h"
#include "isdb2056_device.h"
#include "isdbc_channel.h"
#include "tsmf.h"

#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/delay.h>
#include <linux/sched.h>
#include <linux/uaccess.h>
#include <linux/fs.h>
#include <linux/version.h>
#include <linux/vmalloc.h>
#include <linux/mm.h>
#include <linux/spinlock.h>
#include <linux/jiffies.h>

/* USB の受信処理からも使う状態だけを保護し、選局の I/O と待機はロックの外で行う */
struct ptx_tsmf_stream {
	spinlock_t lock;
	struct tsmf_filter filter;
	/* TSMF で選んだ TS は毎秒数 KB のこともあり、しきい値までためると読み出しが秒単位で遅れるため、最後に読み出し側を起こしてから一定の時間がたったら途中まででも渡す */
	unsigned long wake_jiffies;
	/* 時間で起こしたときは、read() が要求された量を待たずに、それまでに読めた分を返す */
	atomic_t flush;
	/*
	 * 受信中の再選局の後、新しい搬送波の最初の出力を書き込む直前に、リングバッファの書き込みの累積量を
	 * 旧データの境界として記録する (lock で保護する)。
	 */
	bool mark_boundary;
};

/* WinUSB 版の BonDriver が低レートの TS を途中まででも渡す間隔と同じ */
#define PTX_CHRDEV_TSMF_FLUSH_INTERVAL_MS	200

static LIST_HEAD(ctx_list);
static DEFINE_MUTEX(ctx_list_lock);

static bool ptx_chrdev_search_context(unsigned int major,
				      struct ptx_chrdev_context **chrdev_ctx);
static bool ptx_chrdev_context_search_group(struct ptx_chrdev_context *chrdev_ctx,
					    unsigned int minor,
					    struct ptx_chrdev_group **chrdev_group);
static void ptx_chrdev_group_release(struct kref *kref);
static void ptx_chrdev_context_release(struct kref *kref);

static int ptx_chrdev_open(struct inode *inode, struct file *file)
{
	int ret = 0;
	unsigned int major, minor;
	struct ptx_chrdev_context *ctx;
	struct ptx_chrdev_group *group;
	struct ptx_chrdev *chrdev = NULL;
	struct kref *owner_kref = NULL;
	void (*owner_kref_release)(struct kref *) = NULL;

	major = imajor(inode);
	minor = iminor(inode);

	mutex_lock(&ctx_list_lock);

	if (!ptx_chrdev_search_context(major, &ctx)) {
		mutex_unlock(&ctx_list_lock);
		ret = -ENOENT;
		goto fail;
	}

	kref_get(&ctx->kref);
	mutex_lock(&ctx->lock);
	mutex_unlock(&ctx_list_lock);

	if (!ptx_chrdev_context_search_group(ctx, minor, &group)) {
		mutex_unlock(&ctx->lock);
		ret = -ENOENT;
		goto fail_ctx;
	}

	owner_kref = group->owner_kref;
	owner_kref_release = group->owner_kref_release;

	if (owner_kref)
		kref_get(owner_kref);

	kref_get(&group->kref);
	mutex_lock(&group->lock);
	mutex_unlock(&ctx->lock);

	if (!atomic_read(&group->available)) {
		mutex_unlock(&group->lock);
		ret = -ENOENT;
		goto fail_group;
	}

	chrdev = &group->chrdev[minor - group->minor_base];

	ret = (atomic_cmpxchg(&chrdev->open, 0, 1)) ? -EALREADY : 0;
	if (ret) {
		mutex_unlock(&group->lock);
		goto fail_group;
	}

	mutex_lock(&chrdev->lock);
	mutex_unlock(&group->lock);

	chrdev->current_system = PTX_UNSPECIFIED_SYSTEM;

	if (chrdev->ops && chrdev->ops->open)
		ret = chrdev->ops->open(chrdev);

	if (!ret)
		file->private_data = chrdev;

	mutex_unlock(&chrdev->lock);

	if (ret)
		goto fail_chrdev;

	return 0;

fail_chrdev:
	atomic_dec_return(&chrdev->open);

fail_group:
	kref_put(&group->kref, ptx_chrdev_group_release);

	if (owner_kref)
		kref_put(owner_kref, owner_kref_release);

fail_ctx:
	kref_put(&ctx->kref, ptx_chrdev_context_release);

fail:
	return ret;
}

static ssize_t ptx_chrdev_read(struct file *file,
			       char __user *buf, size_t count, loff_t *ppos)
{
	int ret = 0;
	struct ptx_chrdev *chrdev = file->private_data;
	struct ptx_chrdev_group *group = chrdev->parent;
	u8 __user *p = buf;
	size_t remain = count;
	size_t snapshot;

	if (unlikely(!atomic_read_acquire(&group->available)))
		return -EIO;

	ringbuffer_ready_read(chrdev->ringbuf);

	while (likely(remain)) {
		size_t len;

		if (wait_event_interruptible(chrdev->ringbuf_wait,
					     likely(ringbuffer_is_readable(chrdev->ringbuf)) ||
					     unlikely(!ringbuffer_is_running(chrdev->ringbuf)) ||
					     unlikely(atomic_read(&chrdev->stream_error)) ||
					     unlikely(!atomic_read(&group->available)))) {
			if (unlikely(remain == count))
				ret = -EINTR;

			break;
		}

		/* デバイス側が記録した失敗は、溜まった分を先に返し、読み切った後の read() で返す。
		 * 判定と戻り値には同じ値を使う (再選局での解除と競合しても、EOF の 0 を返さない) */
		{
			const int stream_error = atomic_read(&chrdev->stream_error);

			if (unlikely(stream_error) && !ringbuffer_is_readable(chrdev->ringbuf)) {
				if (remain == count)
					ret = stream_error;
				break;
			}
		}

		/*
		 * 再選局の境界の確認より先に、読める量を確定する。確認の後に境界が公開され、新チャンネルの TS が書かれても、
		 * この量には入らない (境界を確認した時点で、これより前の書き込みはすべて境界の前の TS)。
		 */
		snapshot = ringbuffer_readable_size(chrdev->ringbuf);
		smp_mb();
		/*
		 * この read() がすでに旧チャンネルの TS をコピーしている間に、再選局の境界が公開された場合は、コピーした分だけで返す。
		 * 続けると、同じ read() の戻りへ、旧チャンネルの TS の後に新チャンネルの TS が連なる。境界は残し、次の read() が、
		 * 未読の旧 TS を捨てる。
		 */
		if (unlikely(atomic_read(&chrdev->stale_pending))) {
			/*
			 * 境界の有無は 1 回だけ読み、その結果で返すか捨てるかを決める。2 回読むと、1 回目と 2 回目の間に公開された
			 * 境界を、すでに旧 TS をコピーした read() が消費し、同じ戻りへ新チャンネルの TS が続く。
			 */
			if (remain != count)
				break;
			/* 受信中の再選局の前の搬送波の TS は、新しい搬送波の TS より先に渡さない */
			if (atomic_xchg(&chrdev->stale_pending, 0)) {
				/* 境界までの書き込みの一部がまだ見えないときは、見え始めた後にもう一度捨てる */
				if (!ringbuffer_discard_until(chrdev->ringbuf, (unsigned long)atomic_long_read(&chrdev->stale_end)))
					atomic_set(&chrdev->stale_pending, 1);
				/* 捨てた後は、読める量が変わっている。確定し直す */
				cond_resched();
				continue;
			}
		}

		/* 読めるデータがない (受信の停止や切断で起こされた) ときは、従来どおり、ここまでの分で返す */
		if (!snapshot)
			break;
		len = min(remain, snapshot);
		ret = ringbuffer_read_user(chrdev->ringbuf, p, &len);
		if (unlikely(ret || !len))
			break;

		p += len;
		remain -= len;

		/* TSMF で選んだ低レートの TS で時間で起こされたときは、要求された量を待たずに読めた分を返す */
		if (unlikely(smp_load_acquire(&chrdev->tsmf_active)) && remain &&
		    atomic_xchg(&chrdev->tsmf->flush, 0))
			break;
	}

	return likely(!ret) ? (count - remain) : ret;
}

static int ptx_chrdev_release(struct inode *inode, struct file *file)
{
	int ret = 0;
	struct ptx_chrdev *chrdev = file->private_data;
	struct ptx_chrdev_group *group = chrdev->parent;
	struct ptx_chrdev_context *ctx = group->parent;
	struct kref *owner_kref = group->owner_kref;
	void (*owner_kref_release)(struct kref *) = group->owner_kref_release;

	mutex_lock(&chrdev->lock);

	if (chrdev->streaming) {
		if (chrdev->ops && chrdev->ops->set_capture)
			chrdev->ops->set_capture(chrdev, false);

		ringbuffer_stop(chrdev->ringbuf);
		wake_up(&chrdev->ringbuf_wait);
		chrdev->streaming = false;
	}

	/*
	 * 未読の TS を残して閉じると、次に開いた FD が START_STREAMING の前に read() しても、停止したリングの残りを読める。
	 * 開けるのは 1 つの FD だけで、ここで読む者はいないため、前の利用者のデータは閉じるときに捨てる。
	 */
	ringbuffer_reset(chrdev->ringbuf);
	/*
	 * 再選局の境界 (stale_pending と stale_end) は、リングの累積の書き込み量で表す。リセットで累積量が 0 に戻るため、
	 * 境界を残すと、次の FD の read() が、空のリングで届かない古い境界まで捨てようとして、戻れなくなる。
	 * TSMF の書き込み側 (別の受信機が稼働中の PXMLT では、この受信機を止めても動く) は、stream->lock の下で、
	 * リセット前の累積量の読み取りから境界の公開までを行う。その途中で上のリセットが入ると、消した後に古い境界が公開されるため、
	 * 境界の消去は同じ lock の下で、リセットの後に行う (リセットは眠るため、lock の中には入れられない)。
	 * 消去の後に始まる書き込みは、リセット後の累積量 0 を読む。
	 */
	if (chrdev->tsmf) {
		struct ptx_tsmf_stream *stream = chrdev->tsmf;
		unsigned long flags;

		spin_lock_irqsave(&stream->lock, flags);
		atomic_set(&chrdev->stale_pending, 0);
		atomic_long_set(&chrdev->stale_end, 0);
		stream->mark_boundary = false;
		spin_unlock_irqrestore(&stream->lock, flags);
	} else {
		atomic_set(&chrdev->stale_pending, 0);
		atomic_long_set(&chrdev->stale_end, 0);
	}

	if (chrdev->ops && chrdev->ops->release)
		ret = chrdev->ops->release(chrdev);

	/* ISDB-C は地デジと同じチャンネル番号で選局するため、放送方式を指定せずに選局する次の利用者が地デジのつもりで ISDB-C を選局しないよう、方式を戻す
	 * J.83B は拡張 ioctl でだけ指定できる方式なので、同じく未指定へ戻す */
	if (chrdev->params.system == PTX_ISDB_C_SYSTEM || chrdev->params.system == PTX_J83B_SYSTEM)
		chrdev->params.system = PTX_UNSPECIFIED_SYSTEM;

	mutex_unlock(&chrdev->lock);

	atomic_dec_return(&chrdev->open);
	kref_put(&group->kref, ptx_chrdev_group_release);

	if (owner_kref)
		kref_put(owner_kref, owner_kref_release);

	kref_put(&ctx->kref, ptx_chrdev_context_release);
	return ret;
}

/* mark が真のとき、リセットと同じロックの区間で境界の要求を立てる (別の区間にすると、その間に出力された TS まで旧データに含まれる) */
static void ptx_chrdev_reset_tsmf(struct ptx_chrdev *chrdev, bool mark)
{
	struct ptx_tsmf_stream *stream = chrdev->tsmf;
	unsigned long flags;

	spin_lock_irqsave(&stream->lock, flags);
	tsmf_filter_init(&stream->filter, chrdev->params.tsmf_stream,
			 chrdev->discard_null_packets,
			 chrdev->tsmf_stale_packets);
	stream->wake_jiffies = jiffies;
	atomic_set(&stream->flush, 0);
	stream->mark_boundary = mark;
	spin_unlock_irqrestore(&stream->lock, flags);
}

static void ptx_chrdev_set_mark_boundary(struct ptx_chrdev *chrdev, bool mark)
{
	struct ptx_tsmf_stream *stream = chrdev->tsmf;
	unsigned long flags;

	spin_lock_irqsave(&stream->lock, flags);
	stream->mark_boundary = mark;
	spin_unlock_irqrestore(&stream->lock, flags);
}

static void ptx_chrdev_resync_tsmf(struct ptx_chrdev *chrdev)
{
	struct ptx_tsmf_stream *stream = chrdev->tsmf;
	unsigned long flags;

	spin_lock_irqsave(&stream->lock, flags);
	tsmf_filter_resync(&stream->filter);
	spin_unlock_irqrestore(&stream->lock, flags);
}

static int ptx_chrdev_prepare_tsmf(struct ptx_chrdev *chrdev)
{
	WRITE_ONCE(chrdev->tsmf_active, false);
	/* ISDB-C は、TSMF のヘッダーの有無を受信した TS から判断するため、選局のたびに TSMF の分離を通す
	 * J.83 Annex B は TSMF を使わないため通さない */
	if (chrdev->params.system != PTX_ISDB_C_SYSTEM)
		return 0;

	/* TLV の蓄積領域は J.83B を除く ISDB-C を選局した受信機だけに確保し、デバイスの寿命まで保持する */
	if (!chrdev->tsmf) {
		chrdev->tsmf = kvzalloc(sizeof(*chrdev->tsmf), GFP_KERNEL);
		if (!chrdev->tsmf)
			return -ENOMEM;
		spin_lock_init(&chrdev->tsmf->lock);
	}

	ptx_chrdev_reset_tsmf(chrdev, false);
	/* 受信処理が TSMF の分離を始める前に、蓄積領域の確保と初期化を完了させる */
	smp_store_release(&chrdev->tsmf_active, true);
	return 0;
}

static int ptx_chrdev_wait_tsmf(struct ptx_chrdev *chrdev)
{
	struct ptx_tsmf_stream *stream = chrdev->tsmf;
	/* ヘッダーは数 ms ごとに届くため、ロックした後に十分な時間を取って探す (ロック待ちの時間とは分ける) */
	unsigned long deadline = jiffies + msecs_to_jiffies(3000), flags;
	bool capture = !chrdev->streaming;
	int ret, stop_ret;

	/*
	 * ロック前のヘッダーを使わず、新しく選局した搬送波の TS を探す。
	 * 受信中の再選局では、前の搬送波の TS がリングバッファに残る。TSMF の分離は、新しい搬送波が見つかるまで出力を
	 * 返さないため、見つかって最初の出力を書く直前の書き込みの累積量が、旧データの終わりに一致する
	 * (put_stream_tsmf が記録する)。見つかった後に wait が戻ってから記録すると、その間に書かれた新しい TS まで
	 * 旧データとして捨てる。境界の要求はリセットと同じロックの区間で立て、その間に出力された TS を旧データに含めない。
	 */
	ptx_chrdev_reset_tsmf(chrdev, chrdev->streaming);
	/* ヘッダーの確認に TS が必要なため、通常の受信開始前はこの確認の間だけ USB 受信を使う */
	if (capture) {
		ret = chrdev->ops->set_capture(chrdev, true);
		if (ret)
			return ret;
	}

	ret = -EAGAIN;
	while (time_before(jiffies, deadline)) {
		enum tsmf_filter_state state;

		if (!atomic_read(&chrdev->parent->available)) {
			ret = -EIO;
			break;
		}
		spin_lock_irqsave(&stream->lock, flags);
		state = tsmf_filter_get_state(&stream->filter);
		spin_unlock_irqrestore(&stream->lock, flags);
		if (state == TSMF_FILTER_FOUND) {
			ret = 0;
			break;
		}
		/* 指定した番号の TS がない搬送波は、待っても現れないため、スキャンを長引かせずに失敗させる
		 * ロックしない搬送波の EAGAIN と区別できるよう、TS がないことは ENODATA で返す */
		if (state == TSMF_FILTER_NOT_FOUND) {
			ret = -ENODATA;
			break;
		}
		msleep(20);
	}

	if (capture) {
		stop_ret = chrdev->ops->set_capture(chrdev, false);
		if (!ret)
			ret = stop_ret;
	}
	/* 新しい搬送波が見つからなかったときは、記録の要求を取り下げる */
	if (ret)
		ptx_chrdev_set_mark_boundary(chrdev, false);
	return ret;
}

static int ptx_chrdev_set_params(struct ptx_chrdev *chrdev,
				const struct ptxt_params *user_params)
{
	struct ptxt_additional_param props[6];
	struct ptx_tune_params params = {
		.system = user_params->system,
		.freq = user_params->freq,
		.bandwidth = 6,
		.tsmf_stream = 0,
	};
	u32 i;

	/* 拡張 ioctl は、既存の PTX_SET_CHANNEL で選べない TSMF の TS1 以降と J.83 Annex B を選局するためにあり、地デジと BS/CS は既存の ioctl で選局する
	 * 周波数がチューナーで扱える範囲かは、機種ごとのチューナーの処理が判断する */
	if ((params.system != PTX_ISDB_C_SYSTEM && params.system != PTX_J83B_SYSTEM) ||
	    !(chrdev->system_cap & params.system) || !params.freq ||
	    user_params->num_prop > ARRAY_SIZE(props) || user_params->reserved)
		return -EINVAL;

	if (user_params->num_prop && copy_from_user(props, u64_to_user_ptr(user_params->prop),
				user_params->num_prop * sizeof(props[0])))
		return -EFAULT;

	for (i = 0; i < user_params->num_prop; i++) {
		u32 value = props[i].data;

		switch (props[i].prop) {
		/* J.83 Annex B は TSMF を使わないため、ISDB-C だけで受け付ける */
		case PTXT_TSMF_STREAM_PARAM:
			if (params.system != PTX_ISDB_C_SYSTEM || value > TSMF_STREAM_MAX)
				return -EINVAL;
			params.tsmf_stream = value;
			break;
		default:
			return -EINVAL;
		}
	}

	chrdev->params = params;
	return 0;
}

static int ptx_chrdev_tune(struct ptx_chrdev *chrdev, enum ptx_system_type system)
{
	int ret = 0;

	if (chrdev->params.system == PTX_ISDB_C_SYSTEM || chrdev->tsmf_active) {
		ret = ptx_chrdev_prepare_tsmf(chrdev);
		if (ret)
			return ret;
	}

	do {
		if (chrdev->params.system == PTX_ISDB_S_SYSTEM &&
		    (chrdev->options & PTX_CHRDEV_SAT_SET_STREAM_ID_BEFORE_TUNE) &&
		    chrdev->ops->set_stream_id) {
			ret = chrdev->ops->set_stream_id(chrdev,
							 chrdev->params.stream_id);
			if (ret)
				break;
		}

		ret = chrdev->ops->tune(chrdev, &chrdev->params);
		if (ret) {
			chrdev->params.system = system;
			break;
		}

		chrdev->current_system = chrdev->params.system;
		chrdev->params.system = system;

		if (chrdev->ops->check_lock) {
			int i;
			bool locked = false;
			/* Sony の sony_integ_isdbc_WaitTSLock() と sony_integ_j83b_WaitTSLock() と同じく、ISDB-C と J.83B はロックを1秒で打ち切り、
			 * 信号のない搬送波で選局の失敗を待つ時間を短くする (msleep() は指定より長く眠ることがあるため、回数ではなく時刻で数える) */
			unsigned long lock_deadline = jiffies + msecs_to_jiffies(1000);

			i = 300;
			while (i--) {
				ret = chrdev->ops->check_lock(chrdev, &locked);
				if ((!ret && locked) || ret == -ECANCELED)
					break;

				if ((chrdev->current_system == PTX_ISDB_C_SYSTEM ||
				     chrdev->current_system == PTX_J83B_SYSTEM) &&
				    time_after(jiffies, lock_deadline))
					break;

				msleep(10);
			}

			if (ret != -ECANCELED && !locked)
				ret = -EAGAIN;

			if (ret)
				break;

			if (chrdev->current_system == PTX_ISDB_T_SYSTEM &&
			    (chrdev->options & PTX_CHRDEV_WAIT_AFTER_LOCK_TC_T) &&
			    i > 265)
				msleep((i - 265) * 10);
		}

		if (chrdev->current_system == PTX_ISDB_S_SYSTEM &&
		    !(chrdev->options & PTX_CHRDEV_SAT_SET_STREAM_ID_BEFORE_TUNE) &&
		    chrdev->ops->set_stream_id)
			ret = chrdev->ops->set_stream_id(chrdev,
							 chrdev->params.stream_id);

		if (chrdev->options & PTX_CHRDEV_WAIT_AFTER_LOCK)
			msleep(200);

	} while (0);

	if (!ret && chrdev->tsmf_active)
		ret = ptx_chrdev_wait_tsmf(chrdev);

	/*
	 * 受信中の再選局で前の搬送波の TS を捨てる境界は、ptx_chrdev_wait_tsmf が立てた要求に従い、新しい搬送波の
	 * 最初の出力を書く直前に記録する (ptx_chrdev_put_stream_tsmf)。受信中のリングバッファは書き込みと読み出しが
	 * 並行して動き reset は呼べないため、読み出し側が次の read() で、その境界までを捨てる。
	 * 残量ではなく累積量で記録するのは、記録の後に read() が旧データを消費しても、その分まで捨てて新しい搬送波の
	 * TS を失わないため。
	 */

	if (ret && chrdev->ops->tune_failed)
		chrdev->ops->tune_failed(chrdev);

	return ret;
}

static long ptx_chrdev_unlocked_ioctl(struct file *file,
				      unsigned int cmd, unsigned long arg)
{
	int ret = 0;
	struct ptx_chrdev *chrdev = file->private_data;
	struct ptx_chrdev_group *group = chrdev->parent;

	if (!atomic_read_acquire(&group->available))
		return -EIO;

	mutex_lock(&chrdev->lock);

	switch (cmd) {
	case PTX_SET_CHANNEL:
	{
		struct ptx_freq freq;
		enum ptx_system_type system;

		if (!chrdev->ops || !chrdev->ops->tune) {
			ret = -ENOSYS;
			break;
		}

		if (copy_from_user(&freq, (void *)arg, sizeof(freq))) {
			ret = -EFAULT;
			break;
		}

		system = chrdev->params.system;

		switch (chrdev->params.system) {
		case PTX_ISDB_S_SYSTEM:
			if (freq.freq_no < 0) {
				ret = -EINVAL;
				break;
			} else if (freq.freq_no < 12) {
				/* BS */
				if (0 && freq.slot >= 8) {
					ret = -EINVAL;
					break;
				}
				chrdev->params.freq = 1049480 + (38360 * freq.freq_no);
			} else if (freq.freq_no < 24) {
				/* CS */
				chrdev->params.freq = 1613000 + (40000 * (freq.freq_no - 12));
			} else {
				ret = -EINVAL;
				break;
			}
			chrdev->params.bandwidth = 0;
			chrdev->params.stream_id = freq.slot;
			break;

		case PTX_ISDB_T_SYSTEM:
			if ((freq.freq_no >= 3 && freq.freq_no <= 12) ||
			    (freq.freq_no >= 22 && freq.freq_no <= 62)) {
				/* CATV C13-C22ch, C23-C63ch */
				chrdev->params.freq = 93143 + freq.freq_no * 6000 + freq.slot/* addfreq */;

				if (freq.freq_no == 12)
					chrdev->params.freq += 2000;
			} else if (freq.freq_no >= 63 && freq.freq_no <= 112) {
				/* UHF 13-62ch */
				chrdev->params.freq = 95143 + freq.freq_no * 6000 + freq.slot/* addfreq */;
			} else {
				ret = -EINVAL;
				break;
			}
			chrdev->params.bandwidth = 6;
			chrdev->params.stream_id = 0;
			break;

		case PTX_ISDB_C_SYSTEM:
		{
			/* 物理チャンネル番号から中心周波数への変換は、WinUSB 版の BonDriver と isdbc_channel.h で共有する
			 * slot は既存の addfreq と同じく、符号付きの周波数補正値 (kHz) として使う */
			int khz = isdbc_channel_to_khz(freq.freq_no);

			if (khz < 0) {
				ret = -EINVAL;
				break;
			}
			chrdev->params.tsmf_stream = 0;
			chrdev->params.freq = khz + freq.slot;
			chrdev->params.bandwidth = 6;
			chrdev->params.stream_id = 0;
			break;
		}

		case PTX_UNSPECIFIED_SYSTEM:
			if (chrdev->system_cap & PTX_ISDB_S_SYSTEM) {
				if (freq.freq_no < 0) {
					ret = -EINVAL;
					break;
				} else if (freq.freq_no < 12) {
					/* BS */
					if (0 && freq.slot >= 8) {
						ret = -EINVAL;
						break;
					}
					chrdev->params.freq = 1049480 + (38360 * freq.freq_no);
					chrdev->params.bandwidth = 0;
					chrdev->params.stream_id = freq.slot;
					chrdev->params.system = PTX_ISDB_S_SYSTEM;
					break;
				} else if (freq.freq_no < 24) {
					/* CS */
					chrdev->params.freq = 1613000 + (40000 * (freq.freq_no - 12));
					chrdev->params.bandwidth = 0;
					chrdev->params.stream_id = freq.slot;
					chrdev->params.system = PTX_ISDB_S_SYSTEM;
					break;
				}
			}

			if (chrdev->system_cap & PTX_ISDB_T_SYSTEM) {
				if (freq.freq_no >= 24 && freq.freq_no <= 62) {
					/* CATV C25-C63ch */
					chrdev->params.freq = 93143 + freq.freq_no * 6000 + freq.slot/* addfreq */;
					chrdev->params.bandwidth = 6;
					chrdev->params.stream_id = 0;
					chrdev->params.system = PTX_ISDB_T_SYSTEM;
					break;
				} else if (freq.freq_no >= 63 && freq.freq_no <= 112) {
					/* UHF 13-62ch */
					chrdev->params.freq = 95143 + freq.freq_no * 6000 + freq.slot/* addfreq */;
					chrdev->params.bandwidth = 6;
					chrdev->params.stream_id = 0;
					chrdev->params.system = PTX_ISDB_T_SYSTEM;
					break;
				}
			}

			ret = -EINVAL;
			break;

		default:
			ret = -ENOSYS;
			break;
		}

		if (ret)
			break;

		ret = ptx_chrdev_tune(chrdev, system);

		break;
	}

	case PTX_START_STREAMING:
		if (chrdev->streaming) {
			ret = -EALREADY;
			break;
		}

		chrdev->ringbuf_write_size = 0;
		atomic_set(&chrdev->stream_error, 0);
		atomic_set(&chrdev->stale_pending, 0);
		/* 前の受信で立てた記録の要求を、リングバッファの初期化の後の受信へ持ち越さない */
		if (chrdev->tsmf)
			ptx_chrdev_set_mark_boundary(chrdev, false);

		/* 選局の確認の後に受信を一度止めているため、搬送波の判断は保ったまま、フレームの途中の状態だけを捨てる
		 * 判断をやり直すと、選局し直していない受信の開始でも、先頭の転送1回分と判断までのパケットを捨ててしまう */
		if (chrdev->tsmf_active)
			ptx_chrdev_resync_tsmf(chrdev);

		if (chrdev->ops && chrdev->ops->set_capture)
			ret = chrdev->ops->set_capture(chrdev, true);
		else
			ret = -ENOSYS;

		if (!ret) {
			ringbuffer_reset(chrdev->ringbuf);
			ringbuffer_start(chrdev->ringbuf);
			chrdev->streaming = true;
		} else {
			/*
			 * 開始に失敗したとき、上で消した境界 (選局が立てた旧チャンネルの捨て要求) を立て直す。
			 * 残すと、同じ FD の次の read() が、境界の消えた旧チャンネルの TS を返す。
			 * ここで ringbuffer_reset() はしない。同じ FD で並行する read() が、リセットの後に読み出し量を引き、
			 * 読める量が負になる。境界は、次の read() が自分のスレッドで旧 TS を捨てる (次の START の成功は境界を消して初期化する)。
			 */
			ptx_chrdev_discard_pending(chrdev);
		}

		break;

	case PTX_STOP_STREAMING:
		if (!chrdev->streaming) {
			ret = -EALREADY;
			break;
		}

		if (chrdev->ops && chrdev->ops->set_capture)
			ret = chrdev->ops->set_capture(chrdev, false);
		else
			ret = -ENOSYS;

		if (!ret) {
			ringbuffer_stop(chrdev->ringbuf);
			wake_up(&chrdev->ringbuf_wait);
			chrdev->streaming = false;
		}

		break;

	case PTX_GET_CNR:
	{
		u32 cn = 0;

		if (chrdev->ops && chrdev->ops->read_cnr_raw)
			ret = chrdev->ops->read_cnr_raw(chrdev, &cn);
		else
			ret = -ENOSYS;

		if (ret)
			break;

		if (copy_to_user((void *)arg, &cn, sizeof(cn)))
			ret = -EFAULT;

		break;
	}

	case PTX_GET_LOCK_STATUS:
	{
		bool locked = false;
		__u32 status;

		if (chrdev->current_system == PTX_UNSPECIFIED_SYSTEM) {
			ret = -EAGAIN;
			break;
		}

		if (chrdev->ops && chrdev->ops->check_lock)
			ret = chrdev->ops->check_lock(chrdev, &locked);
		else
			ret = -ENOSYS;

		if (ret)
			break;

		status = locked ? 1 : 0;
		if (copy_to_user((void *)arg, &status, sizeof(status)))
			ret = -EFAULT;

		break;
	}

	case PTX_GET_TMCC_PARTIAL_RECEPTION:
	{
		bool partial_reception = false;
		__u32 status;

		if (chrdev->current_system == PTX_UNSPECIFIED_SYSTEM) {
			ret = -EAGAIN;
			break;
		}

		if (chrdev->current_system != PTX_ISDB_T_SYSTEM) {
			ret = -EOPNOTSUPP;
			break;
		}

		if (chrdev->ops && chrdev->ops->read_tmcc_partial_reception)
			ret = chrdev->ops->read_tmcc_partial_reception(chrdev,
									 &partial_reception);
		else
			ret = -ENOSYS;

		if (ret)
			break;

		status = partial_reception ? 1 : 0;
		if (copy_to_user((void *)arg, &status, sizeof(status)))
			ret = -EFAULT;

		break;
	}

	case PTX_GET_TMCC_TSID_LIST:
	{
		struct ptx_tmcc_tsid_list list = { 0 };

		if (chrdev->current_system == PTX_UNSPECIFIED_SYSTEM) {
			ret = -EAGAIN;
			break;
		}

		if (chrdev->current_system != PTX_ISDB_S_SYSTEM) {
			ret = -EOPNOTSUPP;
			break;
		}

		if (chrdev->ops && chrdev->ops->read_tmcc_tsid_list)
			ret = chrdev->ops->read_tmcc_tsid_list(chrdev, &list);
		else
			ret = -ENOSYS;

		if (ret)
			break;

		if (copy_to_user((void *)arg, &list, sizeof(list)))
			ret = -EFAULT;

		break;
	}

	case PTX_ENABLE_LNB_POWER:
		if (chrdev->ops && chrdev->ops->set_lnb_voltage) {
			int voltage;

			switch (arg) {
			case 0:
				voltage = 0;
				break;

			case 1:
				voltage = 11;
				break;

			case 2:
				voltage = 15;
				break;

			default:
				ret = -EINVAL;
				break;
			}

			if (ret)
				break;

			ret = chrdev->ops->set_lnb_voltage(chrdev, voltage);
		} else if (arg) {
			ret = -ENOSYS;
		}

		break;

	case PTX_DISABLE_LNB_POWER:
		if (chrdev->ops && chrdev->ops->set_lnb_voltage)
			ret = chrdev->ops->set_lnb_voltage(chrdev, 0);

		break;

	case PTX_SET_SYSTEM_MODE:
	{
		enum ptx_system_type mode = (enum ptx_system_type)arg;

		switch (mode) {
		case PTX_UNSPECIFIED_SYSTEM:
		case PTX_ISDB_T_SYSTEM:
		case PTX_ISDB_S_SYSTEM:
		case PTX_ISDB_C_SYSTEM:
			if (chrdev->system_cap & mode)
				chrdev->params.system = mode;
			else
				ret = -EINVAL;
			break;

		default:
			ret = -EINVAL;
			break;
		}

		break;
	}

#if 0
	case PTXT_GET_INFO:
		break;

	case PTXT_GET_PARAMS:
		break;
#endif

	case PTXT_SET_PARAMS:
	{
		struct ptxt_params params;

		if (copy_from_user(&params, (void __user *)arg, sizeof(params)))
			ret = -EFAULT;
		else
			ret = ptx_chrdev_set_params(chrdev, &params);
		break;
	}

#if 0
	case PTXT_CLEAR_PARAMS:
		break;
#endif

	case PTXT_TUNE:
		if (!chrdev->ops || !chrdev->ops->tune)
			ret = -ENOSYS;
		else
			ret = ptx_chrdev_tune(chrdev, chrdev->params.system);
		break;

#if 0
	case PTXT_SET_LNB_VOLTAGE:
		break;

	case PTXT_SET_CAPTURE:
		break;

	case PTXT_READ_STATS:
		break;
#endif

	default:
		ret = -ENOSYS;
		break;
	}

	mutex_unlock(&chrdev->lock);
	return ret;
}

static struct file_operations ptx_chrdev_fops = {
	.owner = THIS_MODULE,
	.open = ptx_chrdev_open,
	.read = ptx_chrdev_read,
	.release = ptx_chrdev_release,
	.unlocked_ioctl = ptx_chrdev_unlocked_ioctl
};

static bool ptx_chrdev_search_context(unsigned int major,
				      struct ptx_chrdev_context **chrdev_ctx)
{
	struct ptx_chrdev_context *ctx;

	*chrdev_ctx = NULL;

	list_for_each_entry(ctx, &ctx_list, list) {
		if (MAJOR(ctx->dev_base) != major)
			continue;

		*chrdev_ctx = ctx;
		break;
	}

	return (*chrdev_ctx) ? true : false;
}

int ptx_chrdev_context_create(const char *name, const char *devname,
			      unsigned int total_num,
			      struct ptx_chrdev_context **chrdev_ctx)
{
	int ret = 0;
	struct ptx_chrdev_context *ctx;

	if (!name || !devname || !total_num || !chrdev_ctx)
		return -EINVAL;

	ctx = kzalloc(sizeof(*ctx) + (sizeof(*ctx->minor_table) * total_num),
		      GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	mutex_init(&ctx->lock);
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6,8,0)
	strscpy(ctx->devname, devname, sizeof(ctx->devname));
#else
	strlcpy(ctx->devname, devname, sizeof(ctx->devname));
#endif

	INIT_LIST_HEAD(&ctx->group_list);

#if LINUX_VERSION_CODE >= KERNEL_VERSION(6,4,0) || defined(PTX_CLASS_CREATE_WITHOUT_OWNER)
	ctx->class = class_create(name);
#else
	ctx->class = class_create(THIS_MODULE, name);
#endif
	if (IS_ERR(ctx->class)) {
		pr_err("ptx_chrdev_context_create: class_create(\"%s\") failed.\n",
		       name);
		ret = PTR_ERR(ctx->class);
		kfree(ctx);
		return ret;
	}

	ret = alloc_chrdev_region(&ctx->dev_base, 0, total_num, name);
	if (ret < 0) {
		pr_err("ptx_chrdev_context_create: alloc_chrdev_region(\"%s\") failed.\n",
		       name);
		class_destroy(ctx->class);
		kfree(ctx);
		return ret;
	}

	kref_init(&ctx->kref);
	ctx->last_id = 0;
	ctx->minor_num = total_num;
	ctx->minor_table = ((u8 *)ctx) + sizeof(*ctx);

	mutex_lock(&ctx_list_lock);
	list_add_tail(&ctx->list, &ctx_list);
	mutex_unlock(&ctx_list_lock);

	*chrdev_ctx = ctx;

	return 0;
}

static void ptx_chrdev_context_release(struct kref *kref)
{
	struct ptx_chrdev_context *ctx = container_of(kref,
						      struct ptx_chrdev_context,
						      kref);

	pr_debug("ptx_chrdev_context_release\n");

	unregister_chrdev_region(ctx->dev_base, ctx->minor_num);
	class_destroy(ctx->class);
	mutex_destroy(&ctx->lock);
	kfree(ctx);

	return;
}

void ptx_chrdev_context_destroy(struct ptx_chrdev_context *chrdev_ctx)
{
	struct ptx_chrdev_group *group, *tmp_group;

	mutex_lock(&ctx_list_lock);
	list_del(&chrdev_ctx->list);
	mutex_unlock(&ctx_list_lock);

	mutex_lock(&chrdev_ctx->lock);
	list_for_each_entry_safe(group, tmp_group,
				 &chrdev_ctx->group_list, list) {
		ptx_chrdev_group_destroy(group);
	}
	mutex_unlock(&chrdev_ctx->lock);

	kref_put(&chrdev_ctx->kref, ptx_chrdev_context_release);
	return;
}

static bool ptx_chrdev_context_search_group(struct ptx_chrdev_context *chrdev_ctx,
					    unsigned int minor,
					    struct ptx_chrdev_group **chrdev_group)
{
	struct ptx_chrdev_group *group;

	*chrdev_group = NULL;

	list_for_each_entry(group, &chrdev_ctx->group_list, list) {
		if (group->minor_base > minor ||
		    minor >= (group->minor_base + group->chrdev_num))
			continue;

		*chrdev_group = group;
		break;
	}

	return (*chrdev_group) ? true : false;
}

static int ptx_chrdev_context_search_minor(struct ptx_chrdev_context *chrdev_ctx,
					   unsigned int num, u8 state,
					   unsigned int *base)
{
	unsigned int i, j;

	if (num > chrdev_ctx->minor_num)
		return -EINVAL;

	for (i = 0; i < (chrdev_ctx->minor_num - num + 1); i++) {
		if (chrdev_ctx->minor_table[i] != state)
			continue;

		for (j = 1; j < num; j++) {
			if (chrdev_ctx->minor_table[i + j] != state)
				break;
		}
		if (j < num) {
			i += j;
			continue;
		}

		/* found */
		*base = i;
		return 0;
	}

	return -EBUSY;
}

static int ptx_chrdev_context_check_minor_status(struct ptx_chrdev_context *chrdev_ctx,
						 unsigned int base,
						 unsigned int num,
						 u8 state,bool *res)
{
	unsigned int i;

	if ((base + num) > chrdev_ctx->minor_num)
		return -EINVAL;

	*res = true;

	for (i = 0; i < num; i++) {
		if (chrdev_ctx->minor_table[base + i] != state) {
			*res = false;
			break;
		}
	}

	return 0;
}

static int ptx_chrdev_context_set_minor_status(struct ptx_chrdev_context *chrdev_ctx,
					       unsigned int base,
					       unsigned int num,
					       u8 state)
{
	unsigned int i;

	if ((base + num) > chrdev_ctx->minor_num)
		return -EINVAL;

	for (i = 0; i < num; i++)
		chrdev_ctx->minor_table[base + i] = state;

	return 0;
}

int ptx_chrdev_context_reserve(struct ptx_chrdev_context *chrdev_ctx,
			       unsigned int num, unsigned int *minor_base)
{
	int ret = 0;
	unsigned int base;

	mutex_lock(&chrdev_ctx->lock);

	ret = ptx_chrdev_context_search_minor(chrdev_ctx, num,
					      PTX_CHRDEV_MINOR_FREE, &base);
	if (ret)
		goto exit;

	ptx_chrdev_context_set_minor_status(chrdev_ctx, base, num,
					    PTX_CHRDEV_MINOR_RESERVED);
	*minor_base = MINOR(chrdev_ctx->dev_base) + base;

exit:
	mutex_unlock(&chrdev_ctx->lock);
	return ret;
}

int ptx_chrdev_context_add_group(struct ptx_chrdev_context *chrdev_ctx,
				 struct device *dev,
				 const struct ptx_chrdev_group_config *config,
				 struct ptx_chrdev_group **chrdev_group)
{
	int ret = 0;
	unsigned int i, num, base;
	struct ptx_chrdev_group *group = NULL;

	if (!chrdev_ctx || !dev || !config)
		return -EINVAL;

	num = config->chrdev_num;

	kref_get(&chrdev_ctx->kref);
	mutex_lock(&chrdev_ctx->lock);

	if (config->owner_kref)
		kref_get(config->owner_kref);

	if (config->reserved) {
		bool res;

		base = config->minor_base - MINOR(chrdev_ctx->dev_base);
		ret = ptx_chrdev_context_check_minor_status(chrdev_ctx,
							    base, num,
							    PTX_CHRDEV_MINOR_RESERVED,
							    &res);
		if (!ret && !res)
			ret = -EINVAL;
	} else {
		ret = ptx_chrdev_context_search_minor(chrdev_ctx, num,
						      PTX_CHRDEV_MINOR_FREE,
						      &base);
		if (ret)
			dev_err(dev,
				"ptx_chrdev_context_add: no enough minor number%s.\n",
				(num == 1) ? "" : "s");
		else
			ptx_chrdev_context_set_minor_status(chrdev_ctx,
							    base, num,
							    PTX_CHRDEV_MINOR_RESERVED);
	}

	if (ret)
		goto fail;

	ptx_chrdev_context_set_minor_status(chrdev_ctx,
					    base, num,
					    PTX_CHRDEV_MINOR_IN_USE);

	group = kzalloc(sizeof(*group) + (sizeof(group->chrdev[0]) * num),
			GFP_KERNEL);
	if (!group) {
		ret = -ENOMEM;
		goto fail_group;
	}

	mutex_init(&group->lock);
	atomic_set(&group->available, 1);
	group->parent = chrdev_ctx;
	group->dev = dev;
	group->owner_kref = config->owner_kref;
	group->owner_kref_release = config->owner_kref_release;
	group->minor_base = MINOR(chrdev_ctx->dev_base) + base;
	group->chrdev_num = 0;

	for (i = 0; i < num; i++) {
		struct ptx_chrdev *chrdev = &group->chrdev[i];
		const struct ptx_chrdev_config *chrdev_config = &config->chrdev_config[i];

		mutex_init(&chrdev->lock);
		atomic_set(&chrdev->open, 0);
		atomic_set(&chrdev->stale_pending, 0);
		chrdev->system_cap = chrdev_config->system_cap;
		chrdev->current_system = PTX_UNSPECIFIED_SYSTEM;
		chrdev->ops = chrdev_config->ops;
		chrdev->parent = group;
		memset(&chrdev->params, 0, sizeof(chrdev->params));
		chrdev->options = chrdev_config->options;
		chrdev->streaming = false;
		init_waitqueue_head(&chrdev->ringbuf_wait);
		chrdev->ringbuf_threshold_size = chrdev_config->ringbuf_threshold_size;
		chrdev->ringbuf_write_size = 0;
		chrdev->priv = chrdev_config->priv;

		ret = ringbuffer_create(&chrdev->ringbuf);
		if (ret) {
			mutex_destroy(&chrdev->lock);
			dev_err(dev,
				"ptx_chrdev_context_add: ringbuffer_create() failed. (ret: %d)\n",
				ret);
			break;
		}

		ret = ringbuffer_alloc(chrdev->ringbuf,
				       chrdev_config->ringbuf_size);
		if (ret) {
			ringbuffer_destroy(chrdev->ringbuf);
			mutex_destroy(&chrdev->lock);
			dev_err(dev,
				"ptx_chrdev_context_add: ringbuffer_alloc(%zu) failed. (ret: %d)\n",
				chrdev_config->ringbuf_size, ret);
			break;
		}

		if (chrdev->ops->init) {
			ret = chrdev->ops->init(chrdev);
			if (ret) {
				ringbuffer_destroy(chrdev->ringbuf);
				mutex_destroy(&chrdev->lock);
				dev_err(dev,
					"ptx_chrdev_context_add: chrdev->ops->init(%u) failed. (ret: %d)\n",
					i, ret);
				break;
			}
		}

		chrdev->id = i;
		group->chrdev_num++;
	}

	if (ret)
		goto fail_chrdev;

	group->cdev = cdev_alloc();
	if (!group->cdev) {
		ret = -ENOMEM;
		goto fail_chrdev;
	}
	group->cdev->ops = &ptx_chrdev_fops;
	group->cdev->owner = THIS_MODULE;

	ret = cdev_add(group->cdev,
		       MKDEV(MAJOR(chrdev_ctx->dev_base), group->minor_base),
		       num);
	if (ret < 0) {
		kobject_put(&group->cdev->kobj);
		group->cdev = NULL;
		dev_err(dev,
			"ptx_chrdev_context_add: cdev_add() failed. (ret: %d)\n",
			ret);
		goto fail_chrdev;
	}

	for (i = 0; i < num; i++) {
		dev_info(dev, "/dev/%s%u\n", chrdev_ctx->devname, base + i);
		if (strncmp(chrdev_ctx->devname, "isdb2056", 8) == 0) {
			// If the device is ISDB2056 or ISDB2056N, print the model name
			struct ptx_chrdev *chrdev = &group->chrdev[i];
			struct isdb2056_chrdev *chrdev2056 = chrdev->priv;
			struct isdb2056_device *isdb2056 = container_of(chrdev2056, struct isdb2056_device, chrdev2056);
			const char *model_name;
			switch (isdb2056->isdb2056_model) {
			case ISDB2056_MODEL:
				model_name = "ISDB2056";
				break;
			case ISDB2056N_MODEL:
				model_name = "ISDB2056N";
				break;
			default:
				model_name = "Unknown";
				break;
			}
			dev_info(dev, "/dev/%s%u: Digibest %s\n", chrdev_ctx->devname, base + i, model_name);
		}
		device_create(chrdev_ctx->class, dev,
			      MKDEV(MAJOR(chrdev_ctx->dev_base),
				    group->minor_base + i),
			      NULL, "%s%u", chrdev_ctx->devname, base + i);
	}

	kref_init(&group->kref);
	group->id = chrdev_ctx->last_id++;

	list_add_tail(&group->list, &chrdev_ctx->group_list);
	mutex_unlock(&chrdev_ctx->lock);

	if (chrdev_group)
		*chrdev_group = group;

	return 0;

fail_chrdev:
	if (group) {
		for (i = 0; i < group->chrdev_num; i++) {
			struct ptx_chrdev *chrdev = &group->chrdev[i];

			if (chrdev->ops->term)
				chrdev->ops->term(chrdev);

			ringbuffer_destroy(chrdev->ringbuf);
			mutex_destroy(&chrdev->lock);
		}

		mutex_destroy(&group->lock);
		kfree(group);
	}

fail_group:
	ptx_chrdev_context_set_minor_status(chrdev_ctx,
					    base, num,
					    (config->reserved) ? PTX_CHRDEV_MINOR_RESERVED : PTX_CHRDEV_MINOR_FREE);

fail:
	if (config->owner_kref)
		kref_put(config->owner_kref, config->owner_kref_release);

	mutex_unlock(&chrdev_ctx->lock);
	kref_put(&chrdev_ctx->kref, ptx_chrdev_context_release);

	return ret;
}

int ptx_chrdev_context_remove_group(struct ptx_chrdev_context *chrdev_ctx,
				    unsigned int minor_base)
{
	struct ptx_chrdev_group *group;

	mutex_lock(&chrdev_ctx->lock);
	if (!ptx_chrdev_context_search_group(chrdev_ctx,
					     minor_base, &group)) {
		/* not found */
		mutex_unlock(&chrdev_ctx->lock);
		return -ENOENT;
	}
	mutex_unlock(&chrdev_ctx->lock);

	ptx_chrdev_group_destroy(group);
	return 0;
}

static void ptx_chrdev_group_release(struct kref *kref)
{
	struct ptx_chrdev_group *group = container_of(kref,
						      struct ptx_chrdev_group,
						      kref);
	struct ptx_chrdev_context *ctx = group->parent;
	unsigned int i, minor_base, num;

	dev_dbg(group->dev, "ptx_chrdev_group_release\n");

	minor_base = group->minor_base;
	num = group->chrdev_num;

	for (i = 0; i < num; i++) {
		struct ptx_chrdev *chrdev = &group->chrdev[i];

		if (chrdev->ops->term)
			chrdev->ops->term(chrdev);

		ringbuffer_destroy(chrdev->ringbuf);
		kvfree(chrdev->tsmf);
		mutex_destroy(&chrdev->lock);
	}

	mutex_destroy(&group->lock);
	kfree(group);

	mutex_lock(&ctx->lock);
	ptx_chrdev_context_set_minor_status(ctx,
					    minor_base - MINOR(ctx->dev_base),
					    num,
					    PTX_CHRDEV_MINOR_FREE);
	mutex_unlock(&ctx->lock);

	kref_put(&ctx->kref, ptx_chrdev_context_release);

	return;
}

void ptx_chrdev_group_destroy(struct ptx_chrdev_group *chrdev_group)
{
	struct ptx_chrdev_context *ctx = chrdev_group->parent;
	struct kref *owner_kref = chrdev_group->owner_kref;
	void (*owner_kref_release)(struct kref *) = chrdev_group->owner_kref_release;
	unsigned int i;

	dev_dbg(chrdev_group->dev,
		"ptx_chrdev_group_destroy: kref count: %u\n",
		kref_read(&chrdev_group->kref));

	mutex_lock(&ctx->lock);
	list_del(&chrdev_group->list);
	mutex_unlock(&ctx->lock);

	mutex_lock(&chrdev_group->lock);

	atomic_xchg(&chrdev_group->available, 0);

	for (i = 0; i < chrdev_group->chrdev_num; i++) {
		wake_up(&chrdev_group->chrdev[i].ringbuf_wait);
		device_destroy(ctx->class,
			       MKDEV(MAJOR(ctx->dev_base),
				     chrdev_group->minor_base + i));
	}

	cdev_del(chrdev_group->cdev);

	mutex_unlock(&chrdev_group->lock);
	kref_put(&chrdev_group->kref, ptx_chrdev_group_release);

	if (owner_kref)
		kref_put(owner_kref, owner_kref_release);

	return;
}

static int ptx_chrdev_put_stream_tsmf(struct ptx_chrdev *chrdev, u8 *buf, size_t len)
{
	struct ptx_tsmf_stream *stream = chrdev->tsmf;
	const u8 *out;
	size_t size;
	unsigned long flags;
	int ret = 0;

	spin_lock_irqsave(&stream->lock, flags);
	for (; len >= 188; buf += 188, len -= 188) {
		size = tsmf_filter_packet(&stream->filter, buf, &out);
		if (!size)
			continue;

		if (unlikely(stream->mark_boundary)) {
			atomic_long_set(&chrdev->stale_end, (long)ringbuffer_written_total(chrdev->ringbuf));
			atomic_set_release(&chrdev->stale_pending, 1);
			stream->mark_boundary = false;
		}
		ret = ringbuffer_write_atomic(chrdev->ringbuf, out, &size);
		if (unlikely(ret && ret != -EOVERFLOW))
			break;
		chrdev->ringbuf_write_size += size;
		if (unlikely(chrdev->ringbuf_write_size >= chrdev->ringbuf_threshold_size)) {
			wake_up(&chrdev->ringbuf_wait);
			chrdev->ringbuf_write_size -= chrdev->ringbuf_threshold_size;
			stream->wake_jiffies = jiffies;
		} else if (time_after_eq(jiffies, stream->wake_jiffies +
					 msecs_to_jiffies(PTX_CHRDEV_TSMF_FLUSH_INTERVAL_MS))) {
			/* しきい値に届かないまま時間がたったときは、たまった分を read() へ渡す */
			atomic_set(&stream->flush, 1);
			wake_up(&chrdev->ringbuf_wait);
			chrdev->ringbuf_write_size = 0;
			stream->wake_jiffies = jiffies;
		}
	}
	spin_unlock_irqrestore(&stream->lock, flags);

	return ret;
}

void ptx_chrdev_set_stream_error(struct ptx_chrdev *chrdev, int error)
{
	if (!error)
		return;
	atomic_set(&chrdev->stream_error, error);
	/* 溜まった分の読み出しは妨げない。読み切った read() が失敗を返す */
	wake_up(&chrdev->ringbuf_wait);
}

void ptx_chrdev_clear_stream_error(struct ptx_chrdev *chrdev)
{
	atomic_set(&chrdev->stream_error, 0);
}

/*
 * 受信機が、受信を止めた後、次の受信を始める前に呼ぶ。ここまでにリングバッファへ書かれた TS (前の搬送波の TS) は、
 * 次の read() が読まずに捨てる (TSMF の再選局と同じ仕組み)。受信中のリングバッファは reset できないため、
 * 書き込みの累積量で境界を記録する。呼び出しの後に書かれた TS は捨てない。
 */
void ptx_chrdev_discard_pending(struct ptx_chrdev *chrdev)
{
	atomic_long_set(&chrdev->stale_end, (long)ringbuffer_written_total(chrdev->ringbuf));
	atomic_set_release(&chrdev->stale_pending, 1);
}

int ptx_chrdev_put_stream(struct ptx_chrdev *chrdev, void *buf, size_t len)
{
	int ret = 0;

	if (unlikely(smp_load_acquire(&chrdev->tsmf_active)))
		return ptx_chrdev_put_stream_tsmf(chrdev, buf, len);

	ret = ringbuffer_write_atomic(chrdev->ringbuf, buf, &len);
	if (unlikely(ret && ret != -EOVERFLOW))
		return ret;

	chrdev->ringbuf_write_size += len;

	if (unlikely(chrdev->ringbuf_write_size >= chrdev->ringbuf_threshold_size)) {
		wake_up(&chrdev->ringbuf_wait);
		chrdev->ringbuf_write_size -= chrdev->ringbuf_threshold_size;
	}

	return ret;
}
