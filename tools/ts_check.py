#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""TS の健全性を、ドロップの原因別に数える検査ツール。

ファイルまたは標準入力 (例: /dev/dvb/adapter0/dvr0) から 188 バイトの TS を読み、
次の 4 つを分けて記録する。信号品質とは別の指標のため、まとめて 1 つの「エラー」には
しない。

  sync    同期バイト 0x47 の喪失 (再同期の回数と読み捨てたバイト数)
  tei     transport_error_indicator が立ったパケット
  cc      PID ごとの continuity_counter の不連続
  gap     読み出しの間隔 (空受信時間。--live 指定時のみ意味を持つ)

continuity_counter の規則 (ISO/IEC 13818-1):
  - ペイロードを持つパケットだけ 1 ずつ増える
  - adaptation field のみのパケットは増えない
  - 同じ値の重複は、直前と内容が一致する (PCR を除く) 場合に 1 回まで許される
  - discontinuity_indicator が立つパケットは検査しない
  - TEI が立ったパケットは PID を信用できないため、検査へ使わない

TSMF を多重した ISDB-C の TS (PID 0x002F を含む) では、PID ごとの検査が実際の欠落を
正しく表さない。検出したときは警告を出し、cc の結果を参考値として扱う
(docs/t230c.md の C18 の記載を参照)。

終了コード: 0 = 同期喪失 / TEI / cc / gap のすべてが 0、1 = いずれかが検出された、
2 = 入力なし。終端が 188 バイトに満たないパケットは、同期喪失と同じ扱いで 1 になる。失敗を警告だけにする指定は用意しない。
"""

import argparse
import os
import select
import sys
import time

PKT = 188
SYNC = 0x47
NULL_PID = 0x1FFF
TSMF_PID = 0x002F
EVENT_LIMIT = 16


class Stats:
    def __init__(self):
        self.packets = 0
        self.bytes = 0
        self.sync_losses = 0
        self.dropped_bytes = 0
        self.tei = 0
        self.cc_errors = 0
        self.cc_by_pid = {}
        self.bad_af = 0
        self.tsmf_seen = False
        self.last_cc = {}
        self.last_had_payload = {}
        self.last_was_dup = {}
        self.last_pkt = {}
        self.truncated_bytes = 0
        self.max_gap_ms = 0.0
        self.gaps_over = 0
        # 異常の発生位置 (開始直後だけか、途中でも出るかの判別用)。
        # now は、いま処理中のチャンクを読んだ時刻 [開始からの秒]
        self.now = 0.0
        self.tei_events = []  # (パケット番号, 秒) の先頭 EVENT_LIMIT 件
        self.tei_last = None  # 最後の TEI の (パケット番号, 秒)
        self.cc_events = []   # (パケット番号, 秒, PID) の先頭 EVENT_LIMIT 件


def comparable(p):
    """重複の比較用に、PCR (adaptation field のフラグ 0x10 が立つとき 6 バイト) を除いた内容を返す。"""
    afc = (p[3] >> 4) & 0x3
    if afc in (2, 3) and 0 < p[4] <= 183 and p[5] & 0x10 and p[4] >= 7:
        return bytes(p[:6]) + bytes(p[12:])
    return bytes(p)


def check_packet(p, st):
    st.packets += 1
    pid = ((p[1] & 0x1F) << 8) | p[2]
    if p[1] & 0x80:
        st.tei += 1
        st.tei_last = (st.packets, st.now)
        if len(st.tei_events) < EVENT_LIMIT:
            st.tei_events.append((st.packets, st.now))
        return  # PID も CC も信用できない
    if pid == TSMF_PID:
        st.tsmf_seen = True
    afc = (p[3] >> 4) & 0x3
    cc = p[3] & 0xF
    has_payload = afc in (1, 3)
    discontinuity = False
    if afc in (2, 3):
        af_len = p[4]
        # adaptation field の長さがパケット内に収まることを確認してから読む
        if (afc == 2 and af_len != 183) or (afc == 3 and af_len > 182):
            st.bad_af += 1
            return
        if af_len > 0:
            discontinuity = bool(p[5] & 0x80)
    if pid == NULL_PID or afc == 0:
        return
    prev = st.last_cc.get(pid)
    if prev is not None and not discontinuity:
        expected = (prev + 1) & 0xF if has_payload else prev
        if cc != expected:
            # 同一値の重複は 1 回だけ許す (ペイロードありの再送)
            # H.222.0 の重複は、CC が同じで、PCR を除く内容も一致するパケットに限る
            dup = (has_payload and cc == prev and st.last_had_payload.get(pid, False)
                   and not st.last_was_dup.get(pid, False)
                   and comparable(p) == st.last_pkt.get(pid))
            if not dup:
                st.cc_errors += 1
                st.cc_by_pid[pid] = st.cc_by_pid.get(pid, 0) + 1
                if len(st.cc_events) < EVENT_LIMIT:
                    st.cc_events.append((st.packets, st.now, pid))
            st.last_was_dup[pid] = dup
        else:
            st.last_was_dup[pid] = False
    else:
        st.last_was_dup[pid] = False
    st.last_cc[pid] = cc
    st.last_had_payload[pid] = has_payload
    st.last_pkt[pid] = comparable(p)


class Framer:
    """188 バイト境界を回復しながらパケットを切り出す。"""

    def __init__(self, st):
        self.st = st
        self.buf = bytearray()
        self.synced = False

    def feed(self, data):
        self.buf += data
        self.st.bytes += len(data)
        out = []
        while True:
            if not self.synced:
                i = self._find_sync()
                if i < 0:
                    # 次回の判定に必要な端数だけ残す
                    keep = PKT * 3
                    drop = max(0, len(self.buf) - keep)
                    self.st.dropped_bytes += drop
                    del self.buf[:drop]
                    break
                self.st.dropped_bytes += i
                del self.buf[:i]
                self.synced = True
            if len(self.buf) < PKT:
                break
            if self.buf[0] != SYNC:
                self.st.sync_losses += 1
                self.synced = False
                continue
            out.append(bytes(self.buf[:PKT]))
            del self.buf[:PKT]
        return out

    def finish(self):
        """EOF で、188 バイトに満たない端数を異常として数える。"""
        if self.buf:
            if self.synced:
                self.st.truncated_bytes += len(self.buf)
            else:
                self.st.dropped_bytes += len(self.buf)
            self.buf.clear()

    def _find_sync(self):
        b = self.buf
        for i in range(0, max(0, len(b) - PKT * 2)):
            if b[i] == SYNC and b[i + PKT] == SYNC and b[i + PKT * 2] == SYNC:
                return i
        return -1


def read_chunk(stream, size, timeout):
    """最大 size バイトを読む。timeout 秒 (None = 無期限) の間、データも EOF も来なければ None を返す。

    --duration を、データが止まった入力 (外れたデバイスなど) でも守るため、fd を持ち、select が
    使える入力だけで待機を打ち切る。それ以外 (ファイル、Windows のパイプ) は、読み出しが戻るまで待つ。
    """
    if timeout is not None and os.name != "nt":
        try:
            fd = stream.fileno()
        except (AttributeError, OSError, ValueError):
            fd = None
        if fd is not None:
            ready, _, _ = select.select([fd], [], [], max(0.0, timeout))
            if not ready:
                return None
            return os.read(fd, size)
    return stream.read(size)


def run(stream, args):
    st = Stats()
    fr = Framer(st)
    start = last_read = last_report = time.monotonic()
    report_bytes = 0
    while True:
        remaining = None
        if args.duration:
            remaining = start + args.duration - time.monotonic()
        chunk = read_chunk(stream, PKT * 512, remaining)
        now = time.monotonic()
        if chunk is None:
            # 期限まで入力が来なかった。その区間も gap として集計して終える
            if args.live and st.packets > 0:
                gap = (now - last_read) * 1000.0
                st.max_gap_ms = max(st.max_gap_ms, gap)
                if gap > args.gap_ms:
                    st.gaps_over += 1
            break
        if not chunk:
            fr.finish()
            break
        gap = (now - last_read) * 1000.0
        if args.live and st.packets > 0:
            st.max_gap_ms = max(st.max_gap_ms, gap)
            if gap > args.gap_ms:
                st.gaps_over += 1
        last_read = now
        report_bytes += len(chunk)
        st.now = now - start
        for p in fr.feed(chunk):
            check_packet(p, st)
        if args.interval and now - last_report >= args.interval:
            mbps = report_bytes * 8 / (now - last_report) / 1e6
            print(f"[{now - start:7.1f}s] {mbps:6.2f} Mbps  pkts={st.packets} "
                  f"sync={st.sync_losses} tei={st.tei} cc={st.cc_errors} "
                  f"gap>{args.gap_ms:.0f}ms={st.gaps_over}", flush=True)
            last_report, report_bytes = now, 0
        if args.duration and now - start >= args.duration:
            break
    return st, time.monotonic() - start


def report(st, elapsed):
    print("=== ts_check result")
    print(f"packets        : {st.packets}  ({st.bytes} bytes, {elapsed:.1f} s)")
    if elapsed > 0:
        print(f"avg bitrate    : {st.bytes * 8 / elapsed / 1e6:.2f} Mbps")
    print(f"sync losses    : {st.sync_losses}  (dropped bytes: {st.dropped_bytes})")
    print(f"TEI            : {st.tei}")
    print(f"CC errors      : {st.cc_errors}")
    for pid, n in sorted(st.cc_by_pid.items(), key=lambda kv: -kv[1])[:8]:
        print(f"    PID 0x{pid:04X}: {n}")
    if st.tei_events:
        # パケット番号は 1 始まり。秒はそのパケットを含むチャンクを読んだ時刻
        print("  TEI (packet#, s): " + ", ".join(f"{n}@{t:.2f}" for n, t in st.tei_events)
              + (" ..." if st.tei > len(st.tei_events) else ""))
        print(f"  TEI last        : packet {st.tei_last[0]} @ {st.tei_last[1]:.2f} s")
    if st.cc_events:
        print("  CC  (packet#, s, PID): " + ", ".join(f"{n}@{t:.2f}/0x{pid:04X}" for n, t, pid in st.cc_events)
              + (" ..." if st.cc_errors > len(st.cc_events) else ""))
    print(f"bad AF length  : {st.bad_af}")
    print(f"truncated tail : {st.truncated_bytes} bytes")
    print(f"max read gap   : {st.max_gap_ms:.0f} ms  (count over limit: {st.gaps_over})")
    if st.tsmf_seen:
        print("WARNING: TSMF (PID 0x002F) を検出。PID ごとの CC は参考値。")


def verdict(st):
    return 0 if (st.sync_losses == 0 and st.tei == 0 and st.cc_errors == 0
                 and st.bad_af == 0 and st.gaps_over == 0 and st.truncated_bytes == 0) else 1


def make_packet(pid, cc, afc=1, tei=False, disc=False):
    p = bytearray([0xFF] * PKT)
    p[0] = SYNC
    p[1] = ((0x80 if tei else 0) | ((pid >> 8) & 0x1F))
    p[2] = pid & 0xFF
    p[3] = (afc << 4) | (cc & 0xF)
    if afc in (2, 3):
        p[4] = 183 if afc == 2 else 7
        p[5] = 0x80 if disc else 0x00
    return bytes(p)


def selftest():
    import io
    ns = argparse.Namespace(live=False, gap_ms=200.0, interval=0, duration=0)

    def go(pkts, prefix=b""):
        st, _ = run(io.BytesIO(prefix + b"".join(pkts)), ns)
        return st

    ok = [make_packet(0x100, i) for i in range(40)]
    st = go(ok)
    assert (st.cc_errors, st.tei, st.sync_losses) == (0, 0, 0), vars(st)

    lost = ok[:10] + ok[11:]  # 1 パケット欠落
    assert go(lost).cc_errors == 1

    dup = ok[:10] + [ok[9]] + ok[10:]  # 重複 1 回は許容
    assert go(dup).cc_errors == 0
    dup2 = ok[:10] + [ok[9], ok[9]] + ok[10:]  # 2 回は不正
    assert go(dup2).cc_errors >= 1

    tei = ok[:5] + [make_packet(0x100, 99, tei=True)] + ok[5:]
    st = go(tei)
    assert st.tei == 1 and st.cc_errors == 0
    assert st.tei_events[0][0] == 6 and st.tei_last[0] == 6, vars(st)
    st = go(lost)
    assert st.cc_events and st.cc_events[0][0] == 11 and st.cc_events[0][2] == 0x100, vars(st)

    # adaptation のみのパケットは CC が増えない
    af = [make_packet(0x200, 0), make_packet(0x200, 0, afc=2), make_packet(0x200, 1)]
    assert go(af).cc_errors == 0
    bad_af = [make_packet(0x200, 0), make_packet(0x200, 1, afc=2), make_packet(0x200, 1)]
    assert go(bad_af).cc_errors >= 1
    # discontinuity は検査しない
    disc = ok[:5] + [make_packet(0x100, 12, afc=3, disc=True)] + ok[5:]
    assert go(disc).cc_errors <= 1  # 次のパケットだけ不連続になりうる

    # 先頭にごみがあっても同期を回復する
    st = go(ok, prefix=b"\x00" * 77)
    assert st.packets == 40 and st.cc_errors == 0 and st.dropped_bytes == 77, vars(st)

    # EOF の端数 (次のパケットの先頭 50 バイトだけ) は異常
    st = go(ok[:3] + [ok[3][:50]])
    assert st.truncated_bytes == 50 and verdict(st) == 1, vars(st)
    assert verdict(go(ok[:3])) == 0
    # 重複は、内容も一致するときだけ許す
    other = bytearray(ok[9])
    other[10] ^= 0xFF
    assert go(ok[:10] + [bytes(other)] + ok[10:]).cc_errors == 1
    # PCR だけが違う重複は許す
    def with_pcr(v):
        q = bytearray(make_packet(0x300, 4, afc=3))
        q[5] = 0x10
        q[6:12] = v
        return bytes(q)
    pre = [make_packet(0x300, 3)]
    assert go(pre + [with_pcr(bytes(6)), with_pcr(b"" * 6)]).cc_errors == 0

    # NULL PID は検査しない
    nul = [make_packet(NULL_PID, 5) for _ in range(10)]
    assert go(nul).cc_errors == 0
    print("selftest OK")


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("input", nargs="?", default="-", help="TS ファイル、デバイス、または - (標準入力)")
    ap.add_argument("--duration", type=float, default=0, help="読み取り秒数 (0 = EOF まで)")
    ap.add_argument("--interval", type=float, default=10, help="途中経過の表示間隔 [秒] (0 = なし)")
    ap.add_argument("--live", action="store_true", help="ライブ入力として読み出し間隔 (gap) を評価する")
    ap.add_argument("--gap-ms", type=float, default=200.0, help="gap の上限 [ms]。対象機種で実測して決める")
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args()
    if args.selftest:
        selftest()
        return 0
    stream = sys.stdin.buffer if args.input == "-" else open(args.input, "rb", buffering=0)
    st, elapsed = run(stream, args)
    report(st, elapsed)
    if st.packets == 0:
        print("入力に TS がありません", file=sys.stderr)
        return 2
    return verdict(st)


if __name__ == "__main__":
    sys.exit(main())
