#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
# tools/xz_fe_trace.inc (mAgicVISION ファームウェアが前面へ送った I2C の通信の記録。観察した事実) の、書き込み 0〜75 番を、
# 共通層の表 (driver/common/mb86/xz_fe_tables_gen.h) にする。
# 使い方: gen_xz_fe_tables.py tools/xz_fe_trace.inc > driver/common/mb86/xz_fe_tables_gen.h
import re, sys

sys.stdout.reconfigure(encoding="utf-8", newline="\n")
text = open(sys.argv[1], encoding="utf-8").read().split("*/", 1)[1]
entries = re.findall(r"\{\s*(0x[0-9a-f]+)\s*,\s*(\d+)\s*,\s*(\d+)\s*,\s*\{([^}]*)\}\s*\}", text)
INIT_END, TUNE_END, FREQ = 58, 76, 66
assert len(entries) >= TUNE_END
rows = []
for i, (addr, wlen, rlen, data) in enumerate(entries[:TUNE_END]):
    assert int(rlen) == 0 and int(wlen) > 0 and addr in ("0x18", "0x19"), i
    b = [x.strip() for x in data.split(",") if x.strip()]
    assert len(b) == int(wlen) <= 40, i
    rows.append((addr, int(wlen), b))
assert rows[FREQ][0] == "0x18" and rows[FREQ][1] == 10 and rows[FREQ][2][0] == "0xfe" and rows[FREQ][2][6] == "0x14" and rows[FREQ][2][8] == "0x15"

print("/* SPDX-License-Identifier: GPL-2.0-only */")
print("/*")
print(" * GV-MVP/XZ 系の前面 (復調器 TC90512 と、その中継の先のチューナーモジュール) の I2C 書き込みの表。")
print(" * mAgicVISION ファームウェアが地上波の選局で前面へ送った通信を実機で観察した記録 (アドレス、バイト列、順序) で、")
print(" * recmb86 の xz_fe_tables.go と同じ内容。機械語は含まない。")
print(" * 前半 %d 件が初期化、後半 %d 件が選局。選局の周波数の項目 (選局の %d 番) のデータ 7・9 バイト目だけが" % (INIT_END, TUNE_END - INIT_END, FREQ - INIT_END))
print(" * チャンネルで変わる (チューナーのレジスタ 0x14 が下位、0x15 が上位)。項目を減らす最小化は実機で成立していない。")
print(" */")
print("#ifndef MB86_XZ_FE_TABLES_GEN_H")
print("#define MB86_XZ_FE_TABLES_GEN_H")
print("")
print("struct mb86_xz_fe_write {")
print("\tunsigned char address, length;")
print("\tunsigned char data[40];")
print("};")
print("")
print("#define MB86_XZ_FE_INIT_COUNT %d" % INIT_END)
print("#define MB86_XZ_FE_TUNE_COUNT %d" % (TUNE_END - INIT_END))
print("#define MB86_XZ_FE_FREQ_INDEX %d	/* 選局の表の中の、周波数を書く項目 */" % (FREQ - INIT_END))
print("")
print("static const struct mb86_xz_fe_write mb86_xz_fe_writes[MB86_XZ_FE_INIT_COUNT + MB86_XZ_FE_TUNE_COUNT] = {")
for i, (addr, wlen, b) in enumerate(rows):
    if i == 0:
        print("\t/* 初期化 */")
    if i == INIT_END:
        print("\t/* 選局 */")
    print("\t{ %s, %d, { %s } }, /* %d */" % (addr, wlen, ", ".join(b), i))
print("};")
print("")
print("#endif /* MB86_XZ_FE_TABLES_GEN_H */")
