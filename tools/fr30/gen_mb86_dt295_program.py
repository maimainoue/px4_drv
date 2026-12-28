#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
# tools/fr30/dt295_body.s を組み立てた結果 (dt295_body.bin) と dt295_stub.s を
# 組み立てた結果 (dt295_stub.bin) を、C の配列
# (driver/common/mb86/dt295_program_gen.h) にする。
# 既存の gen_dt295_program.py は driver/common/dt295 用 (dt295_pump.s) なので、
# mb86 用はこの名前で分ける。
# 使い方: gen_mb86_dt295_program.py dt295_body.bin dt295_stub.bin > dt295_program_gen.h
import sys

sys.stdout.reconfigure(encoding="utf-8", newline="\n")

body = open(sys.argv[1], "rb").read()
stub = open(sys.argv[2], "rb").read()
assert len(body) % 4 == 0 and 0 < len(body) <= 512, len(body)
assert len(stub) == 8, len(stub)


def emit(name, data):
    print("static const u8 %s[%d] = {" % (name, len(data)))
    for i in range(0, len(data), 8):
        print("\t" + " ".join("0x%02x," % b for b in data[i:i + 8]))
    print("};")


print("/* SPDX-License-Identifier: GPL-2.0-only */")
print("/*")
print(" * DT295 系の機材内プログラム (生成物。直接編集しない)。")
print(" *")
print(" * 元: tools/fr30/dt295_body.s と dt295_stub.s。再生成は tools/fr30/gen_mb86_dt295_program.py。")
print(" * 契約は recmb86 のパケット交換型: 入口は staging (0xC4620)、対象アドレスが staging で")
print(" * wLength が 64 かつ magic 'DNT1' のときだけ処理する。操作 1 = PING、3 = MEMTEST、4 = PUMP (PEEK は無い。未知の操作は状態 5)。")
print(" */")
print("#ifndef MB86_DT295_PROGRAM_GEN_H")
print("#define MB86_DT295_PROGRAM_GEN_H")
print("")
print('#include "mb86_core.h"')
print("")
print("#define MB86_DT295_PROGRAM_BYTES %du" % len(body))
print("")
emit("mb86_dt295_program", body)
print("")
print("/* hook (0xEA6FC) へ 1 回で書く 8 バイトのジャンプ (配置 0xE1000 へ) */")
emit("mb86_dt295_stub", stub)
print("")
print("#endif /* MB86_DT295_PROGRAM_GEN_H */")
