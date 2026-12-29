#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
# tools/fr30/xz_body.s を組み立てた結果 (xz_body.bin) と xz_stub.s を
# 組み立てた結果 (xz_stub.bin) を、C の配列
# (driver/common/mb86/xz_program_gen.h) にする。
# 既存の gen_xz_program.py は driver/common/xz 用 (xz_e3.s) なので、
# mb86 用はこの名前で分ける。
# 使い方: gen_mb86_xz_program.py xz_body.bin xz_stub.bin > xz_program_gen.h
import sys

sys.stdout.reconfigure(encoding="utf-8", newline="\n")

body = open(sys.argv[1], "rb").read()
stub = open(sys.argv[2], "rb").read()
assert len(body) % 4 == 0 and 0 < len(body) < 0x180, len(body)
assert len(stub) == 8, len(stub)


def emit(name, data):
    print("static const u8 %s[%d] = {" % (name, len(data)))
    for i in range(0, len(data), 8):
        print("\t" + " ".join("0x%02x," % b for b in data[i:i + 8]))
    print("};")


print("/* SPDX-License-Identifier: GPL-2.0-only */")
print("/*")
print(" * XZ 系の機材内プログラム (生成物。直接編集しない)。")
print(" *")
print(" * 元: tools/fr30/xz_body.s と xz_stub.s。再生成は tools/fr30/gen_mb86_xz_program.py。")
print(" * 契約は郵便受け方式: 引数は本体の領域内の郵便受け (0xE1180) へ 4 バイトずつ置き、")
print(" * 起動は 0xE11FC へのマーカ書き込み (wValue 0x0E7D)。操作 0x11 = PUMP、0x13 = 読み出し、0x14 = 書き込み。")
print(" * 本体は recmb86 の自作 (316 バイト) で、driver/common/xz の本体 (368 バイト) とは別物。")
print(" */")
print("#ifndef MB86_XZ_PROGRAM_GEN_H")
print("#define MB86_XZ_PROGRAM_GEN_H")
print("")
print('#include "mb86_core.h"')
print("")
print("#define MB86_XZ_PROGRAM_BYTES %du" % len(body))
print("")
emit("mb86_xz_program", body)
print("")
print("/* hook (0xE9F48) へ先頭側から 4 バイトずつ書く 8 バイトのジャンプ (配置 0xE1000 へ) */")
emit("mb86_xz_stub", stub)
print("")
print("#endif /* MB86_XZ_PROGRAM_GEN_H */")
