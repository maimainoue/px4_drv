#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
# tools/fr30/torne_body.s を組み立てた結果 (torne_body.bin) と torne_stub.s を
# 組み立てた結果 (torne_stub.bin) を、C の配列
# (driver/common/mb86/torne_program_gen.h) にする。
# 使い方: gen_mb86_torne_program.py torne_body.bin torne_stub.bin > torne_program_gen.h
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
print(" * torne の機材内プログラム (生成物。直接編集しない)。")
print(" *")
print(" * 元: tools/fr30/torne_body.s と torne_stub.s。再生成は tools/fr30/gen_mb86_torne_program.py。")
print(" * 契約は郵便受け方式: 引数は本体の領域内の郵便受け (0xE1180) へ 4 バイトずつ置き、")
print(" * 起動は 0xE11FC へのマーカ書き込み (wValue 0x0E7D)。操作 0x11 = PUMP、0x13 = 読み出し、0x14 = 書き込み。")
print(" * 本体は recmb86 の自作 (316 バイト) で、XZ 系の本体とは別物 (boot0 の版が違い、")
print(" * 起動でない転送で再現する命令と戻り先が違う)。")
print(" */")
print("#ifndef MB86_TORNE_PROGRAM_GEN_H")
print("#define MB86_TORNE_PROGRAM_GEN_H")
print("")
print('#include "mb86_core.h"')
print("")
print("#define MB86_TORNE_PROGRAM_BYTES %du" % len(body))
print("")
emit("mb86_torne_program", body)
print("")
print("/* hook (0xE9E08) へ先頭側から 4 バイトずつ書く 8 バイトのジャンプ (配置 0xE1000 へ) */")
emit("mb86_torne_stub", stub)
print("")
print("#endif /* MB86_TORNE_PROGRAM_GEN_H */")
