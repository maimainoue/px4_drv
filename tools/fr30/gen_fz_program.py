#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
# tools/fr30/fz_body.s を組み立てた結果 (fz_body.bin) と fz_stub.s を
# BODY=0xeb000 で組み立てた結果 (fz_stub.bin) を、C の配列
# (driver/common/mb86/fz_program_gen.h) にする。
# 使い方: gen_fz_program.py fz_body.bin fz_stub.bin > fz_program_gen.h
import sys

sys.stdout.reconfigure(encoding="utf-8", newline="\n")

body = open(sys.argv[1], "rb").read()
stub = open(sys.argv[2], "rb").read()
assert len(body) % 4 == 0 and 0 < len(body) <= 2236, len(body)
assert len(stub) == 6, len(stub)
print("/* SPDX-License-Identifier: GPL-2.0-only */")
print("/* tools/fr30/fz_body.s を fr30-elf-as、fr30-elf-ld -Ttext=0xeb000、fr30-elf-objcopy -O binary で組み立てた機械語。")
print(" * tools/fr30/gen_fz_program.py で生成する。自分で書いたプログラムであり、他の実装のコードや機械語は含まない。 */")
print("#ifndef MB86_FZ_PROGRAM_GEN_H")
print("#define MB86_FZ_PROGRAM_GEN_H")
print("")
print("#define MB86_FZ_PROGRAM_BYTES %d" % len(body))
print("")
print("static const unsigned char mb86_fz_program[MB86_FZ_PROGRAM_BYTES] = {")
for i in range(0, len(body), 12):
    print("\t" + ", ".join("0x%02x" % b for b in body[i:i + 12]) + ",")
print("};")
print("")
print("/* tools/fr30/fz_stub.s を BODY=0xeb000 で組み立てたジャンプスタブ (6 バイト)。残りはホスト側で NOP (0x9fa0) で埋める。 */")
print("static const unsigned char mb86_fz_stub[] = { " + ", ".join("0x%02x" % b for b in stub) + " };")
print("")
print("#endif /* MB86_FZ_PROGRAM_GEN_H */")
