#!/usr/bin/env python3
"""ELF .so dosyalarındaki PT_GNU_STACK 'çalıştırılabilir yığın' (X) bayrağını kaldırır (`execstack -c` eşdeğeri).

Neden: Debian 13 (glibc 2.41+) bu bayrağı taşıyan kütüphaneleri yüklemiyor:
  "cannot enable executable stack as shared object requires: Invalid argument".
TI'ın x86 onnxruntime_tidl 1.15 tekerleği ve tidl_tools .so'ları bu bayrakla geliyor (Ubuntu 22.04'te sorun yok).
Yalnızca PC'deki sanal ortam/araç kopyalarına uygulanır; kart etkilenmez.

Kullanım: python3 araclar/execstack_temizle.py <dosya.so | klasör> ...
"""
import struct
import sys
from pathlib import Path

PT_GNU_STACK, PF_X = 0x6474E551, 0x1


def temizle(p: Path) -> bool:
    b = bytearray(p.read_bytes())
    if b[:4] != b"\x7fELF" or b[4] != 2 or b[5] != 1:  # yalnızca 64-bit little-endian
        return False
    phoff, = struct.unpack_from("<Q", b, 0x20)
    phentsize, phnum = struct.unpack_from("<HH", b, 0x36)
    for i in range(phnum):
        o = phoff + i * phentsize
        ptype, flags = struct.unpack_from("<II", b, o)
        if ptype == PT_GNU_STACK and flags & PF_X:
            struct.pack_into("<I", b, o + 4, flags & ~PF_X)
            p.write_bytes(b)
            return True
    return False


def main():
    for a in sys.argv[1:]:
        p = Path(a)
        for f in ([p] if p.is_file() else sorted(p.rglob("*.so*"))):
            if f.is_file() and not f.is_symlink() and temizle(f):
                print(f"temizlendi: {f}")


if __name__ == "__main__":
    main()
