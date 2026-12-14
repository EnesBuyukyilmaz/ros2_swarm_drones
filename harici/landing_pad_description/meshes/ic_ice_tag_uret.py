#!/usr/bin/env python3
"""
Ic ice (recursive) AprilTag dokusu uretir: tagCustom48h12 buyuk tag + ortasindaki 2x2 hucrelik
bosluga ayni aileden kucuk tag. Pad dokusu 0.99 m'yi kaplar (eski 36h11 dokusu gibi 10 hucre).

  buyuk tag : hucre 0.099 m, algilama karesi (6 hucre) 0.594 m   -> apriltag 'size' 0.594
  kucuk tag : hucre 0.0198 m, algilama karesi 0.1188 m            -> apriltag 'size' 0.1188
  ikisi ayni merkezde ve ayni yonde: kucugun pozu = buyugun pozu (pad merkezi)

Cizim apriltag.c apriltag_to_image ile ayni: hucreler varsayilan siyah, 6x6'lik beyaz cerceve
(reversed border), veri bitleri (bit_x, bit_y) beyaz; satir = y, sutun = x.

  python3 ic_ice_tag_uret.py <buyuk_id> <kucuk_id> <cikti.png>
  python3 ic_ice_tag_uret.py 0 100 tagCustom48h12_ic_00000.png
"""
import re
import sys

from PIL import Image

KAYIT = 2048                      # dokunun kenari (2 nin kuvveti; Gazebo/Ogre icin) [px]
AILE = '/home/enes/aprilTag/apriltag/tagCustom48h12.c'
PIKSEL = 2000                     # cizim [px]: buyuk hucre 200 px, kucuk hucre 40 px; kayit KAYIT px


def aile_oku(yol=AILE):
    s = open(yol).read()
    kodlar = [int(c, 16) for c in re.findall(r'0x([0-9a-f]+)UL', s)]
    bx = {int(a): int(b) for a, b in re.findall(r'tf->bit_x\[(\d+)\] = (-?\d+);', s)}
    by = {int(a): int(b) for a, b in re.findall(r'tf->bit_y\[(\d+)\] = (-?\d+);', s)}
    nbits = int(re.search(r'nbits = (\d+)', s).group(1))
    wb = int(re.search(r'width_at_border = (\d+)', s).group(1))
    tw = int(re.search(r'total_width = (\d+)', s).group(1))
    return kodlar, [bx[i] for i in range(nbits)], [by[i] for i in range(nbits)], wb, tw


def hucreler(kod, bx, by, wb, tw):
    """tw x tw hucre (0 siyah, 1 beyaz); apriltag_to_image ile ayni"""
    g = [[0] * tw for _ in range(tw)]
    wbw = wb                       # reversed border: beyaz cerceve genisligi = width_at_border
    wbs = (tw - wbw) // 2
    for i in range(wbw - 1):
        g[wbs][wbs + i] = 1
        g[wbs + i][tw - 1 - wbs] = 1
        g[tw - 1 - wbs][wbs + i + 1] = 1
        g[wbs + 1 + i][wbs] = 1
    bs = (tw - wb) // 2
    n = len(bx)
    for i in range(n):
        if kod & (1 << (n - i - 1)):
            g[by[i] + bs][bx[i] + bs] = 1
    return g


def ciz(img, g, x0, y0, hucre):
    px = img.load()
    for r, satir in enumerate(g):
        for c, v in enumerate(satir):
            renk = 255 if v else 0
            for y in range(y0 + r * hucre, y0 + (r + 1) * hucre):
                for x in range(x0 + c * hucre, x0 + (c + 1) * hucre):
                    px[x, y] = renk


def uret(buyuk_id, kucuk_id, cikti):
    kodlar, bx, by, wb, tw = aile_oku()
    hucre = PIKSEL // tw
    img = Image.new('L', (PIKSEL, PIKSEL), 0)
    ciz(img, hucreler(kodlar[buyuk_id], bx, by, wb, tw), 0, 0, hucre)
    # ortadaki 2x2 hucrelik bosluk (veri ve cerceve disi): kucuk tag tam oraya
    kucuk_hucre = 2 * hucre // tw
    bas = (tw // 2 - 1) * hucre
    ciz(img, hucreler(kodlar[kucuk_id], bx, by, wb, tw), bas, bas, kucuk_hucre)
    img.resize((KAYIT, KAYIT), Image.NEAREST).save(cikti)      # eski doku gibi 2048 px gri ton
    print(f'{cikti}: buyuk ID {buyuk_id}, kucuk ID {kucuk_id}, {PIKSEL} px')


if __name__ == '__main__':
    uret(int(sys.argv[1]), int(sys.argv[2]), sys.argv[3])
