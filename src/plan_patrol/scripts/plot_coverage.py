#!/usr/bin/env python3
# Kullanım: ros2 run plan_patrol plot_coverage.py rota1.csv [rota2.csv ...]
# Zaman-oran ve mesafe-oran grafiklerini çizer, grafik.png olarak kaydeder
import csv
import os
import sys

import matplotlib
matplotlib.use('Agg')   # pencere açmadan dosyaya çiz
import matplotlib.pyplot as plt

RENKLER = ['#257de0', '#f47230', '#00b894', '#f2a600']


def oku(dosya):
    zaman, mesafe, oran = [], [], []
    with open(dosya) as f:
        for satir in csv.DictReader(f):
            zaman.append(float(satir['zaman_s']))
            mesafe.append(float(satir['mesafe_m']))
            oran.append(100 * float(satir['oran']))
    return zaman, mesafe, oran


def ciz(ax, kayitlar, sutun, baslik, x_adi):
    for (isim, veri), renk in zip(kayitlar, RENKLER):
        x, y = veri[sutun], veri[2]
        ax.plot(x, y, color=renk, linewidth=2, label=isim)
        ax.plot(x[-1], y[-1], 'o', color=renk, markersize=8, markeredgecolor='white', markeredgewidth=2)
        ax.annotate(f'%{y[-1]:.1f}', (x[-1], y[-1]), xytext=(0, 9), textcoords='offset points', ha='center', color='#191919')

    ax.set_title(baslik, loc='left', color='#191919')
    ax.set_xlabel(x_adi, color='#666666')
    ax.set_ylabel('Görülen alan (%)', color='#666666')
    ax.set_xlim(left=0)
    ax.set_ylim(0, 105)
    ax.margins(x=0.08)
    ax.grid(axis='y', color='#e6e6e6', linewidth=0.8)
    ax.set_axisbelow(True)
    ax.tick_params(colors='#666666', length=0)
    for kenar in ['top', 'right', 'left']:
        ax.spines[kenar].set_visible(False)
    ax.spines['bottom'].set_color('#cccccc')
    if len(kayitlar) > 1:
        ax.legend(frameon=False, loc='upper left')


def main():
    dosyalar = sys.argv[1:]
    if not 1 <= len(dosyalar) <= len(RENKLER):
        sys.exit(f'Kullanim: plot_coverage.py rota1.csv [rota2.csv ...]  (en fazla {len(RENKLER)} kayit)')

    kayitlar = [(os.path.splitext(os.path.basename(d))[0], oku(d)) for d in dosyalar]

    fig, (sol, sag) = plt.subplots(1, 2, figsize=(12, 4.5))
    ciz(sol, kayitlar, 0, 'Zamana göre görülen alan', 'Zaman (s)')
    ciz(sag, kayitlar, 1, 'Mesafeye göre görülen alan', 'Kat edilen mesafe (m)')
    fig.tight_layout(w_pad=3)
    fig.savefig('grafik.png', dpi=150)

    print(f'{"kayit":<12}{"sure (s)":>10}{"mesafe (m)":>12}{"gorulen (%)":>13}')
    for isim, (zaman, mesafe, oran) in kayitlar:
        print(f'{isim:<12}{zaman[-1]:>10.1f}{mesafe[-1]:>12.1f}{oran[-1]:>13.1f}')
    print('grafik.png kaydedildi')


if __name__ == '__main__':
    main()
