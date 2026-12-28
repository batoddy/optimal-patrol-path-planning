#!/usr/bin/env python3
# Kullanım: ros2 run plan_patrol plot_coverage.py rota1.csv [rota2.csv ...]
# Zaman-oran ve mesafe-oran grafiklerini çizer, grafik.png olarak kaydeder
import csv
import os
import sys

import matplotlib
matplotlib.use('Agg')   # pencere açmadan dosyaya çiz
import matplotlib.pyplot as plt

COLORS = ['#257de0', '#f47230', '#00b894', '#f2a600']


def read_record(file):
    time, distance, ratio = [], [], []
    with open(file) as f:
        for row in csv.DictReader(f):
            time.append(float(row['zaman_s']))
            distance.append(float(row['mesafe_m']))
            ratio.append(100 * float(row['oran']))
    return time, distance, ratio


def draw(ax, records, column, title, x_label):
    for (name, data), color in zip(records, COLORS):
        x, y = data[column], data[2]
        ax.plot(x, y, color=color, linewidth=2, label=name)
        ax.plot(x[-1], y[-1], 'o', color=color, markersize=8, markeredgecolor='white', markeredgewidth=2)
        ax.annotate(f'%{y[-1]:.1f}', (x[-1], y[-1]), xytext=(0, 9), textcoords='offset points', ha='center', color='#191919')

    ax.set_title(title, loc='left', color='#191919')
    ax.set_xlabel(x_label, color='#666666')
    ax.set_ylabel('Görülen alan (%)', color='#666666')
    ax.set_xlim(left=0)
    ax.set_ylim(0, 105)
    ax.margins(x=0.08)
    ax.grid(axis='y', color='#e6e6e6', linewidth=0.8)
    ax.set_axisbelow(True)
    ax.tick_params(colors='#666666', length=0)
    for side in ['top', 'right', 'left']:
        ax.spines[side].set_visible(False)
    ax.spines['bottom'].set_color('#cccccc')
    if len(records) > 1:
        ax.legend(frameon=False, loc='upper left')


def main():
    files = sys.argv[1:]
    if not 1 <= len(files) <= len(COLORS):
        sys.exit(f'Kullanim: plot_coverage.py rota1.csv [rota2.csv ...]  (en fazla {len(COLORS)} kayit)')

    records = [(os.path.splitext(os.path.basename(d))[0], read_record(d)) for d in files]

    fig, (left, right) = plt.subplots(1, 2, figsize=(12, 4.5))
    draw(left, records, 0, 'Zamana göre görülen alan', 'Zaman (s)')
    draw(right, records, 1, 'Mesafeye göre görülen alan', 'Kat edilen mesafe (m)')
    fig.tight_layout(w_pad=3)
    fig.savefig('grafik.png', dpi=150)

    print(f'{"kayit":<12}{"sure (s)":>10}{"mesafe (m)":>12}{"gorulen (%)":>13}')
    for name, (time, distance, ratio) in records:
        print(f'{name:<12}{time[-1]:>10.1f}{distance[-1]:>12.1f}{ratio[-1]:>13.1f}')
    print('grafik.png kaydedildi')


if __name__ == '__main__':
    main()
