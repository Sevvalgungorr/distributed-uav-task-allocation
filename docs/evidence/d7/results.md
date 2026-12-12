# D7 — İHA sayısı ve bitiş süresi (AC10_0000.json, 107 görev, mod corrected)

Bizim genişletmemiz (makalede yok). Plan: docs/cbba_plan.md "D7 ve D8". Koşular: `python -m experiments.d7_runner` (commit 300bc62), her koşu `experiments/results/d7/runs/`; tablo ve şekiller `python -m experiments.d7_report`.

- Makespan = en uzun İHA rota süresi (depoya dönüş dahil, K12). Çakışma = aynı görev birden çok İHA'da.
- Mesaj = tur × N × (N−1) (tam bağlı ağ). Boyut: bizim ölçü tanımımız, 8 bayt/değer, mesaj = 8·2·n_görev + 16·N bayt.
- Yakınlaşma: rotalar hız modeliyle, ortak kalkıştan aynı anda; iki İHA 10 m'nin üstündeyken altına inerse 1 sayılır; ilk ayrılma ve depoya dönüş dahil değil; yatay mesafe (irtifa katmanı yok).
- Hesap süresi duvar saati, tek çekirdek; koşular paralel çalıştı (en fazla 12), makine yükü süreyi etkiler.

> **ARA RAPOR.** Henüz bitmemiş koşular: `ana_n6` (6 İHA). Bu koşular sürüyor; tablo ve şekiller yalnızca bitmiş koşuları içeriyor, bitince rapor yeniden üretilecek.

## Ana koşu: ortak kalkış (0,0), sınırsız kapasite

| İHA | Kapasite | Makespan (s) | Toplam uçuş (s) | Tur | Çakışma | Atanan / 107 | Mesaj | Toplam mesaj (KiB) | Hesap süresi (s) | Yakınlaşma (<10 m) | 10 m altı süre (s) | Hızlanma T₁/T_N | Verim |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | sınırsız | 1812,6 | 1812,6 | 1 | 0 | 107 | 0 | 0,0 | 34 | 0 | 0,0 | 1,00 | 1,00 |
| 2 | sınırsız | 1075,5 | 1865,1 | 65 | 0 | 107 | 130 | 221,4 | 1144 | 2 | 15,6 | 1,69 | 0,84 |
| 4 | sınırsız | 538,8 | 1994,4 | 133 | 0 | 107 | 1596 | 2768,1 | 4819 | 27 | 228,8 | 3,36 | 0,84 |

### İHA eklemenin kazancı

| Geçiş | Makespan kazancı (s) | Kazanç (%) | Eklenen İHA başına kazanç (s) | Mesaj artışı (kat) |
|---|---|---|---|---|
| 1 → 2 | 737,0 | 40,7 | 737,0 | - |
| 2 → 4 | 536,7 | 49,9 | 268,4 | 12,3 |

### Tekrarlanabilirlik (ilk koşu kesintide kaybolmuştu)

| İHA | İlk koşu: makespan / tur | Yeni koşu: makespan / tur | Aynı mı |
|---|---|---|---|
| 1 | 1812,6 s / 1 | 1812,6 s / 1 | evet |
| 2 | 1075,5 s / 65 | 1075,5 s / 65 | evet |

## Ek koşu: makale kapasiteleri (2 İHA 1200 s [G §V-A], 1500 s [G Fig. 4]; 4 İHA 750 s [G Fig. 4–5])

| İHA | Kapasite | Makespan (s) | Toplam uçuş (s) | Tur | Çakışma | Atanan / 107 | Mesaj | Toplam mesaj (KiB) | Hesap süresi (s) | Yakınlaşma (<10 m) | 10 m altı süre (s) | Hızlanma T₁/T_N | Verim |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 2 | 1200 s | 1090,1 | 1868,2 | 43 | 0 | 107 | 86 | 146,5 | 507 | 3 | 23,7 | - | - |
| 2 | 1500 s | 1075,5 | 1865,1 | 59 | 0 | 107 | 118 | 201,0 | 989 | 2 | 15,6 | - | - |
| 4 | 750 s | 534,4 | 1978,2 | 77 | 0 | 107 | 924 | 1602,6 | 794 | 27 | 244,9 | - | - |

## Duyarlılık: 5 rastgele ortak kalkış (K4, tohum 1352323), sınırsız kapasite, 1/2/4 İHA

Kalkış noktaları: (84.36, 52.61); (20.90, 68.32); (22.90, 4.79); (80.49, 77.67); (23.83, 39.19)

| İHA | Makespan en az (s) | ortanca (s) | en çok (s) | Hızlanma ortanca |
|---|---|---|---|---|
| 1 | 1793,1 | 1815,6 | 1826,3 | 1,00 |
| 2 | 947,2 | 1016,0 | 1025,7 | 1,78 |
| 4 | 509,6 | 576,7 | 613,0 | 3,15 |

Aşağıdaki satırlar kalkış noktası sırasıyla (yukarıdaki listeye göre 1.–5.), her kalkış için 1/2/4 İHA.

| İHA | Kapasite | Makespan (s) | Toplam uçuş (s) | Tur | Çakışma | Atanan / 107 | Mesaj | Toplam mesaj (KiB) | Hesap süresi (s) | Yakınlaşma (<10 m) | 10 m altı süre (s) | Hızlanma T₁/T_N | Verim |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | sınırsız | 1793,1 | 1793,1 | 1 | 0 | 107 | 0 | 0,0 | 42 | 0 | 0,0 | 1,00 | 1,00 |
| 2 | sınırsız | 1016,0 | 1840,7 | 60 | 0 | 107 | 120 | 204,4 | 1132 | 3 | 26,9 | 1,76 | 0,88 |
| 4 | sınırsız | 509,6 | 1911,8 | 118 | 0 | 107 | 1416 | 2455,9 | 4338 | 22 | 244,5 | 3,52 | 0,88 |
| 1 | sınırsız | 1817,7 | 1817,7 | 1 | 0 | 107 | 0 | 0,0 | 43 | 0 | 0,0 | 1,00 | 1,00 |
| 2 | sınırsız | 947,2 | 1847,9 | 60 | 0 | 107 | 120 | 204,4 | 1145 | 4 | 37,0 | 1,92 | 0,96 |
| 4 | sınırsız | 576,7 | 1913,3 | 124 | 0 | 107 | 1488 | 2580,8 | 4633 | 14 | 141,4 | 3,15 | 0,79 |
| 1 | sınırsız | 1826,3 | 1826,3 | 1 | 0 | 107 | 0 | 0,0 | 43 | 0 | 0,0 | 1,00 | 1,00 |
| 2 | sınırsız | 1025,7 | 1864,3 | 64 | 0 | 107 | 128 | 218,0 | 1105 | 5 | 22,2 | 1,78 | 0,89 |
| 4 | sınırsız | 583,1 | 1991,6 | 133 | 0 | 107 | 1596 | 2768,1 | 5145 | 22 | 156,8 | 3,13 | 0,78 |
| 1 | sınırsız | 1810,6 | 1810,6 | 1 | 0 | 107 | 0 | 0,0 | 42 | 0 | 0,0 | 1,00 | 1,00 |
| 2 | sınırsız | 1020,7 | 1853,7 | 129 | 0 | 107 | 258 | 439,4 | 2429 | 1 | 8,0 | 1,77 | 0,89 |
| 4 | sınırsız | 562,0 | 1900,8 | 98 | 0 | 107 | 1176 | 2039,6 | 4009 | 12 | 94,8 | 3,22 | 0,81 |
| 1 | sınırsız | 1815,6 | 1815,6 | 1 | 0 | 107 | 0 | 0,0 | 43 | 0 | 0,0 | 1,00 | 1,00 |
| 2 | sınırsız | 974,8 | 1811,1 | 60 | 0 | 107 | 120 | 204,4 | 975 | 2 | 8,1 | 1,86 | 0,93 |
| 4 | sınırsız | 613,0 | 1909,2 | 108 | 0 | 107 | 1296 | 2247,8 | 4557 | 22 | 331,2 | 2,96 | 0,74 |
