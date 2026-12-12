# D7 ara yorum: İHA sayısı arttıkça ne oluyor? (12 Aralık 2026)

> **ARA YORUM.** 1, 2 ve 4 İHA'nın bütün koşuları bitti. **6 İHA koşusu (`ana_n6`) hâlâ sürüyor.** O koşu bitince tablo, şekiller ve bu yorum güncellenecek.

Sayıların hepsi `docs/evidence/d7/results.md` dosyasından alındı. O dosyayı `python -m experiments.d7_report` üretiyor.

**Deneyin ayarı:**
- AC10_0000 senaryosu, 107 görev, `corrected` mod.
- Ana koşu: kalkış (0,0), sınırsız kapasite.

**Terimler:**
- **Makespan:** Görevin bitmesi için gereken süre, yani en uzun uçan İHA'nın rota süresi (depoya dönüş dahil).
- **Hızlanma:** T₁/T_N, yani tek İHA'nın süresinin N İHA'nın süresine oranı. İdeal değer N'dir.
- **Verim:** Hızlanma/N. 1 olursa eklenen her İHA tam bir İHA'lık iş yapıyor demektir.

## 1. Hızlanma: İHA eklemek süreyi ne kadar kısalttı?

| İHA | Makespan | Hızlanma | Verim |
|---|---|---|---|
| 1 | 1812,6 s | 1,00 | 1,00 |
| 2 | 1075,5 s | 1,69 | 0,84 |
| 4 | 538,8 s | 3,36 | 0,84 |

**1 → 2 İHA:**
- Süre %40,7 kısaldı. İdeal kısalma %50 olurdu (iş tam ikiye bölünseydi).
- Bir kayıp var: iki İHA da aynı noktadan kalkıyor ve oraya dönüyor, alanın uzak köşesine giden yol iki kez uçuluyor.
- Toplam uçuş süresi (iki İHA'nın süreleri toplamı) 1812,6 s'den 1865,1 s'ye çıktı (+%2,9).
- İşin iki İHA'ya tam eşit bölünmemesi de payı olabilecek bir etken. Şeritler bölünemiyor; bu D8'in konusu.

**2 → 4 İHA:**
- Süre %49,9 kısaldı, yani neredeyse tam ikiye indi. Eklenen her İHA ortalama 268 s kazandırdı.
- Verim 2 İHA'daki gibi 0,84'te kaldı.
- Sonuç: 4 İHA'ya kadar İHA eklemenin getirisi düşmedi.
- Toplam uçuş süresi 1994,4 s'ye çıktı (1 İHA'ya göre +%10). Daha çok İHA, daha çok kalkış ve dönüş yolu demek.

**Getirinin nerede düştüğü henüz söylenemez.** Bunu 6 İHA sonucu gösterecek. Bekleme nedeni: 6 İHA'da her İHA'ya ~18 görev düşüyor ve kalkış–dönüş yolunun toplam süredeki payı büyüyor.

## 2. Tur ve mesaj sayısı: uzlaşmanın bedeli

| İHA | Tur | Mesaj | Toplam mesaj (KiB) | Hesap süresi |
|---|---|---|---|---|
| 2 | 65 | 130 | 221,4 | 1144 s |
| 4 | 133 | 1596 | 2768,1 | 4819 s |

**Tur sayısı:**
- İHA sayısı ikiye katlanınca uzlaşma için gereken tur sayısı da yaklaşık ikiye katlandı (65 → 133).
- Daha çok İHA, aynı görev için daha çok rakip ve daha çok "teklifi geçildi, demeti bırak" döngüsü demek. Bkz. `docs/sunum_cbba_turlari.md`, Choi 2009 Denklem 6.

**Mesaj sayısı 12,3 kat arttı:**
- Her turda her İHA her komşusuna mesaj gönderiyor, yani tur başına N·(N−1) mesaj gidiyor: 2 İHA'da 2, 4 İHA'da 12. Bu tek başına 6 kat.
- Tur sayısının iki katına çıkması da eklenince toplam artış ~12 kat oluyor.
- Mesaj sayısı İHA sayısıyla doğrusaldan çok daha hızlı büyüyor. Bu tam bağlı ağın bedeli. İletişim kısıtlı bir ağda (ileride iletişim kesintisi deneyleri) tur sayısı artabilir.

**Toplam mesaj boyutu (bizim ölçü tanımımız, 8 bayt/değer):**
- 221 KiB'tan 2,7 MiB'a çıktı.
- Bir mesaj 107 görevlik y ve z listelerini taşıdığı için ~1,7 KiB.

**Hesap süresi:**
- 4 İHA'da ~80 dakika sürdü.
- Python, tek çekirdek; 12 koşu aynı anda çalıştığı için süre makinenin yüküne de bağlı.
- Bu, gerçek İHA'daki karar süresi değil, simülasyonun süresi.

**Yakınlaşma** (iki İHA'nın planlanan rotalarda 10 m'nin altına inmesi):
- 2 İHA'da 2 kez oldu, 4 İHA'da 27 kez.
- Aynı alanda daha çok İHA, daha sık yakın geçiş demek. Uçuşta ORCA katmanının (A6.2) daha çok devreye gireceğini gösteriyor.
- CBBA atamayı yaparken bu mesafeyi hesaba katmıyor (bilinen sınırlılık).

## 3. Rastgele kalkışlar: sonuç kalkış noktasına ne kadar bağlı?

5 rastgele ortak kalkış noktası kullanıldı (K4 kuralı, tohum 1352323).

| İHA | Makespan aralığı | Yayılma (ortancaya göre) | Hızlanma aralığı | Tur aralığı |
|---|---|---|---|---|
| 1 | 1793,1 – 1826,3 s | %1,8 | — | 1 |
| 2 | 947,2 – 1025,7 s | %7,7 | 1,76 – 1,92 | 60 – 129 |
| 4 | 509,6 – 613,0 s | %17,9 | 2,96 – 3,52 | 98 – 133 |

**Kalkış noktası 1 İHA'da neredeyse önemsiz** (%1,8). Tek İHA her durumda bütün şeritleri uçuyor; yalnızca ilk ve son yol değişiyor.

**İHA sayısı arttıkça kalkış noktasının etkisi büyüyor:**
- 4 İHA'da en iyi ve en kötü kalkış arasında ~100 s fark var.
- Nedeni: Toplam süre küçüldükçe kalkış–dönüş yolunun payı büyüyor. Hangi İHA'nın uzak köşeye gideceği de kalkış noktasına bağlı.

**Ana kalkış (0,0) özel bir nokta değil:**
- 2 İHA'da 1075,5 s ile rastgele kalkışların hepsinden kötü.
- 4 İHA'da 538,8 s ile ikinci en iyi.
- Sonuç: Tek bir kalkış noktasının sonucu genelleştirilmemeli. Raporda aralık da verilmeli.

**Tur sayısı da kalkışa göre değişiyor:**
- 2 İHA'da tur sayısı genellikle 60–65.
- Bir kalkışta (4. nokta) 129 tur sürdü, ama makespan sıradan çıktı (1020,7 s).
- Neden 129 tur sürdüğü incelenmedi (doğrulanmalı).

## 4. Kapasiteli ek koşular (makalenin değerleri)

Sınırsız koşuyla aynı kalkış (0,0), ama makaledeki uçuş süresi sınırları kullanıldı [Grøntved vd. 2023].

| Koşu | Makespan | Tur | Sınırsızla karşılaştırma |
|---|---|---|---|
| 2 İHA, 1200 s | 1090,1 s | 43 | %1,4 daha uzun, 22 tur daha az |
| 2 İHA, 1500 s | 1075,5 s | 59 | aynı süre, 6 tur daha az |
| 4 İHA, 750 s | 534,4 s | 77 | %0,8 daha kısa, 56 tur daha az |

**Gözlem:** Kapasite sınırı makespan'i neredeyse değiştirmedi, ama uzlaşmayı belirgin biçimde hızlandırdı. Örneğin 4 İHA'da 133 tur yerine 77 tur sürdü.

**Olası açıklama (doğrulanmadı):** Sınır, bir İHA'nın demetine alabileceği görev sayısını kısıtlıyor. Daha küçük demette daha az "bırak–yeniden teklif ver" döngüsü olur.

4 İHA'da sınırlı koşunun biraz daha iyi çıkması şaşırtıcı değil. CBBA açgözlü (her adımda en iyi görünen görevi ekleyen) bir yöntem ve en iyi atamayı garanti etmiyor. Sınır, onu farklı ve bu örnekte biraz daha iyi bir atamaya götürmüş.

## 5. Özet (ara)

- **Hızlanma:** 4 İHA'ya kadar iyi. Verim 0,84 ve 2'den 4'e geçişte düşmedi. Getirinin nerede azaldığını 6 İHA gösterecek.
- **Uzlaşmanın bedeli hızlı artıyor:**
  - İHA sayısı ikiye katlanınca tur sayısı ~2 kat, mesaj sayısı ~12 kat arttı.
  - Süre kazancı ise ~2 kat.
  - Ölçeklenebilirlik sorununun ilk işareti süre değil, haberleşme yükü.
- **Kalkış noktası:** İHA sayısı arttıkça sonucu daha çok etkiliyor. 4 İHA'da yayılma %18.
- **Bütün koşularda çakışma 0 ve bütün görevler atandı (107/107).** CBBA her durumda çakışmasız bir atamaya ulaştı.
