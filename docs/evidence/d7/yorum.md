# D7 yorumu: İHA sayısı arttıkça ne oluyor? (14 Aralık 2026; 22/22 koşu bitti)

Bütün sayılar `docs/evidence/d7/results.md` dosyasından alındı. O dosyayı `python -m experiments.d7_report` üretiyor; ek hesaplar aşağıda ayrıca belirtildi.

**Deneyin ayarı:**
- AC10_0000 senaryosu, 107 görev, `corrected` mod.
- Ana koşu: kalkış (0,0), sınırsız kapasite.
- 6 İHA yalnızca ana koşuda var (rastgele kalkış ve kapasiteli koşu yok; plan kararı).

**Terimler:**
- **Makespan:** Görevin bitmesi için gereken süre, yani en uzun uçan İHA'nın rota süresi (depoya dönüş dahil).
- **Hızlanma:** T₁/T_N, yani tek İHA'nın süresinin N İHA'nın süresine oranı. İdeal değer N'dir.
- **Verim:** Hızlanma/N. 1 olursa eklenen her İHA tam bir İHA'lık iş yapıyor demektir.

## 1. Hızlanma: getiri nerede azalıyor?

| İHA | Makespan | İdeal T₁/N | Hızlanma | Verim | Eklenen İHA başına kazanç |
|---|---|---|---|---|---|
| 1 | 1812,6 s | — | 1,00 | 1,00 | — |
| 2 | 1075,5 s | 906,3 s | 1,69 | 0,84 | 737,0 s |
| 4 | 538,8 s | 453,2 s | 3,36 | 0,84 | 268,4 s |
| 6 | 440,1 s | 302,1 s | 4,12 | **0,69** | **49,4 s** |

**Getiri 4'ten 6 İHA'ya geçerken belirgin biçimde azalıyor:**
- 2'den 4'e geçişte süre neredeyse tam yarıya indi (%49,9) ve verim 0,84'te kaldı.
- 4'ten 6'ya geçişte süre yalnızca %18,3 kısaldı. İş tam bölünseydi %33 kısalırdı. Verim 0,69'a düştü.
- Eklenen her İHA'nın kazandırdığı süre 268 s'den 49 s'ye indi.
- Bu senaryoda (107 görev, ~10.000 m²) 4 İHA'dan sonra İHA eklemek süreyi az kısaltıyor.

**Neden azalıyor?** 6 İHA'da gerçekleşen 440,1 s ile ideal 302,1 s arasındaki 138 s'lik fark iki parçaya ayrılıyor. Ek hesap: rota süreleri `results_all.json` dosyasındaki `per_uav` alanından.

| İHA | İdeal | İHA başına ortalama rota | En uzun rota (makespan) | Ek yol payı (ort. − ideal) | Dengesizlik payı (en uzun − ort.) |
|---|---|---|---|---|---|
| 4 | 453,2 s | 498,6 s | 538,8 s | 45,4 s | 40,2 s |
| 6 | 302,1 s | 362,4 s | 440,1 s | 60,3 s | 77,7 s |

1. **Ek yol:**
   - Her İHA aynı noktadan kalkıp oraya dönüyor. İHA sayısı arttıkça kalkış–dönüş yolu daha çok tekrarlanıyor.
   - Toplam uçuş süresi 1 İHA'da 1812,6 s, 6 İHA'da 2174,1 s (+%20). Bu fazlalık işin kendisinden gelmiyor, yoldan geliyor.
   - Her İHA'ya düşen iş küçüldükçe yolun payı büyüyor.
2. **Dengesizlik:**
   - 6 İHA'da en uzun rota 440 s, en kısa rota 310 s. En uzun rota ortalamanın 1,21 katı; 4 İHA'da bu oran 1,08'di.
   - Makespan en yavaş İHA'ya bağlı olduğu için dengesizliğin her saniyesi doğrudan kayıp.
   - CBBA'nın amacı bütün İHA'ların toplam puanını en büyük yapmak [Choi 2009; Grøntved vd. 2023 Eq. 6–8]. En uzun rotayı kısaltmak (min-max) gibi bir amacı yok, yani yükü eşitlemeye çalışmıyor.
   - Görevler bölünemediği için de tam eşit dağılım zor. D8'deki şerit bölme bu payı küçültebilir.

**Sonuç:** 6 İHA'da kaybın yarısından fazlası (78 s / 138 s) dengesizlikten geliyor. Kayıp yalnızca fiziksel bir sınır (yol) değil, atama yönteminin amacından da kaynaklanıyor.

## 2. Tur ve mesaj sayısı: uzlaşmanın bedeli

| İHA | Tur | Mesaj | Toplam mesaj | Hesap süresi | Yakınlaşma (<10 m) |
|---|---|---|---|---|---|
| 2 | 65 | 130 | 221,4 KiB | 1144 s | 2 |
| 4 | 133 | 1.596 | 2.768,1 KiB (2,7 MiB) | 4819 s | 27 |
| 6 | 338 | 10.140 | 17.903,4 KiB (17,5 MiB) | 11.022 s | 53 |

**Tur sayısı:**
- 2 → 4 İHA'da tur sayısı ~2 kat arttı (65 → 133); 4 → 6'da 2,5 kat (133 → 338).
- Daha çok İHA, aynı görev için daha çok rakip ve daha çok "teklifi geçildi, demeti bırak" döngüsü demek. Bkz. `docs/sunum_cbba_turlari.md`, Choi 2009 Denklem 6.

**Mesaj sayısı tur sayısından da hızlı büyüyor:**
- Her turda her İHA her komşusuna mesaj gönderiyor, yani tur başına N·(N−1) mesaj gidiyor: 2 İHA'da 2, 4 İHA'da 12, 6 İHA'da 30.
- Tur sayısıyla çarpılınca:
  - 2 → 4 İHA'da 12,3 kat arttı.
  - 4 → 6 İHA'da 6,4 kat arttı.
  - 2'den 6'ya toplam 78 kat.
- Bu tam bağlı ağın bedeli. İletişim kısıtlı bir ağda (ileride iletişim kesintisi deneyleri) tur sayısı daha da artabilir.

**Süre kazancı ile haberleşme bedeli ters yönde gidiyor:** 4'ten 6'ya geçişte süre %18 kısalırken mesaj sayısı 6,4 kat arttı.

**Toplam mesaj boyutu** (bizim ölçü tanımımız, 8 bayt/değer): 6 İHA'da 17,5 MiB. Bir mesaj 107 görevlik y ve z listelerini taşıdığı için ~1,7 KiB.

**Hesap süresi:**
- 6 İHA'da ~3 saat sürdü. Bu koşu tek başına çalıştı; 2 ve 4 İHA koşuları ise 12 paralel koşu arasında çalışmıştı, yani süreler doğrudan karşılaştırılamaz.
- Bu, gerçek İHA'daki karar süresi değil, simülasyonun (Python, tek çekirdek) süresi.

**Yakınlaşma** (iki İHA'nın planlanan rotalarda 10 m'nin altına inmesi):
- 2 İHA'da 2, 4 İHA'da 27, 6 İHA'da 53 kez oldu. 10 m altında geçen toplam süre 6 İHA'da 801 s.
- Aynı alanda daha çok İHA, daha sık yakın geçiş demek. Uçuşta ORCA'nın daha sık devreye gireceğini gösteriyor.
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

## 5. Özet

- **Hızlanma:**
  - 4 İHA'ya kadar iyi (verim 0,84).
  - 6 İHA'da getiri belirgin azalıyor: verim 0,69, eklenen İHA başına kazanç 268 s'den 49 s'ye indi.
  - Kaybın iki kaynağı var: tekrarlanan kalkış–dönüş yolu ve CBBA'nın yükü eşitlememesi. 6 İHA'da ikincisi daha büyük.
- **Uzlaşmanın bedeli süre kazancından çok daha hızlı artıyor:** 2'den 6 İHA'ya süre 2,4 kat kısalırken tur sayısı 5,2 kat, mesaj sayısı 78 kat arttı.
- **Kalkış noktası:** İHA sayısı arttıkça sonucu daha çok etkiliyor. 4 İHA'da yayılma %18. 6 İHA için ölçülmedi.
- **Bütün koşularda çakışma 0 ve 107 görevin hepsi atandı.** CBBA her durumda çakışmasız bir atamaya ulaştı.
- **Hocanın "İHA'lar daha fazla olursa ne olur?" sorusuna kısa cevap:** Bu alan için 4 İHA'dan sonra süre az kısalıyor. Haberleşme yükü ve İHA'ların birbirine yaklaşması ise hızla artıyor.
