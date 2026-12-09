# CBBA tur tur: 8 görevlik uçuş örneği (sunum notu)

**Şekiller:**
- `docs/figures/cbba_rounds_8task.png`: bütün turlar.
- `docs/figures/cbba_rounds_8task_sunum.png`: slayt sürümü (tur 1, 4, 8 ve nihai atama).

**Kaynak:** Bütün sayılar `python -m tools.cbba_figures --only explain` çıktısından alındı. Betik, turları CBBA kodunun kendi sırasıyla (`swarm_core/network.run_round`) yürütüyor ve sonucun `run_cbba` ile aynı olduğunu kontrol ediyor.

**Ayar:**
- Görevler 1, 2, 3, 4, 25, 41, 43, 44 (Gazebo'da uçulan CBBA örneği).
- İki İHA: İHA-1 (0,0)'dan, İHA-2 (0,3)'ten kalkıyor.
- `corrected` mod, kapasite 1200 s [Grøntved vd. 2023 §V-A].

**Terimler:**
- **Teklif:** Görevi rotaya eklemenin İHA'ya kazandıracağı puan (marjinal puan). Puan λ^τ ile hesaplanır: λ = 0,95, τ = göreve varış süresi [Grøntved vd. 2023 Eq. 6, 8]. Yakın görev büyük, uzak görev küçük puan getirir.
- **Demet:** İHA'nın üstlenmek istediği görevler, eklenme sırasıyla.
- **Uzlaşma:** İHA'lar birbirine "hangi görevi kim, kaç puanla kazanıyor" bilgisini gönderir. Bu bilgi kazanan teklifler (y), kazananlar (z) ve zaman damgalarıdır. Her İHA bu mesajı Choi 2009'un Tablo I kurallarıyla kendi bilgisine işler.
- **Çakışma:** O turda iki İHA'nın aynı görevi demetine alması.

## Tur tur

**Tur 1 (çakışma 8).**
- İki İHA da 8 görevin hepsini demetine alıyor.
- İHA-2'nin teklifi her görevde biraz daha yüksek (ör. görev 1'de 0,266'ya karşı 0,258). Görevlerin hepsi kalkış noktalarının kuzeyinde; İHA-2 3 m kuzeyden kalktığı için her göreve biraz daha erken varıyor.
- Uzlaşmada İHA-1 her görevde kaybediyor (Tablo I satır 1: iki İHA da kendini kazanan sanıyorsa yüksek teklif kazanır). Kaybettiği ilk görev demetinin ilk görevi olduğu için bütün demetini bırakıyor.
- İHA-2 hiçbir şey kaybetmiyor ve o tur için uzlaşmış sayılıyor (yakınsayan 1/2).

**Tur 2 (çakışma 8): uzlaşma satırının boşaldığı tur.**
- İHA-1 demetini yeniden kuruyor. Bu kez önce görev 2'yi alıyor (0,215). Görev 2 rotadayken görev 1'in değeri 0,284'e çıkıyor ve İHA-2'nin bilinen 0,266'lık teklifini geçiyor.
- Uzlaşmada iki İHA da birer görev kaybediyor:
  - İHA-1 görev 2'yi kaybediyor (0,250 > 0,215).
  - İHA-2 görev 1'i kaybediyor (0,284 > 0,266).
- İkisinde de kaybedilen görev **demetin ilk görevi**. Bu yüzden ikisi de bütün demetini bırakıyor ve sonraki görevlerin kazanan bilgisini siliyor. Ayrıntısı aşağıda.

**Tur 3 (çakışma 7).**
- İHA-1, görev 1'i yeniden 0,258 ile istiyor. Ama İHA-2, görev 2'den sonra görev 1'e 0,294 veriyor ve İHA-1 görev 1'i kaybediyor. Görev 1 İHA-1'in demetinde ilk sırada olduğu için İHA-1 yine bütün demetini bırakıyor.
- İHA-2 görev 2 ve 1'i tutuyor. Görev 3'te İHA-1'in teklifi çok az daha yüksek (0,210 > 0,209), bu yüzden İHA-2 görev 3'ü ve ondan sonra eklediklerini bırakıyor. Demeti [2, 1] kalıyor.

**Tur 4 (çakışma 5).**
- İHA-1 artık görev 1 ve 2'nin İHA-2'de olduğunu biliyor ve öbür gruba yöneliyor: 25 (0,209), 44, 43, 41; sonuna 3 ve 4'ü ekliyor.
- İHA-2: [2, 1, 4, 25, 44, 43, 41].
- Uzlaşma:
  - İHA-1 yalnızca görev 4'ü kaybediyor (0,194 > 0,019). Görev 4 demetinin sonunda olduğu için yalnızca onu bırakıyor.
  - İHA-2 görev 25'i kaybediyor (0,209 > 0,085). 25 ve ondan sonraki 44, 43, 41'i bırakıyor.
- İki grup ilk kez burada ayrılıyor.

**Tur 5 (çakışma 4).**
- İHA-1 görev 3'ü İHA-2'ye kaptırıyor (0,159 > 0,022) ve yalnızca 3'ü bırakıyor (demetin sonu).
- İHA-2 görev 44'ü kaybediyor (0,137 > 0,049) ve 44, 43, 41'i bırakıyor.
- Demetler: İHA-1 [25, 44, 43, 41], İHA-2 [2, 1, 4, 3]. Bunlar nihai demetler.

**Tur 6 (çakışma 2) ve Tur 7 (çakışma 1).**
- İHA-2 önce 43 ve 41'e (0,046 ve 0,038), sonra yalnızca 41'e (0,045) yeniden teklif veriyor.
- Nedeni: Önceki turda bu görevler kaybedilen görevden sonra geldiği için kazanan bilgileri silinmişti. İHA-2 İHA-1'in teklifini bilmiyor ve deniyor.
- İHA-1'in teklifleri yüksek (43'te 0,115, 41'de 0,095), bu yüzden İHA-2 her seferinde bırakıyor.
- İHA-1 bu turlarda hiçbir şey kaybetmiyor (yakınsayan 1/2).

**Tur 8 (çakışma 0).**
- İki İHA da hiçbir görev kaybetmiyor ve aynı tabloyu biliyor (yakınsayan 2/2). Algoritma burada duruyor.
- **Nihai atama:**
  - İHA-1: 25, 44, 43, 41 (rota 161,1 s).
  - İHA-2: 1, 2, 4, 3 (rota 116,1 s); 1 ve 2 şeridin tersinden uçuluyor.

## Hocanın sorabileceği soru: 2. turdan sonra uzlaşma satırı neden boşaldı?

**Kısa cevap:** Bir İHA, demetindeki bir görevde teklifi geçilince o görevi **ve demette ondan sonra eklediği bütün görevleri** bırakır. Bu sonraki görevlerin kazanan bilgisini de siler. 2. turda iki İHA da demetinin **ilk** görevini kaybetti. Bu yüzden ikisi de bütün demetini bıraktı ve elinde yalnızca kaybettiği tek görevin bilgisi kaldı.

**Kural (Choi, Brunet, How 2009, §IV-B "Phase 2: Conflict Resolution", Denklem 6; PDF s. 6):**
- n̄ = demette kazananı artık kendisi olmayan ilk görevin sırası.
- n > n̄ olan görevlerin y (kazanan teklif) ve z (kazanan) değerleri sıfırlanır: y = 0, z = ∅.
- n ≥ n̄ olan görevler demetten çıkar.

Makalenin gerekçesi (aynı bölüm): bir görev kaybedilince *"the marginal score values for the tasks added to the bundle after this task are no longer valid. Therefore, the agent also needs to release all the tasks added after the outbid task."* Ve: *"the winning bid and the winning agent for the tasks added after b_{i,n̄} are reset, because removal of b_{i,n̄} can change scores for all the ensuing tasks."*

**Sade dille:**
- İHA-1, görev 1'e 0,284 teklif verirken bunu "görev 2 zaten rotamda" diye hesapladı.
- Görev 2 elinden gidince bu teklif geçersiz kaldı. Sonraki görevlerin bütün teklifleri de aynı varsayıma dayanıyordu.
- Eski, geçersiz bir teklifle yarışmaya devam etmek yanlış atamaya götürebilir. Bu yüzden CBBA bu bilgileri bilerek siler ve İHA bir sonraki turda doğru bilgiyle yeniden teklif verir.

**Bu turdaki kayıtlar (betik çıktısı):**
- **İHA-1:**
  - Demeti [2, 1, 3, 4, 25, 44, 43, 41].
  - Görev 2 için Tablo I satır 1 → güncelle (İHA-2 0,250 > 0,215).
  - Görev 2 demetin ilki (n̄ = 0), bu yüzden 8 görevin hepsi bırakıldı.
  - Bildiği kazanan yalnızca görev 2 → İHA-2. Görev 1 dahil diğerleri "–", çünkü görev 1 demette görev 2'den sonra eklenmişti ve sıfırlandı.
- **İHA-2:**
  - Demeti [1, 2, 3, 4, 25, 44, 43, 41].
  - Görev 1 için satır 1 → güncelle (İHA-1 0,284 > 0,266).
  - Görev 1 demetin ilki, bu yüzden hepsi bırakıldı.
  - Bildiği kazanan yalnızca görev 1 → İHA-1.

**Tablo I satırları** (Choi 2009 Tablo I, PDF s. 7; bu örnekte kullanılanlar, k gönderen, i alıcı):
- **Satır 1:** İkisi de kendini kazanan biliyor → yüksek teklif kazanır (alıcı güncelle ya da bırak).
- **Satır 2:** Gönderen kendini kazanan biliyor, alıcı da onu kazanan biliyor → güncelle (bilgiyi tazele).
- **Satır 5:** Gönderen alıcıyı kazanan biliyor, alıcı da kendini → değişiklik yok.

**Ek gözlem (tur 6–7):** Silinen bilgi sonradan geri öğreniliyor. İHA-2, görev 43 ve 41'in kazananını unuttuğu için bu görevlere iki tur daha teklif verdi ve her seferinde kaybetti. Bu silme kuralının bedeli. 8 görevde 8 tur sürdü.

**Ayrıntılı kayıt:** `python -m tools.cbba_figures --only explain` her tur için demetleri, teklifleri, her görevde uygulanan Tablo I satırını ve bırakılan görevleri yazdırır.
