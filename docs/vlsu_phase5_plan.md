# Faz 5 karar notu: gerçek VRF ve vektör datapath'i

**Tarih:** 1 Ocak 2027. **Hız tabanı:** `a24ac6a7a` (vL1D burada donduruldu). **Durum:** dört karar onaylandı, adım 1 ve 2 bitti. Adım 3 ayrı onay bekliyor; adım 2'nin sentezi henüz alınmadı.
**[Ö]** ölçüm, **[T]** RTL okumasına dayanan tahmin. Hız sayıları SoC benchmark'larının L0 loglarından, `PREFETCH = 1`, bütün program.

## Onaylanan kararlar

| Karar | Seçim |
|---|---|
| 1. `DLEN` | **64 bit, tek şerit.** Parametrik yazılır, 128 sonraya açık kalır |
| 2. VRF | **4 bankalı LUTRAM, 1 çevrimlik senkron okuma.** VLSU yazması 8 porttan 2 × 64 bite iner; `mem_rsp_ready_o = 1` kalır |
| 3. Zincirleme | **Banka düzeni ve el sıkışma baştan hazır, zincirleme ikinci adımda.** İlk sürüm bugünkü register kilidiyle çalışır |
| 4. Hedef parça | **`xc7a200t`.** 100T'den vazgeçilir; VLEN kırpmak onu kurtarmıyor |

## VRF dahil sentez denemesi: sonuç yok

`vlsu_ooc_top`, VALU kara kutu, tek iş parçacığı: 90. saniyede 5,1 GB'a ulaştı ve kesildi, tekrar denenmedi [Ö]. Yine de nedeni daralttı. RTL açılımının tepe belleği `vlsu_core` ve vL1D ile 1.921 MB, sequencer ve VRF eklenince 4.897 MB, VALU da eklenince 4.957 MB (29 Aralık, 4B RTL). Yani yük VALU'dan değil; asıl şüpheli 10 yazma portlu VRF. **VRF dahil gerçek Fmax hâlâ bilinmiyor**, ilk ölçüm yeni VRF ile alınacak.

## Karar 1: DLEN

Bellek yolu 64 bit/çevrim. Tablodaki oran, VALU'nun 64 bitlik dilim sayısının bellek isteği sayısına oranıdır. 1'in altında bellek, üstünde VALU sınırlar. "Ek süre", zincirleme yokken bugünkü 512 bitlik davranışsal VALU'ya göre üst sınırdır.

| Test | Oran, 64 bit | Oran, 128 bit | Ek süre, 64 bit | Ek süre, 128 bit |
|---|---:|---:|---:|---:|
| `iaxpy` | 0,33 | 0,17 | +%5,4 | +%2,3 |
| `transpose` | 0,35 | 0,17 | +%1,4 | +%0,6 |
| `sparse_gcs` | 0,40 | 0,20 | +%3,3 | +%1,4 |
| `thrash_mix_modeB` | 0,67 | 0,33 | +%31,8 | +%13,6 |
| `rgb2gray` | 0,83 | 0,42 | +%3,8 | +%1,6 |
| `spmv` | **1,50** | 0,75 | +%35,5 | +%15,2 |

- Altı testin beşinde 64 bit, bellek hızına yetişiyor. `thrash_mix_modeB`'nin kaybı şerit darlığından değil, komutların birbirini beklemesinden; ucuz çözümü ikinci şerit değil, zincirleme. Yalnızca `spmv`'yi zincirlemeden sonra da VALU sınırlar.
- İkinci şerit ALU'yu, çarpıcıyı, operand kuyruklarını ve VRF portlarını iki katına çıkarır: +5-7 bin LUT [T].
- **Karşı kanıt:** Ara, 64 bitlik AXI'ye iki şerit bağlıyor (`AxiDataWidth = 32*NrLanes`). Matris çarpımı gibi hesap ağırlıklı işlerde bu doğru denge, ama test setimizde böyle bir çekirdek yok. Hedef uygulama buysa karar 128'e döner.

## Karar 2: VRF ve portlar

| Seçenek | Maliyet [T] | Değerlendirme |
|---|---|---|
| Bugünkü flip-flop, 7R/10W | 16.384 FF; yalnızca okuma mux'ları ~32 bin LUT | Bu bilgisayarda sentezlenemiyor |
| **4 banka LUTRAM** (64 satır × 64 bit), 2 okuma kopyası | ~0,8 bin LUT bellek + 1,5-2 bin LUT bağlantı | **Öneri** |
| Aynı düzen, BRAM | 8 RAMB36, derinliğin 1/8'i dolu | Sonra aynı arayüzle geçilebilir |

- **Okuma kolay:** `vlsu_core` bugün de her portta 512 bitin yalnızca hizalı 64 bitini kullanıyor (`extract_aligned_elem`). Üç port 64 bite iner. `v0` için 512 bitlik ayrı bir kopya kalır.
- **Banka numarası `(vreg + word) mod 4`.** Ardışık word'ler farklı bankaya düşer; `EMUL = 1` segmented load'un komşu alanları da öyle.
- **Neden 2 yazma portu:** hizasız unit-stride load'un bir beat'i iki VRF word'üne yayılıyor. Uygulamalara tek port da yeterdi; ikinci portu bu erişim gerektiriyor.

### Adım 1 ölçümü: port daraltmanın bedeli [Ö]

L0 benchmark'larının tamamı (7 uygulama, 43 mikro bölge), `vlsu_core`'un yazma portlarına dışarıdan bağlanan bir sayaçla koşuldu. Çevrimler ve sayaçlar sayaçsız koşuyla birebir aynı (364 değer, 0 fark).

"En kötü", bütün ek yazma çevrimlerinin programa eklendiği durum. "Beklenen", load'ların bitişine yansıyan gecikmelerin toplamı. İkisi de programın toplam çevrimine oran.

| Test | Yanıt başına eleman / farklı word | Banka çakışan yanıt | Hizasız beat | 2 port: en kötü / beklenen | 2 port + birleştirme: en kötü / beklenen |
|---|---:|---:|---:|---:|---:|
| `rgb2gray` | 3,86 / 2,34 | 0 / 398 | yok | +%5,7 / +%0,02 | +%2,9 / +%0,02 |
| `transpose` | 2,13 / 2,13 | 0 / 481 | yok | +%1,6 / +%0,05 | +%1,6 / +%0,05 |
| `sparse_gcs` | 1,33 / 1,17 | 0 / 768 | 0 / 512 | +%1,0 / +%0,03 | 0 / 0 |
| `spmv` | 1,33 / 1,00 | 0 / 3.072 | 0 / 2.048 | **+%9,0 / +%1,4** | **0 / 0** |
| `iaxpy`, `thrash_mix_modeB` | 1,00 / 1,00 | 0 | 0 | 0 / 0 | 0 / 0 |
| Hizasız unit-stride (8 bölge) | 1,09 / 1,94 | 15 / 529 | 448 / 576 | +%1,1 / 0 | +%1,1 / 0 |
| Diğer mikro bölgeler (35) | 1,00-1,35 / 1,00-1,35 | 0 | 0 | 0 / 0 | 0 / 0 |

- **Banka düzeni doğru.** Uygulamalarda hiç çakışma yok. Banka yalnızca `word mod 4` olsaydı `rgb2gray` ve `transpose`'un çok word'lü yanıtlarının hepsi çakışırdı. `EMUL = 2`'de de bankalar port sayısından önce dolmuyor; tek istisna `EMUL = 4`, iki alanlı segmented load (+1 çevrim) [T].
- **Birleştirme şart.** `spmv`'de aynı yanıttan iki eleman aynı word'e yazılıyor; aynı bankaya düştükleri için ikinci port yardım etmiyor. Aynı word'ün elemanları tek yazmada birleşince kayıp sıfırlanıyor.
- **İkinci port olmasaydı** hizasız unit-stride load'larda en kötü durum +%36 olurdu.
- **Modelin sınırı:** yanıtların geliş anı sabit sayıldı ve CQ girişlerinin daha uzun dolu kalması hesaba katılmadı. `thrash_mix_modeA`'da hiç load yok; fault-only-first load'lar da bu benchmark'larda yer almıyor. Gerçek etki aşağıda, adım 2 sonucunda.

**Geri basınç kullanılmamalı.** vL1D `mem_rsp_ready = 0`'ı destekliyor, ama HPDCache yolu desteklemiyor: `vlsu_hpdcache_adapter.sv:64` o çevrimdeki yanıtı düşürür, load hiç tamamlanmaz. Bunun yerine TID ile indekslenen 14 × 64 bitlik bir yanıt tamponu konur (~50 LUT [T]). Her load'un yeri istek anında ayrılmış olduğundan tampon taşmaz ve iki arka uç da çalışır. CQ girişi son yazmayla bırakılır.

**`pending_cnt` ne zaman azalmalı:** son yazmanın **seçildiği** çevrimde, yazma bittikten sonra değil. Bugün yanıt `t`'de, `ld_done` `t+1`'de, scoreboard kilidi `t+2`'de açılıyor; `t+1`'de yapılan register'lı yazma buna yetişir ve 0 çevrim ekler [T]. Azaltma bir çevrim geç yapılırsa her load 1 çevrim uzar: en kötü durumda `spmv` +%4,2, `reuse_8K_x8` +%5,5, `short_vl2_m1` +%8,7 [Ö, load sayısından].

### Adım 2 sonucu [Ö]

`vlsu_core` artık 2 × 64 bitlik yazma portu kullanıyor. Eski VRF, VALU, vL1D ve HPDCache değişmedi.

**Hız (L0, 50 satır):** en kötü fark **+1 çevrim**. 48 satır bütün sayaçlarıyla aynı; `rgb2gray` 8.919 -> 8.920, `transpose` 16.319 -> 16.320 (+%0,01). %2 kuralını aşan yok, hizasız unit-stride bölgelerinde de fark sıfır.

**Nasıl çalışıyor:**

- **Seçme, `t`:** yanıtın ilk iki VRF word'ü, istek CQ'ya girerken hesaplanıp saklanıyor. Geç gelen yanıt TID'i yalnızca bir mux'ı sürüyor. Son word'ler seçilince `pending_cnt` azalıyor ve CQ girişi boşalıyor.
- **Yazma, `t+1`:** veri tampondan okunuyor, aynı word'e giden elemanlar birleşiyor. Veri VRF'te scoreboard kilidi açılırken (`t+2`) hazır.
- **İkiden çok word gerekirse** yanıt sonraki çevrimlerde sürüyor; o sırada gelen yanıtlar tamponda sırasını bekliyor.
- İki port aynı çevrimde hiçbir zaman aynı bankaya yazmıyor. Adım 4 buna dayanacak; kural assertion ile denetleniyor.

**Yavaşlayan tek yer, segmented fault-only-first load.** Bir elemanın alanları eskiden tek çevrimde yazılıyordu, şimdi çevrimde iki alan: 8 alanda eleman başına +3 çevrim. Bu erişimi yoğun kullanan yeni stress testi vL1D'de %2,0, HPDCache'te %1,3 uzadı. Benchmark'larda bu erişim yok.

**Doğrulama:** stress iki arka uçta 92/92, order-sync, SoC L0 testleri iki arka uçta 14/14, vL1D satırlarında DRAM farkı 0. Eski stress testleri yeni yolun bazı köşe durumlarına hiç girmiyordu (bölünmüş FOF elemanı, ikiden çok alan, `EMUL = 4`), bu yüzden S22 ve S23 eklendi; ikisi eski RTL'de de geçiyor. Yeni yol için mutant yazılmadı, mevcut 47 mutant da yeniden koşulmadı.

**Açık risk:** üç ve daha çok çevrim süren yanıtlarda sıradaki word'ün seçimi, yazma register'ından `pending_cnt`'e giden uzun bir mantık zinciri. Kritik yol olup olmadığını sentez gösterecek [T]; olursa yalnızca bu nadir duruma bir çevrim eklenerek kesilebilir.

## Karar 3: zincirleme ve zamanlama kesimleri

| Seçenek | Getiri | Risk |
|---|---|---|
| Baştan dilim bazlı zincirleme | Karar 1'deki kayıpların çoğu hiç oluşmaz | VRF, VALU ve zincirleme hataları aynı anda ayıklanır. vL1D yanıtları sırasız geldiği için word başına geçerlilik takibi de gerekir |
| **Önce register kilidi, sonra zincirleme** | Bugünkü scoreboard ve testler aynen kullanılır | Ara sürüm iki testte %32-35'e kadar yavaş |

Baştan konacak üç şey: 64 bitlik bankalar, her portta `valid/ready` ve operand kuyruğu, her yazmada `{cmd_id, vreg, word}` bildirimi. Zincirleme böylece scoreboard'da kalan bir değişiklik olur, VRF ve VALU'ya dokunmaz. Ara basamak: LMUL grubunda her register bitince kilidini ayrı açmak.

Döngü süreleri ve +0,930 ns, 4B ölçümüdür; diğerleri güncel RTL'in.

| Kesim | Yeni VRF ile |
|---|---|
| **C** (VRF yazma register'ı) | **Kendiliğinden çözülür, 0 çevrim** (yukarıdaki `pending_cnt` kuralıyla). Yol yanıt tamponunda biter; bugünkü +0,194 ns'lik vL1D yanıt yolu da kısalır |
| **D** (store indeksi) | **Yarısı.** Senkron okuma 22,4 ns'lik indeks döngüsünü böler. Hazır bayraklar kalır, ama o yol ihlalde değil (+0,930 ns) |
| **A** (load) | **Yalnızca indeks yarısı.** 25,2 ns'lik döngü bölünür. WNS'i belirleyen `iq_q -> cq_q` (-1,987 ns) `vlsu_core` içinde olduğu için **kalır** |

Yani yeni VRF tek başına 45,5 MHz'i yükseltmez; A yine gerekir. Kazanç şu: A'nın yeri artık VRF döngüsüne bağlı değil, yeniden seçilebilir. Deadlock riski sürdüğü için ayrı bir adım olmalı.

## Karar 4: hedef parça ve alan

| Parça | LUT [Ö] | 80-110 bin LUT'luk sistem [T] | CVA6 saati (repo ayarı) | Bu bilgisayarda lisans [Ö] |
|---|---:|---:|---:|---|
| `xc7a100t` | 63.400 | sığmaz | - | var |
| **`xc7a200t`** (Nexys Video) | 134.600 | %59-82 | 25 MHz | **var** |
| `xc7k325t` (Genesys 2) | 203.800 | %39-54 | 50 MHz | **yok** |
| Artix / Kintex UltraScale+ | - | - | - | parçaları kurulu değil |

- **100T neden olmaz:** VLSU ve vL1D tek başına 22.997 LUT [Ö]. Yeni VRF, tek şerit ve sequencer ile 30-34 bin olur [T]. %80 doluluk sınırında CVA6 ve SoC'ye 17-21 bin LUT kalır.
- **VLEN'i 256'ya indirmek kurtarmaz:** VRF LUTRAM'e geçince VLEN'in bedeli zaten birkaç yüz LUT.
- **200T'nin riski:** üst uçta %82 dolu. Tahminin en zayıf parçası CVA6'nın kendisi; repoda kayıtlı bir LUT değeri yok. Kart almadan önce ölçülmeli. Toplam 107 bin LUT'u (%80) aşarsa Genesys 2'ye geçilir; onun için lisans gerekir.
- **CVA6 profili de değişmeli:** bugünkü `profile_perf64_cvxif_axi` iki yollu ve `FpgaEn = 0`, yani simülasyon için. Repodaki kart profili `fpga_linux_cv64a6` tek yollu ve `FpgaEn = 1`. Kart için bu ikincisi temel alınmalı.
- İki kart da `cook.py vivado-fpga-build` akışında tanımlı.

## Uygulama sırası

Her adım ayrı yerel commit ve ayrı onay.

| Adım | İş | Bitiş ölçütü |
|---|---|---|
| **1** | RTL'siz ölçüm: yanıt başına farklı VRF word'ü, banka çakışması, hizasız beat oranı | **Bitti**, sonuç Karar 2'de |
| **2** | Yanıt tamponu, 2 yazma portu ve aynı word'ü birleştirme, eski VRF ile | **Bitti**, en kötü +%0,01; sonuç Karar 2'de |
| **3** | 64 bitlik VALU ve çarpıcı, eski VRF ve register kilidiyle; bugünkü 10 işlem | Testler geçer; sonuç datapath'in yeni hız tabanı olur, %2 kuralı oradan sürer |
| **4** | Bankalı LUTRAM VRF, senkron okuma, indeks ve operand kuyrukları | `vlsu_ooc_top` 200T'de sentezlenir: ilk gerçek Fmax |
| **5** | A kesimi | WNS ≥ 0 (SoC'de bağlı olmayan `vlsu_st_addr_o` hariç), deadlock testleri geçer |
| **6** | Zincirleme | `thrash_mix_modeB` kaybı kapanır |

**Adım 4 için tasarım notu:** her LUTRAM bankası sentezde tek yazma portlu (`1W`) kalmalı; bu, sentez raporundaki RAM türü ve FF sayısıyla doğrulanır. Aynı bankaya 2 VLSU ve 1 VALU yazması gelebilir; sequencer'ın bugünkü ayrı yazma portu da bu hakemliğe girmeli. Hakemlik kaybeden yazma için yeni bir FF kuyruğu açmamalı: VLSU verisi yanıt tamponunda, VALU verisi kendi çıkış register'ında `ready` ile bekler.

**Kaynaklar:** adım 1 sayacı, tablo betiği ve logları `~/vlsu_impl/faz5` (repo dışında); `docs/vlsu_timing_plan.md` bölüm 3-5 (commit'siz); sentez logu `D:\cva6_synth\faz5_vrf\stdout.txt`; Ara `hardware/src/ara_soc.sv`. Flip-flop VRF'in ölçeklenmediği için çok portlu RAM'e geçilmesi yayında da var: [Vicuna, ECRTS 2021](https://drops.dagstuhl.de/entities/document/10.4230/LIPIcs.ECRTS.2021.1).
