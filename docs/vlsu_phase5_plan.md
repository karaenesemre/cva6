# Faz 5 karar notu: gerçek VRF ve vektör datapath'i

**Tarih:** 2 Ocak 2027. **Durum:** dört karar onaylandı, adım 1-5 bitti. Adım 6 ayrı onay bekliyor. Tam VPU'nun iç yolları 200T'de 50 MHz'i geçti (en kötüsü +0,920 ns, yalnızca sentez sonrası), 31.683 LUT. vL1D `a24ac6a7a`'da donduruldu. **Hız tabanı:** adım 3'ün L0 tablosu (aşağıda); ondan önceki karşılaştırmalar `a24ac6a7a`'ya göre.
**[Ö]** ölçüm, **[T]** RTL okumasına dayanan tahmin. Hız sayıları SoC benchmark'larının L0 loglarından, `PREFETCH = 1`, bütün program.

## Onaylanan kararlar

| Karar | Seçim |
|---|---|
| 1. `DLEN` | **64 bit, tek şerit.** Parametrik yazılır, 128 sonraya açık kalır |
| 2. VRF | **4 bankalı LUTRAM, 1 çevrimlik senkron okuma.** VLSU yazması 8 porttan 2 × 64 bite iner; `mem_rsp_ready_o = 1` kalır |
| 3. Zincirleme | **Banka düzeni ve el sıkışma baştan hazır, zincirleme ikinci adımda.** İlk sürüm bugünkü register kilidiyle çalışır |
| 4. Hedef parça | **`xc7a200t`.** 100T'den vazgeçilir; VLEN kırpmak onu kurtarmıyor |

## VRF dahil sentez denemesi: sonuç yok

`vlsu_ooc_top`, VALU kara kutu, tek iş parçacığı: 90. saniyede 5,1 GB'a ulaştı ve kesildi, tekrar denenmedi [Ö]. Yine de nedeni daralttı. RTL açılımının tepe belleği `vlsu_core` ve vL1D ile 1.921 MB, sequencer ve VRF eklenince 4.897 MB, VALU da eklenince 4.957 MB (29 Aralık, 4B RTL). Yani yük VALU'dan değil; asıl şüpheli 10 yazma portlu VRF. Ölçüm, yeni VRF ile adım 4'te alındı.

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

**Sentez (`vlsu_subsys_ooc_top`, 20 ns, adım 2'den önceki RTL ile aynı ayarlar):**

| | Önce (`a24ac6a7a`) | Adım 2 |
|---|---:|---:|
| WNS / tahmini Fmax | -1,987 ns / 45,5 MHz | **-1,673 ns / 46,1 MHz** |
| Hatalı endpoint / TNS | 5.637 / -6.985 ns | **373 / -251 ns** |
| `iq_q -> cq_q` (eski WNS) | -1,987 ns | +0,101 ns |
| vL1D yanıtı -> `vlsu_core` | +0,194 ns | **+1,936 ns** |
| vL1D yanıtı -> VRF yazma çıkışı | -1,608 ns | yol yok, tamponda bitiyor |
| Üç ve daha çok çevrimlik yanıt -> `pending_cnt` / `pend_zero` | - | **+0,374 / +0,334 ns** |
| LUT / LUTRAM / FF | 22.997 / 480 / 17.377 | 21.963 / 528 / 17.929 |

- Üç ve daha çok çevrim süren yanıtların seçim zinciri bu parçada (100T) kritik yol değil. 200T'de en kötü yol oldu; adım 4 sentezine bak.
- Yeni WNS yolu `sq_exec_ptr_q -> vlsu_st_addr_o`; bu çıkış SoC'de bağlı değil. En kötü iç yol -1,055 ns (`iq_q -> pend_zero`).
- `iq_q -> cq_q` iyileşmesinin ne kadarının yeni yapıdan, ne kadarının sentezin oynaklığından geldiği ayrılmadı.

## Adım 3 sonucu: 64 bitlik VALU [Ö]

`vpu_valu.sv` ve `vpu_mul64.sv`, davranışsal 512 bitlik VALU'nun yerini aldı. Bugünkü 10 işlem, eski VRF ve register kilidi aynı. Kaybın nedeni genişlik: 512 bitlik bir register eskiden 1, şimdi 8 çevrimde işleniyor.

### Datapath'in yeni hız tabanı (L0, `PREFETCH = 1`)

| Program | Adım 2 (çevrim) | **Adım 3, yeni taban** | Fark | Karar 1'deki üst sınır |
|---|---:|---:|---:|---:|
| `iaxpy` | 8.273 | **8.351** | +%0,94 | +%5,4 |
| `rgb2gray` | 8.920 | **9.014** | +%1,05 | +%3,8 |
| `sparse_gcs` | 13.468 | **13.595** | +%0,94 | +%3,3 |
| `spmv` | 11.360 | **14.269** | **+%25,61** | +%35,5 |
| `thrash_mix_modeA` | 16.008 | **16.008** | 0 | - |
| `thrash_mix_modeB` | 56.314 | **62.407** | **+%10,82** | +%31,8 |
| `transpose` | 16.320 | **16.371** | +%0,31 | +%1,4 |

- 43 mikro bölgenin hepsi bütün sayaçlarıyla adım 2 ile aynı; onlarda VALU işi yok.
- **`spmv`:** VALU'nun meşgul olduğu süre 576'dan 5.280 çevrime çıktı ve yalnızca 1.164'ü VLSU ile örtüşüyor. Gerisi doğrudan süreye ekleniyor. Bu programda VALU'nun işi bellek isteklerinin 1,5 katı, yani zincirleme kaybı azaltır ama tamamen kapatmaz [T].
- **`thrash_mix_modeB`:** VALU meşguliyeti 2.562'den 23.058'e çıktı, ama 16.881'i VLSU ile örtüşüyor. Kalan kayıp komutların birbirini beklemesinden; adım 6'nın hedefi bu.

### Nasıl çalışıyor

- **Boru hattı:** okuma isteği `t`, işlem `t+1`, yazma `t+2`. `vmul` ve `vmacc` bir çevrim daha uzun. Her çevrimde 64 bit başlayabilir. Yalnızca `vstart..vl-1` aralığındaki word'ler gezilir.
- **Çarpıcı:** bütün SEW'ler aynı on 16 × 16 çarpımı paylaşır. Her çarpımın arkasında reset'siz bir register var; DSP48E1 ancak böyle bir register'ı içine alabiliyor. Toplama ve `vmacc` biriktirmesi sonraki çevrimde.
- **Portlar:** üç okuma ve bir yazma portunun hepsinde `valid/ready` var ve hepsi bekletilebilir. Eski VRF bugün hiç bekletmiyor; adım 4'te yalnızca `vpu_portable_top` içindeki küçük uyarlayıcı değişecek.
- **Bildirim:** biten her word için `{cmd_id, vreg, word}`. Maskeyle tamamen kapalı word'ler de bildirilir, çünkü onlar da bitmiştir. Aralık dışındaki word'leri komutun bitişi kapatır. Çıkış henüz bir yere bağlı değil.
- **Commit:** onaylanmamış komut boru hattına girmez. İptal yalnızca 2 girişli komut kuyruğunu ilgilendirir.
- `DLEN` paket parametresi (64, 128 veya 256). Tam sistemde yalnızca 64 denendi; 128 birim testinde geçiyor, 256 hiç denenmedi.

### Doğrulama

- **Yeni birim testi** (`run_valu_test.py`, ~10 saniye): rastgele programlar eski davranışsal VALU ile karşılaştırılır. Bütün işlem ve SEW çiftleri, LMUL 1-8, maske, `vstart`, geç commit, iptal ve rastgele port beklemeleri; DLEN 64 ve 128'de 12/12. Elle bozulan altı kopyanın altısı da yakalandı. Ondalıklı LMUL ayrıca denenmedi; VALU için tek register'lık kısa `vl` ile aynı şey.
- Stress iki arka uçta 92/92, order-sync, SoC L0 testleri iki arka uçta 14/14, vL1D satırlarında DRAM farkı 0. 47 mutant koşulmadı.

**DSP ve zamanlama** adım 4 sentezinde doğrulandı: tam 10 DSP48E1, VALU içindeki en kötü yol +7,4 ns.

## Adım 4 sonucu: bankalı LUTRAM VRF [Ö]

`vpu_vrf.sv` baştan yazıldı; `vlsu_core`, VALU ve sequencer yeni 64 bitlik portlara geçti. vL1D ve HPDCache değişmedi.

### Nasıl çalışıyor

- **Düzen:** 4 banka × 64 satır × 64 bit, banka `(vreg + word) mod 4`. Üç okuma kopyası var, üçü de aynı yazma portundan doluyor. `v0`'ın 512 bitlik flip-flop kopyası da aynı dört banka portundan yazıldığı için RAM'den farklı olamaz.
- **Yazma hakemliği, banka başına tek kazanan:** sequencer (bekleyemez; yazması register'dan, commit'ten bir çevrim sonra gelir), sonra VLSU, sonra VALU. Kaybeden VALU yazması sonraki çevrimde VLSU'nun önüne geçer. Kaybeden için kuyruk yok: VLSU'nun yazma aşaması durur ve yeni yanıtlar yanıt tamponunda bekler, VALU kendi çıkış register'ında bekler.
- **Okuma:** istek ve izin `t`'de, veri `t` sonunda register'da. Öncelik kopya 0'da VALU `vs2`, store verisi; kopya 1'de VALU `vd`, VALU `vs1`, store indeksi, load indeksi. Kopya 2 yalnızca sequencer'ın (`vmv.x.s`). Register kilitleri bir word'ün yazıldığı çevrimde okunmasını engeller (`a_rd_lock`). Tek istisna VLSU'nun dispatch çevrimindeki ilk isteği: o anda sequencer aynı word'ü yazıyorsa yazılan byte'lar ona iletilir.
- **Operand kuyrukları:** 2 word'lük LUTRAM kuyruklar; her load girişi için bir indeks, store'lar için bir veri ve bir indeks kuyruğu. Onaylanmış sonraki store'un word'leri önden okunur.
- **İlk word dispatch çevriminde istenir.** Böylece boş kuyrukla başlayan erişim senkron okumaya rağmen çevrim kaybetmez. Bu olmadan kısa store'lar %8,6'ya kadar yavaşlıyordu (`short_vl2_m1`). İstek dispatch kararını beklemez, çünkü karar çevrimin sonuna doğru belli olur; gerekmeyen word atılır.
- **Üçüncü kopya neden var:** `vmv.x.s` sonucu VRF'ten aynı çevrimde host'a çıkar. Sequencer hakemliğe girseydi VALU'nun geç gelen adresi bu çıkışa bağlanıyordu (-2,4 ns). Araya register koymak da denendi, ama dört `s2v/v2s` bölgesini %2,4-3,5 yavaşlattı. Kopya 96 RAM64M (384 LUT) tutar.
- **Zincirleme için hazır:** VALU ve VLSU portlarında `valid/ready`, VALU'nun `{cmd_id, vreg, word}` bildirimi duruyor. VRF yalnızca `DLEN = 64` için.

### Hız (L0, `PREFETCH = 1`, adım 3 tabanına göre)

| Program | Adım 3 | **Adım 4** | Fark |
|---|---:|---:|---:|
| `iaxpy` | 8.351 | 8.352 | +%0,01 |
| `rgb2gray` | 9.014 | 9.014 | 0 |
| `sparse_gcs` | 13.595 | 13.596 | +%0,01 |
| `spmv` | 14.269 | 14.269 | 0 |
| `thrash_mix_modeA` | 16.008 | 16.008 | 0 |
| `thrash_mix_modeB` | 62.407 | 62.761 | **+%0,57** |
| `transpose` | 16.371 | 16.371 | 0 |

43 mikro bölgenin hepsi bütün sayaçlarıyla adım 3 ile aynı. **%2 kuralını aşan yok.** `thrash_mix_modeB`'deki kaybın yeri ayrıca incelenmedi; VALU ile VLSU'nun en çok örtüştüğü program bu, yani banka çakışması bekleniyor [T].

### Sentez: ilk tam `vlsu_ooc_top`

`xc7a200tsbg484-1`, 20 ns, tek iş parçacığı, yalnızca sentez sonrası; sequencer, VRF, `vlsu_core`, VALU ve vL1D birlikte.

| | Adım 3 RTL'i, VRF, VALU ve sequencer'sız (`vlsu_subsys_ooc_top`) | **Adım 4, tam VPU** |
|---|---:|---:|
| WNS / tahmini Fmax | -2,549 ns / 44,3 MHz | **-2,975 ns / 43,5 MHz** |
| Hatalı endpoint / TNS | 1.955 / -896 ns | **525 / -577 ns** |
| LUT / LUTRAM | 21.963 / 528 | **30.168 / 1.812** (200T'nin %22'si) |
| FF | 17.929 | **20.969** |
| BRAM / DSP | 7,5 / 0 | **7,5 / 10** |
| Latch / kombinasyonel döngü | 0 / - | **0 / 0** |

| Blok | LUT | LUTRAM | FF | DSP |
|---|---:|---:|---:|---:|
| vL1D adaptörü | 11.328 | 480 | 9.806 | 0 |
| `vlsu_core` | 10.498 | 180 | 8.237 | 0 |
| `vpu_sequencer` | 3.712 | 0 | 1.708 | 0 |
| `vpu_vrf` | 2.970 | 1.152 | 708 | 0 |
| `vpu_valu` | 1.659 | 0 | 510 | 10 |

- **(a) Her banka tek yazma portlu LUTRAM.** 3 kopya × 4 banka, her birinde 24 RAM64M; her RAM'in tek `WE` pini var ve bankanın bütün RAM'leri aynı 6 yazma adresi hattını kullanıyor. Bankadaki 8 farklı `WE` hattı, 8 byte şeridinin izni. FF patlaması yok: 708 FF'in 512'si `v0` kopyası, 192'si VALU yanıt register'ları. Eski VRF 16.384 FF idi.
- **(b) Çarpımlar tam 10 DSP48E1'de.** İlk sentezde 13'tü: Vivado toplayıcıları DSP'ye alırken üç çarpımı kopyalıyordu. Toplamalara `use_dsp = "no"` verildi.
- **Yeni blokların hiçbiri 20 ns'yi aşmıyor:** VALU içi +7,4 ns, VRF -> VALU +7,5, VALU -> VRF +9,1, sequencer -> VRF +5,0, sequencer -> VALU +3,9, sequencer -> `vlsu_core` +1,4, host girişi -> host çıkışı +0,4.
- **En kötü yol eski:** yazma aşamasındaki waiter'lardan (`wr_idx_q`, `cq_q`) kalan word'lerin seçimine, oradan `pending_cnt` / `pend_zero`'ya (21 seviye). Adım 3 RTL'inin 200T'deki en kötü yolu da bu, -2,549 ns. Aynı RTL 100T'de bu yolda +0,175 ns veriyordu; Vivado 200T'de tel başına daha yüksek gecikme tahmin ediyor. Aradaki 0,4 ns'nin nedeni ayrıca incelenmedi.
- Kalan 57 hatalı endpoint, SoC'de bağlı olmayan `vlsu_st_addr_o` (56) ve `vlsu_st_addr_valid_o` (1) çıkışları; en kötüsü -1,617 ns. 100T ile 200T sonuçları doğrudan karşılaştırılmamalı.
- **İlk iki deneme neden tutmadı:** ilk sentez -10,2 ns verdi, çünkü sequencer'ın VRF okuması ve yazması ile dispatch çevrimindeki okumalar komut çözümünün (~12 ns) arkasına seri bağlıydı. Şimdi sequencer register'dan okuyup yazıyor, `vlsu_core` da okumayı karardan önce istiyor.

### Doğrulama

- **Birim testler** (`run_valu_test.py`): VALU 12/12. Yeni VRF testi 4/4; rastgele yazma ve okumalarla her çakışma türünden binlerce kez.
- **Stress** iki arka uçta 100/100, order-sync geçti. Yeni `--vrf-stall` seçeneği VRF'in isteklerin dörtte birini rastgele reddettiği bir kopyayla koşar; iki arka uçta o da 100/100. Normal programlarda banka çakışması çok seyrek olduğu için bu seçenek gerekli.
- **Yeni S24 programı:** adımlı, indeksli, segmentli ve maskeli store dizileri. Önceki programlarda yalnızca bir maskeli segmented store vardı; elle bozulan iki kopya ancak S24 ile yakalandı.
- **Yeni S25 programı:** `vmv.x.s` ve `vmv.s.x`'i aynı register'lardaki load, store ve VALU işleriyle karıştırır. Önceki programlar `vmv.x.s`'in skaler sonucunu hiç denetlemiyordu; elle bozulan iki kopya ancak S25 ile yakalandı.
- **Elle bozulan 13 kopyanın hepsi yakalandı.**
- **SoC L0** iki arka uçta 14/14, DRAM farkı 0, assertion hatası yok. 47 mutant koşulmadı; hepsinin çıpaları RTL'de yerinde.
- **Bağımsız inceleme:** üç ajan kodu ayrı ayrı inceledi. `vlsu_core` değişikliğinde ve sonraki düzeltmelerde hata çıkmadı (ikincisi 450 rastgele programla eski RTL'e karşı da denendi). Yol üstünde bulunanlar düzeltildi: `host_issue_ready_o` üzerinden gerçek bir kombinasyonel döngü ve VRF birim testinde bir denetim boşluğu. Bu adımdan eski iki hata da bulundu, bu commit'te düzeltilmedi: maskeli fault-only-first load ve bekleyen `vstart` ile `vredsum` (`docs/vlsu_handoff.md`, bölüm 5, madde 10 ve 11).

## Adım 5 sonucu: load yolunun zamanlama kesimleri [Ö]

`vlsu_core.sv` ve `vpu_sequencer.sv` değişti. vL1D, HPDCache, VRF ve VALU değişmedi.

### Kesim A

- **Yanıtın bitişi (-2,975 ns'lik zincir):** bir yanıtın word'leri tek select çevrimine sığmıyorsa (ikiden çok VRF word'ü, ya da aynı bankada iki word) yalnızca "yanıt bitti" bilgisi register'dan geçer (`wr_fin_q`). CQ girişi ve `pend_zero` 1 çevrim geç açılır, word'lerin VRF'e yazılma hızı değişmez. Diğer yanıtlar ilk select çevriminde biter (`sel_fin`), gecikmeleri değişmedi.
- **İstek zinciri (-1,137 ns):** `pending_cnt` yeni parçaları ve biten yanıtları bir çevrim sonra, register'dan alır. `pend_zero` yine de her çevrimde doğrudur: yeni parça varsa zaten 0'dır, yoksa o çevrimin yanıtı son parçaları getirdiyse 1 olur. Ek çevrim yok.

### Çevrim eklemeyen kısaltmalar

Kesim A tek başına yetmedi: ilk sentez -2,415 ns verdi. Adım 4'ün yol listesi her uç için yalnızca en kötü başlangıcı gösteriyordu, kesilen zincirin arkasındaki `iq_q -> expand_cnt` yolu (-0,459 ns) bu yüzden görülmemişti. Ayrıca Vivado, adım 4'te sınırda geçen yolları bu kez seri LUT zinciri olarak kurdu.

| Yol | Yalnız kesim A | **Son** | Değişiklik |
|---|---:|---:|---|
| Komut -> store adres aralığı (`max_word`) | -2,415 | **> +1,5** | Micro-op alanları doğrudan komut bitlerinden; yasallık kontrolünü beklemez. İndeksli load'da register çakışması iki karşılaştırma, iki 32 bitlik maske değil |
| `iq_q` -> adres hesabı -> `expand_cnt` | -2,307 | **> +1,5** | `iq_exp_active` tek LUT; her load'un indeks RAM'i seçimden önce okunur; store adres karşılaştırması paralel |
| vL1D yanıtı -> `pending_cnt` | -1,520 | **> +1,5** | Yanıttaki parça sayısı load başına register'da (`iq_cnt`), popcount yok |
| Komut -> scoreboard | -0,196 | **> +1,5** | Load/store register çakışması yasallığın arkasında değil, yanında hesaplanır |
| Host girişi -> `host_issue_ready_o` | (-0,062, ikinci sentez) | **+1,726** | Aynı değişiklik |

"> +1,5": sentez sorgusu 1,5 ns'den kısa kalan bütün iç uçları listeliyor, bunlar listede yok.

### Hız (L0, `PREFETCH = 1`)

| Uygulama | Adım 3 | Adım 4 | **Adım 5** | Adım 4'e göre | Adım 3'e göre |
|---|---:|---:|---:|---:|---:|
| `iaxpy` | 8.351 | 8.352 | **8.352** | 0 | +%0,01 |
| `rgb2gray` | 9.014 | 9.014 | **9.015** | +1 (+%0,01) | +%0,01 |
| `sparse_gcs` | 13.595 | 13.596 | **13.596** | 0 | +%0,01 |
| `spmv` | 14.269 | 14.269 | **14.269** | 0 | %0,00 |
| `thrash_mix_modeA` | 16.008 | 16.008 | **16.008** | 0 | %0,00 |
| `thrash_mix_modeB` | 62.407 | 62.761 | **62.761** | 0 | +%0,57 |
| `transpose` | 16.371 | 16.371 | **16.379** | +8 (+%0,05) | +%0,05 |

- **Mikro testlerin 43 bölgesi adım 4 ile çevrimi çevrimine aynı.** `instret` her satırda aynı.
- %2 sınırı (taban adım 3) aşılmadı; en büyük fark `thrash_mix_modeB`'de ve adım 4'ten geliyor.
- `rgb2gray` ve `transpose`'daki küçük fark, tek select çevrimine sığmayan yanıtların ek çevriminden gelir; diğer değişiklikler çevrim eklemiyor.

### Sentez

`vlsu_ooc_top`, `xc7a200tsbg484-1`, 20 ns, tek iş parçacığı, yalnızca sentez sonrası (yerleştirme yapılmadı).

| | Adım 4 | **Adım 5** |
|---|---:|---:|
| **En kötü iç yol** | -2,975 ns | **+0,920 ns** (yaklaşık 52,4 MHz) |
| Hatalı iç endpoint | 468 | **0** |
| Bütün endpoint'ler: WNS / TNS / hatalı | -2,975 / -577 ns / 525 | -1,420 / -79 ns / 57 |
| LUT / LUTRAM | 30.168 / 1.812 | **31.683 / 1.944** (200T'nin %24'ü) |
| FF | 20.969 | **20.979** |
| BRAM / DSP | 7,5 / 10 | **7,5 / 10** |
| Latch / kombinasyonel döngü | 0 / 0 | **0 / 0** |

- **Kalan 57 hatalı uç SoC'de bağlı olmayan çıkışlar:** `vlsu_st_addr_o` (56) ve `vlsu_st_addr_valid_o` (1). OOC sarmalayıcısı onlara da 3 ns çıkış gecikmesi verdiği için görünüyorlar.
- **Payı en az olan iç yollar:** kalan word seçimi -> `wr_more_q` / `wr_fin_q` +0,920 ns, store verisi kuyruğu (`sd_cnt_q`, `sd_rptr_q`) +1,215 ns, store `cur_addr` CE +1,468 ns. İlki daralırsa waiter'ların yazma aşamasına kopyalanması (yaklaşık 220 FF) yolu kısaltır.
- **VRF aynı kaldı:** 288 RAM64M, 3 kopya × 4 bankanın her birinde tek yazma portu; 708 FF. LUTRAM artışı load başına ayrılan indeks RAM'lerinden.
- **Pay yerleştirme için az.** Yerleştirme sonrası değer ölçülmedi; kartta CVA6 için zaten 25 MHz planlanıyor.

### Doğrulama

- **Çevrim eşitliği:** kısaltmalar davranışı değiştirmemeli. Stress'in 416 koşusunda (26 program × 4 tohum, iki arka uç, normal ve `--vrf-stall`) çevrim sayıları yalnız kesim A'lı RTL ile aynı. Eski ve yeni sequencer aynı rastgele girişlerle yan yana 12 milyon çevrim koştu; geçerli çıkışların hiçbirinde fark yok.
- **Stress** dört yapılandırmada 104/104, VALU 12/12, VRF 4/4, order-sync geçti.
- **Yeni S26 programı (deadlock):** birbirini bekleyen load ve store zincirleri, segment, stride, gather, fault-only-first, maske ve iptal ile. Load'un store'u, store'un daha eski load'u beklediği durum binlerce çevrim oluşuyor.
- **Yeni assertion'lar:** `pending_cnt`, `pend_zero` ve `iq_cnt` CQ'daki waiter'larla karşılaştırılır; VRF beklerken yazma aşamasının verisi değişmemeli; isteği olmayan yanıt gelmemeli.
- **Elle bozulan 18 kopyanın hepsi yakalandı** (6'sı yalnız kesim A'lı RTL'de, 12'si son RTL'de).
- **SoC L0** iki arka uçta 14/14, DRAM farkı 0, assertion hatası yok.
- **Mutantlar:** 47'lik paket koşulmadı. Çıpaları hepsinde yerinde; RTL yazımı değişen 5 mutantın tanımı güncellendi, yalnızca bu beşi koşuldu ve hepsi yakalandı.
- **Bağımsız inceleme:** bir ajan kesim A'yı ve kısaltmaları, ikinci bir ajan sequencer değişikliğinin tamamını okudu; yeni hata bulmadılar. Adım 4'ten eski bir hata daha çıktı, düzeltilmedi: `vmv.s.x`, `vstart >= vl` iken de yazıyor (`docs/vlsu_handoff.md`, bölüm 5, madde 12).

## Karar 3: zincirleme ve zamanlama kesimleri

| Seçenek | Getiri | Risk |
|---|---|---|
| Baştan dilim bazlı zincirleme | Karar 1'deki kayıpların çoğu hiç oluşmaz | VRF, VALU ve zincirleme hataları aynı anda ayıklanır. vL1D yanıtları sırasız geldiği için word başına geçerlilik takibi de gerekir |
| **Önce register kilidi, sonra zincirleme** | Bugünkü scoreboard ve testler aynen kullanılır | Ara sürüm iki testte %32-35'e kadar yavaş |

Baştan konacak üç şey: 64 bitlik bankalar, her portta `valid/ready` ve operand kuyruğu, her yazmada `{cmd_id, vreg, word}` bildirimi. Zincirleme böylece scoreboard'da kalan bir değişiklik olur, VRF ve VALU'ya dokunmaz. Ara basamak: LMUL grubunda her register bitince kilidini ayrı açmak.

Döngü süreleri ve +0,930 ns, 4B ölçümüdür; diğerleri adım 2 sentezinin.

| Kesim | Yeni VRF ile |
|---|---|
| **C** (VRF yazma register'ı) | **Adım 2 ile çözüldü, en kötü +1 çevrim.** Yol yanıt tamponunda bitiyor; vL1D yanıt yolu +0,194'ten +1,936 ns'ye çıktı |
| **D** (store indeksi) | **Yarısı.** Senkron okuma 22,4 ns'lik indeks döngüsünü böler. Hazır bayraklar kalır, ama o yol ihlalde değil (+0,930 ns) |
| **A** (load) | **Yalnızca indeks yarısı.** 25,2 ns'lik döngü bölünür. En kötü iç yol (`iq_q -> pend_zero`, -1,055 ns) `vlsu_core` içinde olduğu için **kalır** |

Yani yeni VRF tek başına 50 MHz'e yetmez; A yine gerekir (adım 5'te yapıldı). Kazanç şu: A'nın yeri artık VRF döngüsüne bağlı değil, yeniden seçilebilir. Deadlock riski sürdüğü için ayrı bir adım olmalı.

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
| **2** | Yanıt tamponu, 2 yazma portu ve aynı word'ü birleştirme, eski VRF ile | **Bitti**, en kötü +%0,01, WNS -1,987 -> -1,673 ns; sonuç Karar 2'de |
| **3** | 64 bitlik VALU ve çarpıcı, eski VRF ve register kilidiyle; bugünkü 10 işlem | **Bitti**; L0 tablosu datapath'in yeni hız tabanı, %2 kuralı oradan sürer. Sonuç Karar 3'ten önce |
| **4** | Bankalı LUTRAM VRF, senkron okuma, indeks ve operand kuyrukları | **Bitti**, en kötü +%0,57, 200T'de WNS -2,975 ns (43,5 MHz); sonuç Karar 3'ten önce |
| **5** | A kesimi ve çevrim eklemeyen kısaltmalar | **Bitti**, en kötü iç yol +0,920 ns, deadlock testleri geçti; sonuç Karar 3'ten önce |
| **6** | Zincirleme | `thrash_mix_modeB` kaybı kapanır |

**Adım 6 için not:** en az pay kalan word seçiminde (+0,920 ns). Zincirleme, register kilidini word'lere böler ve `vpu_sequencer` ile `vlsu_core` arasına yeni sinyaller ekler; bu yüzden sentez tekrar alınmalı, her uç için başlangıç gruplarına göre de listelenmeli (`yolg.tcl`). `vpu_vrf`'in `{cmd_id, vreg, word}` bildirimi hazır.

**Kaynaklar:** adım 1 sayacı, tablo betiği, adım 2-5 benchmark logları ve adım 5'in sequencer karşılaştırması (`kilit`) `~/vlsu_impl/faz5` (repo dışında); adım 2 ve 4 sentezleri `D:\cva6_synth\faz5_adim2` ve `faz5_adim4d` (önceki denemeler `faz5_adim4`, `faz5_adim4b`), adım 3 RTL'inin 200T karşılaştırması `faz5_adim3_200t`; adım 5 sentezi `faz5_adim5c` (yalnız kesim A `faz5_adim5`, ikinci deneme `faz5_adim5b`); `docs/vlsu_timing_plan.md` bölüm 3-5 (commit'siz); sentez logu `D:\cva6_synth\faz5_vrf\stdout.txt`; Ara `hardware/src/ara_soc.sv`. Flip-flop VRF'in ölçeklenmediği için çok portlu RAM'e geçilmesi yayında da var: [Vicuna, ECRTS 2021](https://drops.dagstuhl.de/entities/document/10.4230/LIPIcs.ECRTS.2021.1).
