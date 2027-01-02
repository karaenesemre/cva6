# VLSU Devir Notu (Phase 4B ve bellek sıralama düzeltmeleri sonu)

**Tarih:** 2 Ocak 2027. **Branch:** `exp/vlsu-portable-vl1d`. **Son RTL değişikliği:** Faz 5, adım 5: load yolunun zamanlama kesimleri (`vlsu_core.sv`, `vpu_sequencer.sv`).

Bu dosya, işe başka bir bilgisayarda veya yeni bir konuşmada devam etmek içindir. Sayıların tamamı [`vlsu_phase4b_report.md`](vlsu_phase4b_report.md) dosyasında, sıralama düzeltmeleri [`vlsu_memory_ordering_report.md`](vlsu_memory_ordering_report.md) dosyasında, önceki fazın sonuçları [`vlsu_phase4a_baseline.md`](vlsu_phase4a_baseline.md) dosyasındadır.

## 1. Durum

- **Phase 4B bitti.** Planlanan adımlar tamamlandı; Step 5, hedef tutturulduğu için atlandı.
- **Skaler ve vektör erişimler arasındaki sıralama hataları düzeltildi** (`1c775b920` ile `94cf1f398` arası). Ayrıntılar ve kabul edilen `s2v` yavaşlaması sıralama raporunda.
- **RO-vL1D yer değiştirme politikası her way sayısında Tree-PLRU** (1, 2, 4, 8 test edildi). 4-way zaten Tree-PLRU'ydu; diğerleri round-robin'di. Aynı cycle'da aynı set'e gelen hit ve refill'de hit'in güncellemesi artık kaybolmuyor. Benchmark'larda (L0 ve L80) hiçbir cycle değişmedi.
- **Fonksiyonel testlerin hepsi geçti.** Ara `rv64uv` testlerinde kalan kontroller 512 bitten uzun vektör istiyor (bir tanesi test hatası); Spike 512 bitte aynı sonucu veriyor.
- **İç yollar sentezde 50 MHz'i geçti (Faz 5, adım 5).** Tam VPU (`vlsu_ooc_top`, 200T): en kötü iç yol +0,920 ns, 31.683 LUT, 1.944 LUTRAM, 20.979 FF, 10 DSP. Yalnızca sentez sonrası; yerleştirme yapılmadı. Raporda kalan 57 hatalı uç SoC'de bağlı olmayan `vlsu_st_addr_o` ve `vlsu_st_addr_valid_o` çıkışları (WNS -1,420 ns).
- **Store kapısı yeniden yazıldı, davranış aynı.** Sıralama düzeltmeleriyle gelen `sel_store_req = req_store_valid && !host_order_stall` satırı alt sistemi 45,8'den 39,9 MHz'e düşürmüştü. Aynı koşul artık `req_store_valid` içinde.
- **vL1D adaptörü ikiye ayrıldı, davranış aynı.** Dış portları ve parametreleri değişmedi; hızlı testlerin her cycle'ında `2ab40bc95` ile bütün çıkışları aynı. Adaptörün 7 mutantı yakalandı; L0 ve L80 benchmark'larında 742 değerin hepsi aynı. Ayrıntılar aşağıda, sentez bölüm 5, madde 1'de.
- **vL1D denetimi lockstep'ten bağımsız.** Rastgele trafik her load'u kelimenin geçmişiyle, her AXI4 yazmasını kabul edilen store'larla karşılaştırıyor. `vl1d_sva.sv` AXI4, MSHR, WCB ve skaler store kurallarını denetliyor. Adaptörün zamanlaması bilerek değişince de geçerli kalıyorlar: repo dışındaki erken cevap ve next-line prefetch prototipleri bu denetimlerden geçti, bozuk veri orada da yakalandı.
- **vL1D'nin next-line prefetch'i varsayılan olarak açık (`PREFETCH = 1`, 1 Ocak 2027).** SoC testleri (14 program ve 10 rastgele seed) `L20`, `L40`, `L80` `serial` ve `L80` `pipelined`'da 96/96 geçti; `L0`'da 14/14. Hiçbirinde DRAM'den farklı cache satırı çıkmadı. Ortalama kazanç %2,2 ile %10,9 arasında, WNS değişmedi (bölüm 6, madde 1). Kurallar ve kısıt aşağıda.
- **`PREFETCH = 0` desteklenmeye devam ediyor.** Adaptörün çıkışları hızlı testlerin her cycle'ında `2ab40bc95` ile aynı. Lockstep testleri bu yüzden prefetch kapalı koşar.
- **VLSU'nun VRF'e yazma portu 8'den 2 × 64 bite indi (Faz 5, adım 2).** L0 benchmark'larında en kötü fark +1 çevrim. WNS -1,987'den -1,673 ns'ye iyileşti. Ayrıntılar `docs/vlsu_phase5_plan.md`'de.
- **VALU artık gerçek donanım (Faz 5, adım 3).** Çevrimde 64 bit işler (`vpu_pkg::DLEN`), çarpıcısı boru hatlı ve DSP48E1'e göre yazıldı; VRF portları `valid/ready`. Eski davranışsal VALU yalnızca birim testinin referans modeli (`verif/tb/vlsu_stress/vpu_valu_behav.sv`). Benchmark karşılaştırmalarında yeni taban, Faz 5 notundaki adım 3 tablosu.
- **VRF artık 4 bankalı LUTRAM (Faz 5, adım 4).** Banka başına tek yazma portu, 1 çevrimlik senkron okuma, `vlsu_core` içinde 2 word'lük operand kuyrukları. L0'da en kötü fark +%0,57 (`thrash_mix_modeB`). VRF yalnızca `DLEN = 64` için.
- **Load yolu kesildi (Faz 5, adım 5).** Bir select çevrimine sığmayan yanıtlar 1 çevrim geç biter, diğerleri etkilenmez. Hız farkları Faz 5 notunda.
- **Sıradaki iş:** Faz 5, adım 6 (zincirleme), kullanıcı onayı bekliyor. vL1D `a24ac6a7a`'da donduruldu: yalnızca hata düzeltmesi.

### vL1D modülleri

| Dosya (`core/vlsu/`) | İçerik |
|---|---|
| `vl1d_wcb_core.sv` | Skid, tag/data, Tree-PLRU, MSHR, WCB, uncached store, cevap sıralaması. AXI4'ü ve host'u bilmez |
| `vl1d_axi4_bridge.sv` | AXI4 kanalları, beat sayaçları, port 4'e giden 16 byte'lık invalidation'lar, skaler store snoop'larının girişi |
| `vlsu_vl1d_axi_adapter.sv` | İkisini bağlayan sarmalayıcı |

Çekirdek ile köprü arasındaki kurallar:

- **Araya register eklenmedi, skid'in önünde mantık yok.** Köprü, kabul ettiği yazmanın adres ve verisini numarasıyla çekirdekten okur.
- **Okuma:** her beat satırdaki yerini (`rd_rsp_beat`) taşır, sıra serbesttir. AXI4 köprüsü hep 0'dan sayar.
- **Yazma üç ayrı olayla biter:** `wr_data_done` (adres ve veri alındı), `wr_cmpl` (herkes görüyor; load'lar ve skaler store'lar ilerleyebilir), `wr_release` (WCB girişi boşaldı).
- **Snoop:** `snp_req` ve `snp_rsp` valid/ready ile çalışır. CVA6 snoop'u tekrarlayamaz, bu yüzden köprü cevabı hep kabul eder ve `ready` hep 1 kalır. `ready` düşerse köprüdeki `a_snoop_lost` assertion'ı simülasyonu durdurur.
- **`no_install`** (eski adı `poisoned`): refill sürerken satır değişti; bekleyen load'lar cevaplanır ama satır cache'e yazılmaz. Sayaç portunun adı (`vl1d_mshr_poison_o`) aynı kaldı.

### Next-line prefetch (`PREFETCH`)

Bir load satırı ıskaladığında, ya da önceden getirilmiş bir satırı ilk kez kullandığında, sonraki satır istenir. Takip 4 girişlik bir tabloda. Mantık `vl1d_wcb_core.sv` bölüm 6B'de.

| Yer | Parametre |
|---|---|
| `vlsu_vl1d_axi_adapter` | `PREFETCH` (1), `PF_REGION_BASE` (`0x8000_0000`), `PF_REGION_LENGTH` (`0x4000_0000`) |
| `vlsu_top` | `VL1D_PREFETCH`, `VL1D_PF_REGION_BASE`, `VL1D_PF_REGION_LENGTH`, aynı varsayılanlarla |
| `ariane` | `VLSU_VL1D_PREFETCH` (1). Bölgeyi `CVA6Cfg`'nin ilk cached bölgesinden alır; bu SoC'de DRAM'in kendisi |
| SoC simülatörü | Açık; `VFLAGS=-DVLSU_VL1D_NO_PREFETCH` ile kapatılır |

Prefetch yalnızca şu koşullarda yapılır:

- **Yoldaki skaler store yokken** (`host_stbuf_empty_i = 1`). Store'un snoop'u verisinden önce gelir; arada okunan satır eski kalırdı.
- **Normal bellek bölgesinde.** `vlsu_core` her isteği cacheable gönderdiği için aygıt adresleri yalnızca bu aralık kontrolüyle ayrılıyor. Aralık 4 KiB'ın katı olmalı ve içinde okuması yan etkili hiçbir şey bulunmamalı.
- **Aynı 4 KiB sayfa içinde.** Sonraki sayfanın izni bilinmiyor.
- **En az 2 MSHR load'lara kalıyorsa**, satır cache'te, MSHR'da veya WCB'de yoksa. Tag portunda snoop'un önceliği var.

Hatalı gelen satır cache'e yazılmaz.

> **Kısıt: DMA ve debug modülünün yazmaları vL1D'ye ulaşmaz.** vL1D yalnızca bu çekirdeğin skaler store'larını (snoop) ve kendi vektör store'larını görür. Başka bir master DRAM'e yazarsa vL1D'deki eski satır geçerli kalır ve sonraki vektör load'u eski veriyi okuyabilir. `FENCE` vL1D'yi boşaltmaz; yazılımın vL1D'yi boşaltacağı bir komut da yok.
>
> - Bu kısıt prefetch'ten önce de vardı, ama yalnızca programın okuduğu satırlar için. `PREFETCH = 1` iken **programın hiç okumadığı bir sonraki satır** da (aynı 4 KiB sayfada) cache'te olabilir.
> - Örnek: program DMA tamponunun hemen önündeki satırı vektörle okur, DMA tamponu doldurur, program tamponu vektörle okur. Prefetch yokken doğru veri gelir, prefetch varken eski veri gelebilir.
> - Vektörle okunacak DMA tamponları için: tamponu 4 KiB sınırına hizala, uzunluğunu 4 KiB'ın katı yap ve DMA bitmeden içinden vektörle okuma. Bu, prefetch'in getirdiği farkı kapatır. Aynı tampon tekrar doldurulacaksa prefetch kapalıyken de yetmez, çünkü eski satırlar hâlâ cache'te olabilir.
> - Skaler load'lara geçmek çözüm değil: HPDCache de DMA'yı görmez ve bu hedefte `FENCE` onu boşaltmaz (`DcacheFlushOnFence = 0`).
> - Debug modülünün belleğe doğrudan yazmaları (system bus access) için de aynısı geçerli. Çekirdeğin çalıştırdığı store'lar snoop üretir, onlarda sorun yok.
> - Karar (1 Ocak 2027): `FENCE`'te boşaltma şimdilik eklenmiyor. DMA yapan bir aygıt ile vektör kodu aynı tamponu paylaşacaksa bu karar yeniden ele alınmalı.

## 2. Yapılanlar

| Step | Commit | İçerik |
|---|---|---|
| 1 | `a45ec9a0d` | vL1D her cycle bir hit döndürüyor |
| 2 | `d0b2ec318` | Unit-stride, mask ve whole-register load'lar her hizalamada cycle başına 8 byte'a kadar |
| 3 | `37e650da5` | Aynısı store'lar için (64 bit residue register) ve write buffer (WCB) flush kuralı |
| 4 | `8a3124106` | `VLSU_ST_TIDS` parametresi (2-4, varsayılan 2) |
| 5 | - | Atlandı |
| 6 | `1c5892d59` | Rapor, sweep verisi, senkron Vivado paketi |

Seçilmiş sonuçlar (cycle, seri gecikme):

| Benchmark | 4A | 4B | Ara (verilen hedef) |
|---|---:|---:|---:|
| `micro_unit` L0 (hedef 1.400) | 2.496 | 1.350 | 1.206 |
| `unit_e8` L0 | 10.075 | 1.366 | - |
| `unit_e32_off1` L0 | 3.589 | 1.411 | trap |
| `reuse_8K_x8` L80 | 27.183 | 19.381 | 49.174 |
| `bench_rvv_iaxpy` L0 | 9.731 | 8.565 | 1.919 |
| `bench_rvv_spmv` L80 | 50.220 | 49.836 | 209.521 |

4B RTL'inde doğrulama (sıralama düzeltmelerinden sonraki sonuçlar raporunda): stress iki backend'de 84/84, coherence 11/11, order-sync geçti, mutant 29/29 yakalandı, SoC testleri 40/40, benchmark koşuları 72/72.

## 3. Alınan kararlar

| Karar | Gerekçe |
|---|---|
| Step 5 yalnızca `micro_unit` L0 1.400 cycle'ı aşarsa yapılacaktı | Sonuç 1.350, bu yüzden atlandı |
| Store TID varsayılanı 2 | 3 TID, L0'da %1-2 kazandırıyor ama hizasız erişimi L80'de yaklaşık %25 yavaşlatıyor; 4 TID, L0'da birçok testte 2'den yavaş |
| `WCB_IDLE_FLUSH_CYC = 96`, boş WCB girişi yokken `WCB_FULL_FLUSH_CYC = 8` | Yalnızca 32: hizasız store'lar L80'de %8-10 yavaş. Yalnızca 96: `vsse16_s8` L20'de %18 yavaş. İki eşik birlikte ikisini de çözüyor |
| İki yavaşlama kabul edildi | `micro_gather_clustered` L20 +%3,2 (82 cycle), `vsse8_s3` L80 +%2,6 (60 cycle) |
| Load stream'leri her beat'te sırayla ilerliyor | Tek stream portu tutunca `spmv` L80'de %2,8 yavaşlıyordu |
| WCB eşikleri `vlsu_top`'ta parametre | `VL1D_WCB_IDLE_FLUSH`, `VL1D_WCB_FULL_FLUSH`; Phase 6'da ayarlanabilsin diye |
| Cache, WCB ve MSHR boyutları değişmedi | Küçültme Phase 6'ya bırakıldı |
| Next-line prefetch seçildi; stream buffer ve AXI4 `WRAP` iptal | Prototip ölçümlerine göre (1 Ocak 2027) |
| Prefetch için %2 sınırının tek istisnası `short_vl1_m1` | Kullanıcı kabul etti; diğer testlerde sınır geçerli |
| Prefetch varsayılan olarak açık | Kullanıcı onayladı (1 Ocak 2027); benchmark, sentez ve `L0`-`L80` SoC testleri temiz |
| Early restart prefetch'in benchmark ve sentezinden sonra | `mask_e32_50` kaybının nedeni de o adımda incelenecek |

## 4. Çalışma kuralları

- **Push'u yalnızca kullanıcı yapar.** Claude sadece yerel commit atar, `git push` çalıştırmaz.
- `core/cache_subsystem/hpdcache` submodule'üne dokunulmaz ve stage edilmez. İçindeki 12 dosyalık değişiklik `verif/patches/hpdcache-bufferable-attribute.patch` patch'idir.
- `docs/diagrams/` ve `docs/vlsu_master_dossier.md` takip edilmeyen kişisel dosyalardır, commit'lere girmez.
- `run_vlsu_bench.py` içindeki instret koruması açık kalır (bölüm 5, madde 5).
- Bir 4A sonucuna göre %2'den fazla yavaşlama çıkarsa durulur ve kullanıcıya sorulur.
- `MEM_BACKEND=0` ve `direct` backend çalışır kalmalıdır.

### Test kuralı

- **Varsayılan doğrulama (ara commit, küçük değişiklik): yalnızca hızlı testler.** `vlsu_stress` iki backend'de, `order-sync`, SoC `L0` fonksiyonel testleri ve vL1D seti (`run_vl1d_quick.py`: coherence C1-C13, replacement P1-P4, tek başına `vl1d_wcb_core`, rastgele trafik; coherence, çekirdek ve rastgele trafik `PREFETCH = 1` ile de; mutant yok). `vl1d_sva.sv` vL1D setinde ve stress'te kendiliğinden, SoC'de `VFLAGS` ile bağlanıyor. Komutlar bölüm 7'de.
- **Ağır testler kullanıcı açıkça istemedikçe başlatılmaz:** mutantlar, `L20`-`L80` sweep, benchmark'lar, rastgele seed'ler.
- Bir değişiklik için ağır testlerden biri gerekli görülürse önce kullanıcıya sorulur. Soruda tahmini süre ve kısa gerekçe bulunur; test ancak onaydan sonra başlar.

Süre tahmini için ölçülen değerler (30 Aralık 2026, 16 GB RAM, i7-12700H, aynı anda en fazla iki iş):

| Ağır test | Süre |
|---|---|
| 32 birim mutant (M1-M38) | 45 dakika |
| SoC mutantları | 20-25 dakika |
| Yalnızca prefetch mutantları (M39-M51, `--mutant _pf_ --skip-baseline`) | 1,5 dakika |
| Köprü mutantları (M52, M53, `--mutant _bridge_ --skip-baseline`) | 1 dakika |
| SoC testleri (10 rastgele seed dahil) + benchmark'lar | backend ve gecikme başına 10-25 dakika |

## 5. Açık sorunlar

1. **Zamanlama (en önemlisi).** Vivado 2023.2, `xc7a100tcsg324-1`, 20 ns, yalnızca sentez sonrası, `vlsu_subsys_ooc_top`:

   | | 4A | 4B | Sıralama + Tree-PLRU | Yeni store kapısı | vL1D ayrımı | Prefetch açık |
   |---|---:|---:|---:|---:|---:|---:|
   | WNS (ns) | -2,216 | -1,845 | -5,078 | -1,960 | -1,987 | **-1,987** |
   | Tahmini Fmax (MHz) | 45,0 | 45,8 | 39,9 | 45,5 | 45,5 | **45,5** |
   | Hatalı endpoint | 4.522 | 4.626 | 6.021 | 5.272 | 5.637 | **5.637** |
   | LUT | 20.105 | 21.818 | 23.432 | 23.240 | 23.266 | **22.997** |
   | Flip-flop | 16.570 | 17.102 | 17.093 | 17.106 | 17.126 | **17.377** |

   - Ayrımda en kötü iç yol: `iq_q` -> `cq_q[waiters]`, -1,987 ns. `vlsu_core` -> skid +2,367 ns, bellek yanıtı -> skid +6,718 ns, skid -> cache/WCB +9,803 ns.
   - "Prefetch açık" sütununda yanıt yolunun payı azaldı: bellek yanıtı -> skid +5,817 ns, vL1D -> `vlsu_core` +0,194 ns (ayrımda +1,095). LUT farkı sentezin oynaklığı; aynı davranıştaki `PREFETCH = 0` 24.144 LUT çıktı.
   - vL1D ayrımı en kötü yolu değiştirmedi: yol değişmeyen `vlsu_core` içinde, mantık gecikmesi aynı, 0,027 ns fark tahmini kablo gecikmesinden. TNS -6.514'ten -6.380 ns'ye iyileşti. Hatalı endpoint'lerdeki 365 artışın yeri incelenmedi; kullanıcı farkı kabul etti.
   - **Faz 5 adım 2 (2 yazma portu):** WNS -1,673 ns (46,1 MHz), 373 hatalı endpoint, 21.963 LUT, 17.929 FF, vL1D -> `vlsu_core` +1,936 ns. En kötü yol SoC'de bağlı olmayan `vlsu_st_addr_o` çıkışında; en kötü iç yol `iq_q -> pend_zero`, -1,055 ns.
   - Kapının eski yazımında Vivado `st_war_blocked` hesabını seri bir LUT zinciri olarak kuruyor. Kapı kaldırılınca WNS 4B ile birebir aynı oluyor, yani neden kesin.
   - Kazanç Vivado'nun sentez kararına bağlı. `vlsu_core` tek başına sentezlenirken kapı kapalı olduğu için sorunu göstermiyor; her RTL değişikliğinden sonra `vlsu_subsys_ooc_top` sonucuna da bakılmalı.
   - **Faz 5 adım 4 (tam VPU, `vlsu_ooc_top`, `xc7a200tsbg484-1`):** WNS -2,975 ns (43,5 MHz), 525 hatalı endpoint, 30.168 LUT, 1.812 LUTRAM, 20.969 FF, 7,5 BRAM, 10 DSP. En kötü yol `vlsu_core` içinde, `cq_q` waiter'ları -> `pend_zero`. Vivado 200T'de daha yüksek tel gecikmesi tahmin ediyor: adım 3 RTL'i 200T'de -2,549 ns, 100T'de -1,673 ns. Karşılaştırmayı aynı parçada yap. Komut: `-tclargs xc7a200tsbg484-1 vlsu_ooc_top`; 7 dakika, 3 GB.
   - **Faz 5 adım 5 (aynı komut):** en kötü iç yol +0,920 ns, hatalı iç uç yok; bağlı olmayan çıkışlarla WNS -1,420 ns, 57 hatalı uç. 31.683 LUT, 1.944 LUTRAM, 20.979 FF, 7,5 BRAM, 10 DSP. Vivado'nun sonucu oynak: davranışı aynı RTL'de sınırdaki yollar bir sentezden diğerine 2 ns'den fazla değişti. Yolları uç başına değil, başlangıç grubuna göre de listele; en kötü zincir arkasındakileri gizler.
   - `MEM_BACKEND=0` için skid yok.
2. **`micro_gather_clustered` L20 yavaşlamasının nedeni bilinmiyor.** WCB eşiklerinden bağımsız.
3. **Store instruction'ları arasındaki boşluk.** Yaklaşık 3 cycle, `micro_unit` için toplam yaklaşık 95 cycle. RTL'den tahmin edildi, ölçülmedi.
4. **`iaxpy` L0'da Ara'dan yaklaşık 4,5 kat yavaş.** Bu fazda incelenmedi.
5. **Simülatörler dışarıdan durdurulabiliyor.** Kaynağı bulunamadı; `ariane_tb` bu durumda yine de `SUCCESS` yazıyor. Kesilen koşuları `run_vlsu_bench.py` instret karşılaştırmasıyla reddediyor, ama yalnızca `SUCCESS` satırına bakan başka script'ler korumasız. Bir simülatör 2,4 GB'a kadar RAM kullanıyor: 15-16 GB'lık makinede en fazla 3 tane, WSL varsayılan ayarında en fazla 2 tane çalıştırılmalı.
6. **`shared` arka uçta bölge monitörü yok.** Mikro testlerin gecikmeli ölçümü `--full-latency` ister, yoksa araç hata verir.
7. **`vlsu_elem_req_cnt` eski raporlarla karşılaştırılamaz.** Hızlı yolda artık element değil, 8 byte'a kadar beat sayıyor. Karşılaştırma için `vlsu_l1d_req_cnt` kullanılmalı.

8. **Uncached store'un port 4 invalidation'ı kaybolabilir.** `B` cevabı geldiği cycle'da köprünün invalidation kuyruğu doluysa istek düşer ve HPDCache'te eski satır kalır. Bugün oluşmuyor, çünkü `vlsu_core` her isteği cacheable ve idempotent gönderiyor. Uncached vektör store'lar açılmadan önce düzeltilmeli (`vl1d_axi4_bridge.sv`, "Known gap"). Rastgele trafik bu durumu oluşturuyor; hata vermiyor, sayıyor (`uncached_invals_lost`, 1 milyon cycle'da 16). Köprü düzeltilince `tb_vlsu_vl1d_fuzz.cpp` içindeki istisna kalkmalı, `vl1d_sva.sv` içindeki sayaç da assertion olmalı.
9. **WCB yazmalarının `BRESP` hatası yok sayılıyor.** Store'lar satır yazılmadan önce emekli olduğu için hata bir instruction'a bağlanamıyor ve hiçbir yere bildirilmiyor. Uncached store'lar hatayı cevapta taşıyor.
10. **Maskeli fault-only-first load fazla büyük `vl` döndürebilir** (`vle*ff.v ..., v0.t`, segmentsiz). Hatalı yanıt, maskeyle kapalı bir elemanın atlandığı çevrimde seçilirse atlama dalı `has_more`'u geri yazar, load durmaz ve daha sonraki bir hata `vl`'yi büyütür. Stress ortamında yeniden üretildi (beklenen `vl` 2, dönen 20). **Düzeltme:** `cand_mask_skip_fire` dalındaki tek `has_more` ataması, aynı çevrimde o load'un hatalı yanıtı bitiyorsa 0 yazmalı. Koşul `sel_fin` ile kurulmalı; `sel_last` adım 5'te kesilen zinciri geri getirir. Daha önce denenen 5 satırlık hali `sel_last` kullanıyordu.
11. **`vredsum` yanlışlıkla geçersiz komut sayılabilir.** `vstart != 0` ile çalışan önceki komut commit beklerken `vredsum` gelirse sequencer eski `vstart`'ı görüp komutu reddeder; kabul yolundaki bekleme (`sb_has_uncomm_vstart`) ret yolunda yok. **Düzeltme:** ret yolunda `host_issue_ready_o = !sb_has_uncomm_vstart`. CVA6'nın sürücüsü bu sıralamaya izin veriyor (`cvxif_issue_register_commit_if_driver.sv`); gerçekten oluştuğu `csrw vstart,1; sd; vadd.vv; vredsum.vs` ile SoC'de denenmedi.
12. **`vmv.s.x`, `vstart >= vl` iken de yazıyor.** Yalnızca `vl != 0` denetleniyor (`vpu_sequencer.sv`); RVV 1.0 bu durumda yazmamasını ister. Koddan okundu, test edilmedi. Yalnızca `vstart` CSR'ına sıfırdan farklı değer yazan yazılım etkilenir.

8 ve 9 modül ayrımından önce de vardı; davranış değişmesin diye düzeltilmedi. 10 ve 11 Faz 5 adım 4, 12 ise adım 5 incelemesinde bulundu; üçü de bu adımlardan eski.

## 6. Sıradaki adımlar

1. **Prefetch kapandı; karar verildi: vL1D donduruldu, Faz 5 sürüyor (`docs/vlsu_phase5_plan.md`).** Ölçümler `e80dfcb0f` RTL'i ile, varsayılan dışında aynı kod:
   - **Benchmark (50 test, `PREFETCH = 1`'in `0`'a göre ortalaması):** L0 -%2,2, L20 -%7,9, L40 -%5,7, L80 `serial` -%3,0, L80 `pipelined` -%10,9. %2'yi aşan tek yavaşlama kabul edilen `short_vl1_m1`: en fazla +%10,7 (L40, 96 cycle).
   - **Sentez:** WNS iki durumda da -1,987 ns. Flip-flop +250. TNS -6.734'ten -6.985 ns'ye kötüleşti; fark MSHR'dan VRF'e giden yanıt yolunda.
   - **SoC testleri:** `L20`-`L80`'de 96/96, 0 DRAM farkı.
   - `mask_e32_50` iz incelemesi ve early restart ertelendi.
2. **RTL değişince Vivado sentezini yenile.** `verif/synth_vivado_ooc/` son RTL ile senkron ve tek başına yeterli. Prefetch açık gelir, ikinci komut kapalısı; raporlar aynı klasöre yazıldığı için paketi her koşuda yeni bir klasöre kopyala:
   ```powershell
   vivado -mode batch -nojournal -nolog -source synth_ooc.tcl
   vivado -mode batch -nojournal -nolog -source synth_ooc.tcl -tclargs xc7a100tcsg324-1 vlsu_subsys_ooc_top 0
   ```
   Önce `reports/summary.txt`, sonra `reports/vlsu_subsys_ooc_top/timing_skid_paths.rpt` ve `reports/vlsu_core/timing_summary.rpt` dosyalarına bak.
3. **Sonucu bölüm 5, madde 1'deki tabloyla karşılaştır.**
4. **Pipeline register (öneri, henüz onaylanmadı).** Load ve store için adres hesabı ile sıralama kontrolleri arasına. Cycle kaybettirebilir; ayrı bir adım olarak planlanıp doğrulanmalı. Yalnızca mask yolu kaçarsa mask penceresini bir beat önceden register'lamak yeterli olabilir.
5. **Phase 6:** cache, WCB ve MSHR boyutlarının profillere göre ayarlanması.
6. **`mshr_data_q` distributed RAM olabilir (öneri, henüz onaylanmadı).** 8 satır x 8 kelime x 64 bit bugün 4.096 flip-flop, alt sistemin %24'ü. Kelime başına asenkron okunan bir 8x64 banka ile davranış aynı kalır; LUT etkisi ölçülmedi. Lockstep ve sentezle doğrulanmalı.
7. **`a_skid_fifo_order` karşılaştırması (`vl1d_wcb_core.sv:207`) `==` yerine `===` olmalı (henüz uygulanmadı).** Yalnızca 4-state simülatörde yanlış alarm verebilir, donanımı etkilemez; xsim veya UVM'e geçmeden önce yapılmalı.

## 7. Başka bilgisayarda kurulum

Codespace'teki araçlar: Ubuntu 24.04, Verilator 5.020, `riscv64-unknown-elf-gcc` 13.2, g++ 13.3, Python 3.14. Bu adımlar yeni bir makinede henüz denenmedi. Windows'ta WSL2 içinde Ubuntu 24.04 önerilir; repo `/mnt/c` altında olmamalı.

```bash
sudo apt install -y git build-essential verilator gcc-riscv64-unknown-elf python3
git clone -b exp/vlsu-portable-vl1d https://github.com/karaenesemre/cva6 /workspaces/cva6
cd /workspaces/cva6 && git submodule update --init --recursive
git -C core/cache_subsystem/hpdcache apply "$PWD/verif/patches/hpdcache-bufferable-attribute.patch"
```

**Git'te olmayanlar, elle taşınmalı:** `build/spike_install` (SoC simülatörü için gerekli), `build/p4a_result` (4A sentez raporları), `docs/diagrams/`, `docs/vlsu_master_dossier.md`.

Hızlı testler (varsayılan doğrulama):

```bash
# Stress (backend başına 104/104 beklenir, yaklaşık 1'er dakika). VRF'e dokunan değişikliklerde ayrıca --vrf-stall ile: VRF isteklerin dörtte birini rastgele reddeder
python3 verif/tb/vlsu_stress/run_vlsu_stress.py --rebuild --backend vl1d_axi
python3 verif/tb/vlsu_stress/run_vlsu_stress.py --rebuild --backend direct
# VALU ve VRF birim testleri (yaklaşık 10 saniye, 12/12 ve 4/4 beklenir). VALU davranışsal modelle karşılaştırılır
python3 verif/tb/vlsu_stress/run_valu_test.py
# vL1D seti (yaklaşık 1 dakika). PREFETCH=0 iken adaptörü her cycle'da LOCKSTEP_REF (2ab40bc95) ile karşılaştırır; ref commit'i git geçmişinde olmalı.
# Zamanlama bilerek değiştirildiğinde: --no-lockstep, ya da --ref <yeni commit>. Diğer bütün denetimler açık kalır.
# Rastgele trafik ayrıca bozuk okuma verisi, bozuk yazma verisi ve atlanan snoop ile koşulur; bu üç koşunun hata vermesi beklenir.
# _pf ile bitenler PREFETCH=1; onlarda referans RTL'de prefetch olmadığı için lockstep yok.
python3 verif/tb/vlsu_stress/run_vl1d_quick.py
# Aynı karşılaştırma stress içinde: run_vlsu_stress.py --rebuild --backend vl1d_axi --lockstep (prefetch'i kapatır). Yalnızca kapatmak için: --no-prefetch
# Order-sync (yaklaşık 1 dakika, result=PASS beklenir)
PYTHONPATH=verif/tb/vlsu_stress python3 -c 'import run_mutation_test as m; ok, exe, log = m.build_order_sync_tb(m.VLSU_SRC_DIR, m.REPO_DIR / "build/order_sync", 4); print(exe if ok else log)'
build/order_sync/Vtb_vlsu_order_sync
# SoC L0 fonksiyonel testleri (14 program, rastgele seed yok; vL1D kuralları bağlı, cache satırları DRAM ile karşılaştırılır).
# Loglardaki [vl1d_dram] satırında bad=0 olmalı.
VFLAGS="$PWD/verif/tb/vlsu_stress/vl1d_sva.sv $PWD/verif/tb/vlsu_bench/vl1d_dram_check.sv" verif/tb/vlsu_bench/build_sim.sh build/sim_quick
python3 verif/tb/vlsu_bench/run_vlsu_bench.py --sim quick=build/sim_quick/Variane_testharness --out build/quick --lat 0 --set tests
# Aynı testler SoC içinde lockstep ile (PREFETCH=0): build_sim.sh'tan önce
export VFLAGS="-DVLSU_VL1D_NO_PREFETCH $(python3 -c "import sys; sys.path.insert(0,'verif/tb/vlsu_stress'); import run_vlsu_stress as s; print(*s.lockstep_files(s.REPO_DIR / 'build/soc_lockstep'))")"
```

Ağır testler (yalnızca kullanıcı isterse veya onaylarsa, bölüm 4):

```bash
# Coherence, replacement (1, 2, 4, 8 way), vL1D kuralları bağlı bench'ler (core_pf, coherence_pf, fuzz, fuzz_pf), order-sync ve stress baseline'ı, ardından 47 mutant: M1-M29, M35, M36, M38-M53 (4 çekirdekte yaklaşık 45 dakika, 5-6 GB disk)
python3 verif/tb/vlsu_stress/run_mutation_test.py --workers 4
# Yalnızca prefetch mutantları M39-M51 ve köprü mutantları M52-M53. Aynı anda tek komut: hazırlık dosyaları ortak.
python3 verif/tb/vlsu_stress/run_mutation_test.py --mutant _pf_ --skip-baseline
python3 verif/tb/vlsu_stress/run_mutation_test.py --mutant _bridge_ --skip-baseline
# SoC düzeyi mutantlar M30-M34 ve M37
python3 verif/tb/vlsu_bench/run_soc_mutants.py
# SoC simülatörü ve sweep
verif/tb/vlsu_bench/build_sim.sh build/sim_4b
python3 verif/tb/vlsu_bench/run_vlsu_bench.py --sim 4b=build/sim_4b/Variane_testharness --out build/sweep -j 2
# Sıralama, kesme, CSR ve rastgele testler
python3 verif/tb/vlsu_bench/run_vlsu_bench.py --sim 4b=build/sim_4b/Variane_testharness --out build/tests --lat 0 --set tests,random --seeds 10
# 4A ile karşılaştırma tabloları
python3 verif/tb/vlsu_bench/summarize.py 4A=verif/tb/vlsu_bench/results/phase4a:new 4B=verif/tb/vlsu_bench/results/phase4b:4b
```
