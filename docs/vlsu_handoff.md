# VLSU Devir Notu (Phase 4B ve bellek sıralama düzeltmeleri sonu)

**Tarih:** 30 Aralık 2026. **Branch:** `exp/vlsu-portable-vl1d`. **Son RTL değişikliği:** `94cf1f398` üzerine RO-vL1D için genel Tree-PLRU.

Bu dosya, işe başka bir bilgisayarda veya yeni bir konuşmada devam etmek içindir. Sayıların tamamı [`vlsu_phase4b_report.md`](vlsu_phase4b_report.md) dosyasında, sıralama düzeltmeleri [`vlsu_memory_ordering_report.md`](vlsu_memory_ordering_report.md) dosyasında, önceki fazın sonuçları [`vlsu_phase4a_baseline.md`](vlsu_phase4a_baseline.md) dosyasındadır.

## 1. Durum

- **Phase 4B bitti.** Planlanan adımlar tamamlandı; Step 5, hedef tutturulduğu için atlandı.
- **Skaler ve vektör erişimler arasındaki sıralama hataları düzeltildi** (`1c775b920` ile `94cf1f398` arası). Ayrıntılar ve kabul edilen `s2v` yavaşlaması sıralama raporunda.
- **RO-vL1D yer değiştirme politikası her way sayısında Tree-PLRU** (1, 2, 4, 8 test edildi). 4-way zaten Tree-PLRU'ydu; diğerleri round-robin'di. Aynı cycle'da aynı set'e gelen hit ve refill'de hit'in güncellemesi artık kaybolmuyor. Benchmark'larda (L0 ve L80) hiçbir cycle değişmedi.
- **Fonksiyonel testlerin hepsi geçti.** Ara `rv64uv` testlerinde kalan kontroller 512 bitten uzun vektör istiyor (bir tanesi test hatası); Spike 512 bitte aynı sonucu veriyor.
- **Zamanlama bilinmiyor.** 4B henüz Vivado'da sentezlenmedi. 4A zaten 50 MHz'i 2,2 ns farkla kaçırıyordu.
- **Sıradaki iş:** 4B'nin Vivado sentezi (bölüm 6).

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

## 4. Çalışma kuralları

- **Push'u yalnızca kullanıcı yapar.** Claude sadece yerel commit atar, `git push` çalıştırmaz.
- `core/cache_subsystem/hpdcache` submodule'üne dokunulmaz ve stage edilmez. İçindeki 12 dosyalık değişiklik `verif/patches/hpdcache-bufferable-attribute.patch` patch'idir.
- `docs/diagrams/` ve `docs/vlsu_master_dossier.md` takip edilmeyen kişisel dosyalardır, commit'lere girmez.
- `run_vlsu_bench.py` içindeki instret koruması açık kalır (bölüm 5, madde 5).
- Bir 4A sonucuna göre %2'den fazla yavaşlama çıkarsa durulur ve kullanıcıya sorulur.
- `MEM_BACKEND=0` ve `direct` backend çalışır kalmalıdır.

## 5. Açık sorunlar

1. **Zamanlama (en önemlisi).** 4A sentezi (`xc7a100tcsg324-1`, 20 ns, yalnızca sentez sonrası): WNS -2,216 ns, 4.522 endpoint başarısız, yaklaşık 45 MHz.
   - Load yolu (stream seçimi, adres, eski store'larla karşılaştırma, sayaç): -2,216 ns.
   - Store yolundan `vlsu_st_addr_o` çıkışına: -1,882 ns.
   - Aynı store yolundan request skid'ine: +1,805 ns. **4B bu yola mux ve byte döndürme ekliyor, asıl risk burada.**
   - `MEM_BACKEND=0` için skid yok. Tek başına `vlsu_core` raporu elimizde değil.
2. **`micro_gather_clustered` L20 yavaşlamasının nedeni bilinmiyor.** WCB eşiklerinden bağımsız.
3. **Store instruction'ları arasındaki boşluk.** Yaklaşık 3 cycle, `micro_unit` için toplam yaklaşık 95 cycle. RTL'den tahmin edildi, ölçülmedi.
4. **`iaxpy` L0'da Ara'dan yaklaşık 4,5 kat yavaş.** Bu fazda incelenmedi.
5. **Simülatörler dışarıdan durdurulabiliyor.** Kaynağı bulunamadı; `ariane_tb` bu durumda yine de `SUCCESS` yazıyor. Kesilen koşuları `run_vlsu_bench.py` instret karşılaştırmasıyla reddediyor, ama yalnızca `SUCCESS` satırına bakan başka script'ler korumasız. Bir simülatör 2,4 GB'a kadar RAM kullanıyor: 15-16 GB'lık makinede en fazla 3 tane, WSL varsayılan ayarında en fazla 2 tane çalıştırılmalı.
6. **`shared` arka uçta bölge monitörü yok.** Mikro testlerin gecikmeli ölçümü `--full-latency` ister, yoksa araç hata verir.
7. **`vlsu_elem_req_cnt` eski raporlarla karşılaştırılamaz.** Hızlı yolda artık element değil, 8 byte'a kadar beat sayıyor. Karşılaştırma için `vlsu_l1d_req_cnt` kullanılmalı.

## 6. Sıradaki adımlar

1. **4B'yi Vivado'da sentezle.** `verif/synth_vivado_ooc/` son RTL ile senkron ve tek başına yeterli:
   ```powershell
   vivado -mode batch -nojournal -nolog -source synth_ooc.tcl
   ```
   Önce `reports/summary.txt`, sonra `reports/vlsu_subsys_ooc_top/timing_skid_paths.rpt` ve `reports/vlsu_core/timing_summary.rpt` dosyalarına bak.
2. **4A ile karşılaştır** (bölüm 5, madde 1'deki yollar).
3. **Pipeline register (öneri, henüz onaylanmadı).** Load ve store için adres hesabı ile sıralama kontrolleri arasına. Cycle kaybettirebilir; ayrı bir adım olarak planlanıp doğrulanmalı. Yalnızca mask yolu kaçarsa mask penceresini bir beat önceden register'lamak yeterli olabilir.
4. **Phase 6:** cache, WCB ve MSHR boyutlarının profillere göre ayarlanması.

## 7. Başka bilgisayarda kurulum

Codespace'teki araçlar: Ubuntu 24.04, Verilator 5.020, `riscv64-unknown-elf-gcc` 13.2, g++ 13.3, Python 3.14. Bu adımlar yeni bir makinede henüz denenmedi. Windows'ta WSL2 içinde Ubuntu 24.04 önerilir; repo `/mnt/c` altında olmamalı.

```bash
sudo apt install -y git build-essential verilator gcc-riscv64-unknown-elf python3
git clone -b exp/vlsu-portable-vl1d https://github.com/karaenesemre/cva6 /workspaces/cva6
cd /workspaces/cva6 && git submodule update --init --recursive
git -C core/cache_subsystem/hpdcache apply "$PWD/verif/patches/hpdcache-bufferable-attribute.patch"
```

**Git'te olmayanlar, elle taşınmalı:** `build/spike_install` (SoC simülatörü için gerekli), `build/p4a_result` (4A sentez raporları), `docs/diagrams/`, `docs/vlsu_master_dossier.md`.

Testler:

```bash
# Stress (backend başına 84/84 beklenir)
python3 verif/tb/vlsu_stress/run_vlsu_stress.py --rebuild --backend vl1d_axi
python3 verif/tb/vlsu_stress/run_vlsu_stress.py --rebuild --backend direct
# Coherence, replacement (1, 2, 4, 8 way), order-sync ve stress baseline'ı, ardından 32 mutant: M1-M29, M35, M36, M38 (4 çekirdekte yaklaşık 45 dakika, 5-6 GB disk)
python3 verif/tb/vlsu_stress/run_mutation_test.py --workers 4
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
