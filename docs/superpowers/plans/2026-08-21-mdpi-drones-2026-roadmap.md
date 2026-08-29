# MDPI Drones 2026 — Faz Yol Haritası

> **For agentic workers:** Bu bir *roadmap*'tir, doğrudan execute edilmez. Her fazın kendi
> detaylı plan dosyası vardır (`docs/superpowers/plans/2026-08-21-phaseN-*.md`).
> Bir fazı uygularken **REQUIRED SUB-SKILL:** `superpowers:subagent-driven-development`
> veya `superpowers:executing-plans`.

**Goal:** `droneproject`'i, MDPI *Drones* 2026 (Barselona) gönderimi için savunulabilir bir **sistem/altyapı makalesine** dönüştürmek — 12 hafta içinde.

**Architecture:** Mevcut C++20 çekirdeği korunur. Üç yapısal ekleme yapılır: (1) `ISwarmBackend`'e hedef-yazma ve cihaz-tarafı engel/çarpışma yüzeyi eklenerek CPU ve CUDA canlı yolları **tek bir simülasyon** haline getirilir; (2) `OperationsMonitor` metrikleri dışa aktarılıp headless bir toplu deney koşucusuyla sürülerek makalenin tüm ham verisi üretilir; (3) kontrolör bir arayüzün arkasına alınarak ablation ve gelecekteki baseline'lar mümkün kılınır. Ölçüm katmanı (benchmark, RTF, CI) en başta düzeltilir, çünkü sonraki her fazın kanıtı ona dayanır.

**Tech Stack:** C++20 · CMake 3.25+ presets · CUDA 12.9 · OpenMP · Catch2 v3.15 · OpenGL 4.5 / GLFW / Dear ImGui · IXWebSocket · PowerShell kabul betikleri · Python (yalnızca figür üretimi)

**Spec:** `docs/mdpi-drones-2026-action-plan.md`

---

## Kilitlenen kararlar

| Karar | Seçim | Sonucu |
|---|---|---|
| Makale yönü | **(a) Sistem/altyapı** | K1 (CUDA paritesi) ve K8 (kontrolör çoğulluğu) zorunlu hale geldi → P3 ve P4 |
| Lisans | **MIT** | P0 Task 1 |
| Takvim | **≤3 ay (12 hafta)** | Kapsam agresif şekilde kısıldı — aşağıdaki "Kapsam dışı" bölümüne bakın |

### Bu takvimde kapsam dışı bırakılanlar (makalede "Limitations" + "Future work" olarak yazılacak)

Bunlar bilinçli olarak **yapılmayacak** ve makalede açıkça beyan edilecektir:

- **Tam ORCA / CBF-QP baseline** (K8'in güçlü hali) → P4'te kontrolör *arayüzü* + APF ablation'ı ile sınırlanır
- **Sensör gürültüsü + kestirim katmanı** (K5) → `enable_sensors` ve gürültü alanları config'den **kaldırılır** ki ölü kod kalmasın; makalede "perfect state feedback" varsayımı açıkça beyan edilir
- **MAVLink / ROS 2 köprüsü** (K6) → future work
- **Haberleşme gecikme/kayıp modeli** (K7) → future work
- **Sim-to-real doğrulama** (M4.3) → future work; M4.1 (analitik basamak yanıtı) ve M4.2 (ground effect literatür karşılaştırması) yapılır
- **Rijit cisim / motor mixing dinamiği** (K2) → future work; model sınırı makalede "second-order point-mass with thrust-tilt approximation" olarak **dürüstçe** adlandırılır
- **Operatör kullanıcı çalışması** (M11) → ayrı bir makale

> **Dürüstlük kuralı:** Yukarıdakilerin hiçbiri gizlenmez. P7'de yazılacak "Limitations" bölümü bu listeyi birebir içerir. Hakem bunları kendi bulursa red; biz yazarsak olgunluk göstergesi olur.

---

## Global Constraints

Bu kısıtlar **her fazın her task'ı** için geçerlidir. `docs/gcs-and-ux-prompt.md` içindeki proje kısıtlarından ve mevcut test altyapısından türetilmiştir.

- **Golden trace'ler bit-birebir korunur.** `tests/test_golden_trace.cpp` ve `tests/test_phase3_trajectory.cpp` hiçbir fazda kırılamaz. Bir değişiklik trace'i değiştiriyorsa, o değişiklik ya yanlıştır ya da yeni bir trace sürümü + gerekçe dokümanı gerektirir.
- **Sıcak yolda heap tahsisi yok.** `tests/test_step_allocations.cpp` ve `tests/support/allocation_probe.hpp` yeşil kalmalıdır. Yeni metrik/export kodu **kontrol tick'i içinde** tahsis yapamaz.
- **UI `SwarmState`'e yazmaz.** Tüm komutlar `CommandCenter` üzerinden hedef yazar; ışınlanma (teleport) yoktur.
- **Fabrikasyon yok.** Modellenmeyen hiçbir büyüklük (GPS, link kalitesi, haberleşme, sağlık) uydurulup raporlanamaz. Bir alan modellenmiyorsa ya modellenir ya kaldırılır ya da "unavailable" olarak işaretlenir.
- **CPU-only derleme her zaman çalışır.** `DRONE_ENABLE_CUDA=OFF` ile tüm hedefler derlenmeli ve tüm CUDA-dışı testler geçmelidir.
- **Her faz kendi kabul betiğini ve kanıt dosyasını üretir**, mevcut `scripts/rN_acceptance.ps1` + `docs/evidence/rN-acceptance.md` desenine birebir uyarak.
- **Commit mesajları İngilizce**, mevcut `feat(scope):` / `test(scope):` / `docs:` desenine uyar. Dokümanlar Türkçe kalır.
- **Sürüm zemini:** C++20, CMake ≥3.25, CUDA 12.9, SM 8.6/8.9, Catch2 v3.15.0.

---

## Takvim

| Faz | Ad | Hafta | Süre | Bağımlılık | Risk |
|---|---|---|---|---|---|
| **P0** | Yayın hijyeni ve açık borçlar | 1 | 3–4 gün | — | Düşük |
| **P1** | Ölçüm doğruluğu + CI sertleştirme | 2 | 5 gün | P0 | Düşük |
| **P2** | Deney altyapısı (metrik export + toplu koşucu) | 3–4 | 8 gün | P1 | Orta |
| **P3** | CUDA özellik paritesi | 5–8 | 15 gün | P2 | **Yüksek** |
| **P4** | Kontrolör soyutlaması + ablation | 9 | 5 gün | P3 | Orta |
| **P5** | Deney kampanyası + figürler | 10 | 5 gün | P2, P3, P4 | Orta |
| **P6** | Yayın paketi (Docker, DOI, diyagram) | 11 | 4 gün | P5 | Düşük |
| **P7** | Makale yazımı | 12 | 5 gün | Hepsi | Orta |

**Kritik yol:** P1 → P2 → P3 → P5 → P7. P0, P4 ve P6 paralelleştirilebilir.

---

## P0 — Yayın hijyeni ve açık borçlar

**Detaylı plan:** `docs/superpowers/plans/2026-08-21-phase0-publication-hygiene.md`

**Amaç:** Editöryel red engellerini kaldırmak ve Faz 0'dan beri açık duran teknik borcu kapatmak.

**Neden şimdi:** Efor neredeyse sıfır, getiri en yüksek. `LICENSE` yokluğu tek başına MDPI'da Data Availability Statement'ı imkânsız kılar. `collision_radius` çelişkisi ise P2'de üretilecek **tüm çarpışma istatistiklerinin** anlamını belirsiz bırakır — deney altyapısı kurulmadan karara bağlanmalıdır.

**Kapsam İÇİ:**
- `LICENSE` (MIT), `CITATION.cff`, `docs/asset-licenses.md`
- `scripts/__pycache__/` temizliği + `.gitignore` doğrulaması
- `collision_radius` 0.3 m ↔ 1.0 m çelişkisinin karara bağlanması, testle sabitlenmesi, `docs/cpp-port-notes.md`'de kapatılması
- Config'deki ölü sensör alanlarının kaldırılması (K5 kapsam-dışı kararının gereği)
- Çalışma ağacındaki README yeniden yazımının commit'lenmesi
- `v1.0.0` git tag'i

**Kapsam DIŞI:** Zenodo yüklemesi (P6'da, çünkü veri henüz yok).

**Çıkış kriterleri:**
- [ ] `LICENSE`, `CITATION.cff`, `docs/asset-licenses.md` repoda ve `README.md`'den bağlanmış
- [ ] `git tag` çıktısı `v1.0.0` içeriyor
- [ ] `collision_radius` için tek bir değer seçilmiş, gerekçesi `docs/cpp-port-notes.md`'de yazılı, `tests/test_crash.cpp`'de bir REQUIRE ile sabitlenmiş
- [ ] `grep -rn "gps_noise_std\|imu_noise_std\|gps_update_rate\|enable_sensors" src/` → boş çıktı
- [ ] `ctest --preset windows-msvc` tam yeşil, golden trace testleri dahil
- [ ] `git status --short` boş

**Risk:** Düşük. Tek risk `collision_radius` değişiminin golden trace'i kırması — plan bunu ilk adımda ölçtürür ve kırılıyorsa değeri değiştirmemeyi (yalnızca belgelemeyi) şart koşar.

---

## P1 — Ölçüm doğruluğu + CI sertleştirme

**Amaç:** `swarm-benchmark`'ı hakem karşısında savunulabilir bir ölçüm aracına çevirmek ve CI'ın GPU yolunu gerçekten koruduğundan emin olmak.

**Neden şimdi:** P2'den P7'ye kadar üretilecek **her sayı** bu araçtan çıkacak. Metodoloji hatası burada düzeltilmezse 12 haftalık verinin tamamı yeniden koşulmak zorunda kalır.

**Kapsam İÇİ:**
- `bench/backend_benchmark.cpp`: `<cuda_runtime_api.h>` include'unu `#ifdef DRONE_HAS_CUDA` arkasına al; CMake'te `swarm-benchmark` hedefini `DRONE_ENABLE_CUDA` bloğundan çıkar (Y5)
- `step()`'i üretim tick'ine hizala: `compute_control(0.02F)` + **5 × `integrate(0.004F)`** (Y5)
- `Statistics`'e `mean_ms`, `stddev_ms`, `ci95_low_ms`, `ci95_high_ms`, `sample_count`, `repeat_count` ekle; CSV başlığını genişlet (Y5, M6)
- `--repeats N` (varsayılan 10) bayrağı: her (N, backend, search) hücresi için bağımsız tekrar (M6)
- `--seed` bayrağı: iş yükü üretimini seed'e bağla (M7'nin ön koşulu)
- **RTF metriği** (Y6): `rtf = simulated_seconds / wall_seconds`; CSV'ye sütun, konsola kolon
- `--drones` listesi CLI'dan verilebilsin (M5'in ön koşulu)
- CI (`.github/workflows/native.yml`): CUDA derleme job'ı (self-hosted veya `Jimver/cuda-toolkit`), Linux'ta `drone-view` derlemesi, `clang-tidy` job'ı, `-Werror` (O1, O2)

**Kapsam DIŞI:** Çoklu GPU koşusu (P5'te), NVML güç ölçümü (P5'te).

**Çıkış kriterleri:**
- [ ] `cmake --preset linux-gcc && cmake --build --preset linux-gcc --target swarm-benchmark` CUDA'sız makinede başarılı
- [ ] `swarm-benchmark --repeats 10 --seed 7 --csv out.csv` çalışıyor; CSV başlığı `drones,backend,search,seed,repeat,mean_ms,median_ms,p99_ms,stddev_ms,ci95_low_ms,ci95_high_ms,rtf`
- [ ] Bir birim testi, bilinen bir örnek dizisi için `mean/stddev/ci95`'i elle hesaplanmış değerlere karşı doğruluyor
- [ ] Bir birim testi, benchmark `step()`'inin `Simulation::step()` ile aynı substep sayısını (5) kullandığını doğruluyor
- [ ] CI'da CUDA job'ı yeşil; `-Werror` altında tüm hedefler derleniyor
- [ ] `docs/evidence/p1-benchmark-methodology.md` + eski/yeni sayı karşılaştırma tablosu

**Risk:** Düşük–orta. Üretim tick'ine hizalama, raporlanan ms/tick sayılarını **büyütecektir**; `gpu_crossover_n = 1250` sabiti yeniden ölçülmeli ve değişirse `src/core/backend.hpp` güncellenmelidir. Bu, README'deki crossover iddiasını da değiştirir.

---

## P2 — Deney altyapısı (metrik export + toplu koşucu)

**Durum:** ✅ Tamamlandı (2026-08-26). Kabul raporu:
`docs/evidence/p2-experiment-infrastructure.md`.

**Amaç:** Makalenin Sonuçlar bölümünün ham verisini üretebilen headless bir deney sistemi kurmak.

**Neden şimdi:** `OperationsMonitor` metrikleri **zaten hesaplıyor** ama hiçbir yere yazmıyor (Y7). Toplu koşucu olmadan Monte Carlo istatistiği (M7) fiziksel olarak üretilemez (Y8). P3'ün "parite gerçekten sağlandı mı?" sorusu da ancak bu araçla ölçülebilir.

**Kapsam İÇİ:**
- `src/control/metrics_recorder.{hpp,cpp}`: `TelemetrySnapshot` + `SwarmState` → `p2-v1` CSV. Bounded, non-blocking yazıcı kullanır; **kontrol tick'inde tahsis veya dosya I/O'su yapmaz**
- `RunnerOptions`'a `--sim-duration`, `--seed`, `--metrics`, `--metadata` ve `--metrics-period` eklendi
- `drone-sim` headless yolunda metrik kaydını bağla
- Türev metrikler: görev tamamlama süresi, yol uzunluğu, takılma (deadlock), kümülatif çarpışma ve muhafazakâr temas sayısı — `MetricsRecorder` içinde
- `scripts/run_experiments.ps1`: seed × N × senaryo × backend matrisi, koşu başına CSV/manifest/stdout/stderr ve `index.csv`
- `paper/tools/aggregate_metrics.py`: koşuları birleştirir, ortalama, örnek standart sapma ve %95 GA içeren ayrı uzun-format `aggregate.csv` üretir
- `tests/test_metrics_recorder.cpp`: birleşik monitor + recorder allocation probe dahil

**Kapsam DIŞI:** Figür üretimi (P5), yeni senaryolar (P5).

**Çıkış kriterleri:**
- [x] `drone-sim --headless --drones 500 --sim-duration 60 --seed 7 --metrics run.csv` tam sayı CPU tick sözleşmesiyle çalışıyor
- [x] `p2-v1`, 0.25 s varsayılan periyotta kimlik, zaman, swarm, güvenlik, yol ve görev yaşam döngüsü alanlarını yazıyor
- [x] Allocation probe, metrik kaydı **açıkken** sıcak yolda sıfır tahsis doğruluyor
- [x] Varsayılan 3 seed × 2 N × 1 senaryo × CPU matrisi altı bağımsız koşu ve tam artifact seti üretiyor
- [x] `paper/tools/aggregate_metrics.py` ayrı, GA'lı `aggregate.csv` üretiyor ve ham dosya hash'lerini değiştirmiyor
- [x] `docs/evidence/p2-experiment-infrastructure.md` + `docs/evidence/p2-sample/`

**Risk:** Orta. Ana risk, metrik kaydının sıcak yolda tahsis yapması (global kısıtı kırar) — plan, `FrameRecorder`'ın mevcut bounded ring desenini yeniden kullanmayı ve allocation probe'u ilk task'ta yazmayı şart koşar.

---

## P3 — CUDA özellik paritesi ⚠️ kritik yol

**Amaç:** CUDA canlı yolunu, CPU canlı yolu ile **aynı simülasyon** haline getirmek: engel kaçınma, çarpışma tespiti ve GCS komutları GPU'da da çalışsın.

**Neden şimdi:** (a) yolunun tek dayanağı budur. Bu faz olmadan "10.000 drone" ile "operatör-döngüde GCS" aynı cümlede kullanılamaz (K1).

**Kapsam kısıtlaması — dikkat:** Formasyon slot üretimi ve görev planlama **GPU'ya taşınmaz**. Bunlar O(N) CPU işleridir; CPU'da hesaplanıp hedef dizisi olarak cihaza yüklenir. GPU'ya taşınan yalnızca **kontrol döngüsünün içi**dir. Bu, fazın kapsamını yaklaşık üçte bire indirir ve 15 günde bitirilebilir kılar.

**Kapsam İÇİ:**
- `ISwarmBackend`'e üç sanal metot: `set_targets(std::span<const float> x, y, z)`, `set_obstacles(std::span<const Obstacle>)`, `[[nodiscard]] std::span<const unsigned char> crashed() const`
- CPU backend'de bunların doğrudan (trivial) implementasyonu — golden trace'i değiştirmemeli
- CUDA backend'de: hedef yükleme (`cudaMemcpyAsync`, persistent staging buffer), engel SDF'sinin cihaz sabit belleğine/global tampona yüklenmesi, `apf_repulsion` kernel'ine SDF terimlerinin eklenmesi
- Yeni kernel: `detect_crashes` — `src/sim/crash.cpp`'nin cihaz karşılığı (simetrik canlı/canlı çiftler, engel SDF<0, enkaz sabitleme, kaskad maskeleme)
- `LiveSource`: CUDA dalında `Simulation` yerine backend'i süren ama **aynı** komut/görev/kayıt yolunu kullanan birleşik akış; `commands_available()` kapısının kaldırılması
- `FrameView`'ün CUDA dalında gerçek veri döndürmesi
- `tests/test_cuda_parity.cpp` (yeni): aynı seed, aynı senaryo, N=2000 için CPU ve CUDA yörüngelerinin toleranslı karşılaştırması (float32 birikimi nedeniyle bit-birebir **beklenmiyor**; tolerans belgelenir)

**Kapsam DIŞI:** Formasyon/görev üretiminin GPU'ya taşınması. Yaw hesabı (kapsam dışı listesinde).

**Çıkış kriterleri:**
- [ ] `drone-view --backend gpu --drones 10000` ile engellerin arasından uçuluyor, çarpışmalar sayılıyor, GCS komut düğmeleri **aktif**
- [ ] `tests/test_cuda_parity.cpp`: N=2000, 30 s koşuda CPU↔CUDA konum RMS farkı belgelenmiş tolerans içinde
- [ ] CPU golden trace testleri **değişmemiş** ve yeşil
- [ ] `scripts/r12_acceptance.ps1` + `docs/evidence/r12-acceptance.md` + ekran görüntüsü
- [ ] `README.md`'deki "State-changing GCS commands are intentionally CPU-live-only" cümlesi kaldırılmış
- [ ] P2 toplu koşucusu `--backend gpu` ile çalışıyor ve aynı metrik sütunlarını üretiyor

**Risk:** **YÜKSEK.** Bu fazın 15 günde bitmeme ihtimali gerçektir.

**Fallback (Hafta 8 sonunda bitmezse):** Faz durdurulur, makale (a) yolundan **(a′)** varyantına geçer: "GPU yolu, açık-döngü ölçek karakterizasyonu; kapalı-döngü operatör senaryoları CPU yolunda" şeklinde **açıkça** konumlandırılır ve K1 "Limitations"a yazılır. Bu durumda ölçek iddiası zayıflar ama makale hâlâ gönderilebilir. Karar noktası **Hafta 8 Cuma**.

---

## P4 — Kontrolör soyutlaması + ablation

**Amaç:** Kontrolörü bir arayüzün arkasına almak ve APF terimlerinin katkısını nicel olarak ölçmek.

**Neden şimdi:** K8'in bu takvimde ulaşılabilir hali budur. Tam ORCA/CBF baseline kapsam dışıdır; ama "platform çok-kontrolörlüdür" iddiası ve APF ablation'ı, sistem makalesi için yeterli algoritmik derinliği sağlar ve M3 karşılaştırma tablosunun kilit sütununu doldurur.

**Kapsam İÇİ:**
- `src/sim/controller_interface.hpp` (yeni): `IController` — `compute(const SwarmState&, const NeighborView&, std::span<float> out_ax/ay/az)`
- Mevcut APF kontrolörünün bu arayüzü implemente etmesi; golden trace **değişmemeli**
- Ablation varyantları, derleme-zamanı bayrağı değil **çalışma-zamanı** seçenekleri olarak: `--controller apf` (tam), `apf-no-tangent`, `apf-no-lookahead`, `apf-no-closing-rate`, `apf-naive` (yalnızca çekim + itme)
- `RunnerOptions`'a `--controller` bayrağı
- `tests/test_controller_ablation.cpp`: her varyantın deterministik ve çökmesiz olduğunu doğrular

**Kapsam DIŞI:** ORCA, CBF-QP, MPC — future work.

**Çıkış kriterleri:**
- [ ] `--controller apf` ile golden trace bit-birebir aynı
- [ ] Beş varyantın hepsi `drone-sim --headless` altında koşuyor
- [ ] P2 toplu koşucusu `--controller` matrisini destekliyor
- [ ] `docs/evidence/p4-controller-ablation.md`

**Risk:** Orta. Sanal çağrının sıcak yolda maliyeti — plan, arayüzün **tick başına bir kez** çağrılmasını (drone başına değil) şart koşar; aksi halde performans regresyonu olur ve P1 benchmark'ı bunu yakalar.

---

## P5 — Deney kampanyası + figürler

**Amaç:** Makalenin tüm sayısal sonuçlarını ve figürlerini üretmek.

**Kapsam İÇİ:**
- **M5 ölçeklenebilirlik:** N ∈ {100, 500, 1000, 2500, 5000, 10000, 25000, 50000} × {cpu_par, gpu} × {grid, all_pairs}, ≥3 GPU
- **M7 Monte Carlo:** 30 seed × 4 senaryo × {cpu, gpu} → görev kalitesi metrikleri
- **M8 ablation:** P4 varyantları + substep sayısı + hücre boyutu + float3/float4
- **M9 enerji:** NVML ile güç örneklemesi → adım başına Joule
- **M10 senaryolar:** ölçülebilir başarı metrikli dört senaryo (arama-kurtarma taraması, kentsel teslimat, tarımsal tarama, çoklu grup)
- **M4.1/M4.2 doğrulama:** tek drone basamak yanıtının analitik çözümle RMSE karşılaştırması; ground effect'in Cheeseman–Bennett literatür verisiyle karşılaştırması
- `scripts/make_figures.py`: ham CSV → 8–12 vektörel figür (M16, M17)

**Çıkış kriterleri:**
- [ ] `docs/evidence/p5/` altında tüm ham CSV'ler, koşu logları ve donanım künyeleri
- [ ] `python scripts/make_figures.py` tek komutla tüm figürleri PDF olarak üretiyor
- [ ] Her figürün altında hangi CSV'den üretildiği yazılı
- [ ] `gpu_crossover_n` yeniden ölçülmüş ve koda yansımış

**Risk:** Orta. Üç GPU'ya erişim takvimsel risktir — erişim **Hafta 5'te** ayarlanmaya başlanmalıdır, Hafta 10'da değil.

---

## P6 — Yayın paketi

**Kapsam İÇİ:** `Dockerfile` + `docs/reproduce.md` (M15) · Zenodo yüklemesi ve kod/veri için ayrı DOI'ler (M13) · `docs/architecture.md` + mimari ve veri akışı diyagramı (O9, makalenin Şekil 1'i) · `README.md`'ye Data Availability ve atıf bölümleri · `v1.1.0` tag

**Çıkış kriterleri:**
- [ ] Temiz bir makinede `docker build` + `docker run` ile P5'in bir koşusu yeniden üretiliyor
- [ ] Kod DOI ve veri DOI alınmış, `CITATION.cff` güncellenmiş
- [ ] `docs/architecture.md` diyagramı vektörel

**Risk:** Düşük.

---

## P7 — Makale yazımı

**Kapsam İÇİ:** M2 literatür taraması (50–70 referans) · M3 karşılaştırma tablosu · MDPI şablonu · M18 Limitations (yukarıdaki "Kapsam dışı" listesi birebir) · M19 biçimsel beyanlar · M20 EASA/U-space paragrafı · İngilizce dil düzeltmesi

**Çıkış kriterleri:**
- [ ] Tam taslak, tüm figürler yerleşik
- [ ] Her sayısal iddia bir `docs/evidence/p5/` dosyasına izlenebilir
- [ ] Limitations bölümü kapsam-dışı listesinin tamamını içeriyor
- [ ] Data Availability Statement DOI'leri veriyor

**Risk:** Orta. Literatür taraması 50–70 referansla bir haftada bitmez — **Hafta 2'de paralel olarak başlatılmalıdır**, Hafta 12'de değil.

---

## Risk kaydı

| # | Risk | Olasılık | Etki | Azaltma |
|---|---|---|---|---|
| R1 | P3 (CUDA paritesi) 15 günde bitmez | **Yüksek** | Kritik | Hafta 8 Cuma karar noktası; (a′) fallback konumlandırması hazır |
| R2 | P1'de üretim tick'ine hizalama crossover'ı değiştirir, README/iddialar bozulur | Yüksek | Düşük | Beklenen sonuç; P1 çıkış kriterinde crossover'ın yeniden ölçülmesi zorunlu |
| R3 | Üç farklı GPU'ya erişim sağlanamaz | Orta | Orta | Hafta 5'te erişim ayarlanmaya başlanır; bulut GPU (kiralık) yedek plan |
| R4 | Literatür taraması son haftaya sıkışır | **Yüksek** | Yüksek | Hafta 2'de paralel başlatılır, haftada 10 referans hedefi |
| R5 | Metrik kaydı sıcak yolda tahsis yapar, global kısıt kırılır | Orta | Orta | P2 Task 1 allocation probe testi ile açılır (TDD) |
| R6 | `collision_radius` değişimi golden trace'i kırar | Orta | Orta | P0'da önce ölçülür; kırıyorsa değer değiştirilmez, yalnızca belgelenir |
| R7 | 12 hafta yetmez | Orta | Yüksek | P4 ve P6 sıkıştırılabilir; P3 fallback'i devreye alınır |

---

## Faz sırası ve paralellik

```
Hafta:  1    2    3    4    5    6    7    8    9   10   11   12
P0     ####
P1          #####
P2               ##########
P3                         ###################
P4                                            #####
P5                                                 #####
P6                                                      ####
P7          ····································       #####
                (literatür taraması paralel yürür)
GPU erişimi          ·············(ayarlama)···
```

---

## Sonraki adım

P0 detaylı planı hazır: `docs/superpowers/plans/2026-08-21-phase0-publication-hygiene.md`

Sonraki fazların detaylı planları, bir önceki faz bitince yazılır — çünkü her fazın task ayrıntısı bir öncekinin çıktısına bağlıdır (özellikle P3, P2'nin metrik arayüzüne).
