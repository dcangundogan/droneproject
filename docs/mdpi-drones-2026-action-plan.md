# MDPI Drones 2026 (Barselona) — Eksik Analizi ve Değişiklik Planı

**Durum:** taslak · **Tarih:** 2026-08-20 · **Kapsam:** `droneproject` @ `e9f6141` + uçuşta olan R11
**Amaç:** projeyi (a) mühendislik borcundan arındırmak, (b) MDPI *Drones* 2026 (Barselona) gönderimine hazır hale getirmek.

> Bu doküman **hakem gözüyle** yazılmış bir eksik listesidir. Tespitler dosya/satır dayanaklıdır.
> Analiz sırasında hiçbir kaynak dosya değiştirilmemiştir.

---

## 0. Yönetici özeti

Bugünkü haliyle gönderilirse beklenen sonuç: **Reject** ya da en iyi ihtimalle **Major Revision**.

Sebep kod kalitesi değil — kod kalitesi akademik repoların üst dilimindedir. Sebep şudur:

- Tanımlı bir **bilimsel katkı iddiası** yok.
- **Doğrulama (validation)** yok — mevcut "parity" testleri kendi emekli Python oracle'ına karşıdır; bu port doğruluğudur, doğrulama değildir.
- **Karşılaştırma (baseline)** yok — ne başka bir simülatörle, ne başka bir sürü algoritmasıyla.
- **Literatür** yok — repoda tek bir atıf, DOI veya referans bulunmuyor (grep ile doğrulandı).
- **Lisans yok** — Data Availability Statement kurulamaz; bu tek başına editöryel red sebebidir.

### Öne çıkarılması gereken gerçek güçlü yanlar

Bunlar mevcut, ölçülmüş ve literatürde nadirdir — makalenin merkezine konmalıdır:

- Bit-exact golden-trace belirlenimciliği (NumPy PCG64 `default_rng(42)` C++'ta byte-for-byte yeniden üretiliyor)
- Sıfır-tahsis sıcak yollar + bunu doğrulayan allocation probe testleri
- Aşama-bazlı p99 profiling + CSV kanıt üretimi
- CUDA–OpenGL zero-copy instance/selection paketleme
- Ölçülmüş crossover'a (N=1250) dayalı otomatik backend seçimi
- Faz-kapılı (`r0`–`r11`) kabul betiği + kanıt dosyası disiplini

### Mevcut durum

| Faz | Durum |
|---|---|
| Sim portu 0–7 | ✅ tamamlandı |
| Renderer R0–R9 | ✅ tamamlandı |
| R10 (telemetri / olay / komut kaydı) | ✅ commit edildi (`8602ded`, kanıt `e9f6141`) |
| R11 (sanat geçişi / kalite preset'leri) | 🟡 **uçuşta** — `docs/evidence/r11-*` ve `scripts/r11_acceptance.ps1` untracked, 19 dosya modified |

Ölçüler: `src/` ~18.9k satır, 45 test dosyası, 16 kabul betiği, 25 kanıt dosyası.

---

## 1. Öncelik sırası (yapılacak iş sırası)

| Sıra | Ne | Neden şimdi | Efor |
|---|---|---|---|
| **1** | Kesişim #4, #6 — lisans/DOI/tag + `collision_radius` | Sıfıra yakın efor, editöryel red engelini kaldırır | Çok düşük |
| **2** | Kesişim #2, #3 — metrik export + toplu koşucu + benchmark düzeltmesi | Bunlar olmadan **tek bir tablo bile üretilemez** | Orta |
| **3** | **Karar anı:** kesişim #1 (CUDA paritesi) *veya* M11 (operatör çalışması) | Makalenin yönünü belirler | Yüksek |
| **4** | Kesişim #5, #7, #8 | Uzun vade; sonraki makale de olabilir | Yüksek |

**Karar kuralı:** Kesişim #1 ve #7 yapılmadan (a) yolunu, M11 yapılmadan (b) yolunu denemeyin. Yarım iddia, iddiasızlıktan daha kötü puan alır.

---

## 2. LİSTE 1 — Mühendislik eksikleri

### 2.1 Öldürücü seviye (makale yazılmadan önce çözülmeli)

#### K1 — İki farklı simülasyon var, makale bunu gizleyemez

**Dosya:** `src/render/live/source.cpp:19-27`, `:71-74`, `:138`, `:211`, `:250`

CUDA seçilince `simulation_` hiç yaratılmaz; doğrudan `ISwarmBackend` sürülür. `current()` CUDA modunda **tamamen null `FrameView`** döndürür.

| Özellik | CPU canlı | CUDA canlı |
|---|---|---|
| Engel kaçınma (SDF) | ✅ | ❌ |
| Formasyonlar / geçişler | ✅ | ❌ |
| Çarpışma tespiti / enkaz | ✅ | ❌ |
| GCS komutları | ✅ | ❌ (`commands_available()` bloğu) |
| Görev / waypoint | ✅ | ❌ |

**Sonuç:** "10.000 drone" rakamı ile "operatör-döngüde GCS" rakamı **asla aynı koşudan gelmiyor**.

**Çözüm seçenekleri:**

- **(A)** `ISwarmBackend`'e hedef-yazma yüzeyi (`set_targets`) + cihaz-tarafı engel SDF ve crash tespiti eklemek → iddia korunur.
- **(B)** Makalede açıkça "GPU yolu açık-döngü kinematik ölçek testidir" demek → dürüst, ama ölçek iddiası değersizleşir.

**Beklenen hakem yorumu:** *"The CUDA path bypasses obstacle avoidance, formation control and collision detection entirely, so the reported 10k-agent figure does not correspond to the controlled scenario evaluated elsewhere in the paper."*

---

#### K2 — Bu bir quadrotor modeli değil, süslenmiş nokta kütle

**Dosya:** `src/sim/physics.cpp`

- Dört motor **birebir aynı değeri** alıyor (`motor_0..3 = motor`) → motor mixing yok
- Tork yok, atalet tensörü yok, rijit cisim dinamiği yok
- Roll/pitch komut vektöründen `atan2` ile üretilip `0.9*eski + 0.1*hedef` birinci derece filtresinden geçiyor → dinamik değil, kozmetik
- Aerodinamik sürükleme yok, rotor gecikmesi yok, doygunluk dinamiği yok

**Beklenen hakem yorumu:** *"Authors claim a drone swarm simulator but present a second-order point-mass with a cosmetic attitude filter. Motor commands are identical across all four rotors, which makes the actuator model non-physical."*

---

#### K3 — `yaw` hiçbir yerde hesaplanmıyor

**Dosya:** `src/core/state.hpp:63`

Alan tanımlı; `src/sim`, `src/cpu`, `src/cuda`, `src/control` içinde **tek bir atama yok** → sürekli 0.
HUD ve taktik harita "heading" gösteriyor. Hakem gözünde bu **uydurma veri** kategorisine girer.

**Çözüm:** ya yaw kontrolü eklenecek, ya UI'da açıkça "mevcut değil" olarak işaretlenecek.

---

#### K4 — `health` hep 100

**Dosya:** `src/core/state.hpp:72`, okunduğu yer `src/render/live/source.cpp:93`

Hiç yazılmıyor ama telemetride ve GCS panelinde raporlanıyor. K3 ile aynı kategori.

**Çözüm:** bir hasar modeli eklemek, ya da alanı ve UI göstergesini kaldırmak.

---

#### K5 — Sensör ve kestirim katmanı hiç port edilmemiş

**Dosya:** `src/core/config.hpp:37-40`

```cpp
bool  enable_sensors   = true;
float gps_noise_std    = 0.0F;
float gps_update_rate  = 10.0F;
float imu_noise_std    = 0.0F;
```

Bu dört alan **kod tabanının hiçbir yerinde okunmuyor** (grep ile doğrulandı). Python oracle'daki IMU/GPS/baro/mag + tamamlayıcı filtre + Kalman tamamen kaybolmuş.

**Sonuç:** kontrolör **kusursuz, gürültüsüz, gecikmesiz durum geri beslemesi** ile çalışıyor. Sürü kontrolü literatüründe kabul edilebilir bir varsayım değildir; **tüm sonuçlar iyimser taraflıdır**.

---

#### K6 — ROS 2 / PX4 / MAVLink / Gazebo entegrasyonu sıfır

Tüm repoda (bağımlılıklar hariç) tek bir MAVLink, uORB, DDS, PX4, ArduPilot veya ROS izi yok. Protokol tamamen özel: JSONL/WebSocket `protocol-v1`, port 8767.

*Drones* hakem havuzu ağırlıklı olarak PX4/ArduPilot/ROS ekosisteminden gelir. **İlk soracakları soru budur.** En az bir MAVLink köprüsü ya da ROS 2 node sarmalayıcısı olmadan uçuş yığınına dair hiçbir iddia kurulamaz.

---

#### K7 — Haberleşme modeli yok

Tek süreç, merkezî kontrolör, paylaşımlı bellek. Gecikme yok, paket kaybı yok, bant genişliği kısıtı yok, menzil yok, topoloji yok.

Sürü literatürünün yarısı **dağıtık karar ve kısıtlı iletişim** üzerinedir. Mevcut sistem teknik olarak bir *merkezî çok-ajanlı kontrolördür*, bir sürü değil. "Swarm" kelimesini kullanan bir makalede bu tek başına red gerekçesi olabilir.

---

#### K8 — Sürü algoritması tek ve sezgisel: APF

**Dosya:** `src/sim/controller.cpp`, tanjant terimi `:194-234`

Kod iyi yazılmış (kinematik frenleme, kapanma-hızı ağırlıklı itme, SDF lookahead 0.4 s, tanjant kaçış, penetrasyon tahliyesi) ama:

- Lokal minimum için **formal garanti yok**; tanjant terimi tamamen sezgisel
- Takılma (deadlock) oranı hiç ölçülmüyor
- Karşılaştırma yok: ORCA/RVO2, Boids/Reynolds, MPC, CBF-QP, Voronoi bölümleme, konsensüs/flocking (Olfati-Saber) — hiçbiri yok

APF, Khatib 1986'dan beri bilinen bir yöntemdir; **tek başına 2026'da yenilik sayılmaz.** En az bir güçlü baseline eklenmezse "algoritmik katkı" iddiası kurulamaz.

---

### 2.2 Yüksek öncelik

#### Y1 — `collision_radius` çelişkisi hâlâ açık

**Dosya:** `docs/cpp-port-notes.md` (Faz 0, madde 2)

0.3 m konfigürasyon ile 1.0 m çarpışma küresi anlatan testler arasındaki çelişki **bilerek çözülmemiş** olarak duruyor. Tüm çarpışma istatistikleri bu sayıya bağlıdır; makaleye giderken açık borç bırakılamaz.

#### Y2 — Batarya modeli fiziksel değil

**Dosya:** `src/sim/physics.cpp:131` — sabit lineer tüketim; thrust, hız ve kütleden bağımsız.
Enerji, menzil, dayanıklılık ve enerji-farkında görev planlama analizlerinin tamamı kapalı. *Drones* dergisinde enerji verimliliği en sık istenen ek analizdir.

#### Y3 — Rüzgâr / türbülans / downwash yok

**Dosya:** `src/sim/physics.cpp:94-100` — ground effect var (Cheeseman–Bennett formu `1/(1-(R/4h)²)`, 1.5'e clamp, 2 m üstü 1.0'a zorlanıyor) **ama kaynak gösterilmemiş**. Bu bir literatür formülüdür; atıfsız kullanımı makalede sorun olur.

Rotor-rotor downwash yoksa yoğun formasyonlarda en baskın aerodinamik etki ihmal ediliyor demektir.

#### Y4 — Failsafe / geofence / no-fly zone yok

Düşük batarya RTL yok, bağlantı kaybı davranışı yok, geofence yok. `return-home` yalnızca manuel komut. AB/EASA bağlamında Barselona'da sunulacak bir sistem için ciddi boşluk.

#### Y5 — Benchmark metodolojisi savunulamaz

**Dosya:** `bench/backend_benchmark.cpp`

| Sorun | Detay |
|---|---|
| Derleme bağımlılığı | `<cuda_runtime_api.h>` **koşulsuz** include → CPU-only makinede hiç derlenmiyor; hakem sayıları yeniden üretemez |
| Yanlış birim | Ölçülen `step()` = `compute_control(0.02) + integrate(0.02)`, **tek entegrasyon**. Üretimde kontrol başına **5 × 0.004 s** substep var (`src/sim/simulation.cpp:159-162`, `src/render/live/source.cpp:12-13`) → raporlanan ms/tick gerçek maliyetin altında |
| İstatistik | 10 warmup + 100 örnek, yalnızca medyan ve p99. Ortalama yok, std yok, güven aralığı yok, tekrar yok |
| Kapsam | Tek makine, tek GPU, tek seed (42) |

Dört maddenin her biri tek başına *"results are not reproducible"* yorumu getirir.

#### Y6 — Gerçek-zaman faktörü (RTF) hiç hesaplanmıyor

"N drone'a kadar gerçek zamanlı" demenin tek meşru metriği budur; kodda yok.

#### Y7 — Görev kalitesi metrikleri deneye dönüştürülmemiş

**Dosya:** `src/control/operations_monitor.hpp`

`OperationsMonitor` zaten minimum ayrılma, formasyon hatası, ayrılma uyarı çiftleri, merkez/yarıçap, ortalama irtifa/hız hesaplıyor — **ama CSV/JSONL export'u yok.** Profiler CSV yazıyor, operasyonel metrikler yazmıyor.

> **Makalenin Sonuçlar bölümünün tüm ham verisi burada duruyor ve dışarı çıkmıyor.**

#### Y8 — Toplu deney koşucusu yok

Her `scripts/rN_acceptance.ps1` tek koşuluk kabul testi. Çoklu seed × çoklu N × çoklu senaryo koşup metrik toplayan headless bir sürücü yok. **Monte Carlo istatistiği üretmek şu an fiziksel olarak mümkün değil.**

---

### 2.3 Orta öncelik

| ID | Eksik | Detay |
|---|---|---|
| **O1** | CI zayıf | `.github/workflows/native.yml` yalnızca `windows-msvc`, `linux-gcc`, `sanitizers`. CUDA yok, renderer yok, hiçbir `rN` betiği CI'da koşmuyor → **projenin ana katkısı olan GPU yolu hiç otomatik doğrulanmıyor** |
| **O2** | Statik analiz / kapsam / format yok | clang-tidy, clang-format, cppcheck, gcov/llvm-cov yapılandırılmamış. `-Werror` yok |
| **O3** | Spatial grid patolojisi belgelenmemiş | `src/sim/spatial_grid.cpp` hash tabanlı, hücre boyutu sabit, yoğun komşulukta bilerek all-pairs'e düşüyor → yoğunlukla O(N²). Eşik ölçülmemiş, adaptif/hiyerarşik alternatif denenmemiş |
| **O4** | Ölçek tavanı bilinmiyor | 10k doğrulanmış; 50k/100k denenmemiş, çoklu GPU yok, cihaz belleği ölçeklenmesi raporlanmamış. `float3` vs `float4` sorusu port notlarında "henüz ölçülmedi" olarak duruyor |
| **O5** | Renderer GL yolları test dışı | "GL-free seam" mantığı test ediyor; shader/FBO/PSO yolları için görüntü regresyon testi (SSIM/perceptual diff) yok. `docs/evidence/*.png` var, otomatik karşılaştırma yok |
| **O6** | Fuzzing yok | Protokol decoder için üç sertleştirme commit'i var ama libFuzzer/AFL harness'ı yok |
| **O7** | Lisans ve provenans boşluğu | `LICENSE`, `CITATION.cff`, `CONTRIBUTING` yok; **tek bir git tag'i yok** (CMake'te 1.0.0 yazılı, etiketlenmemiş). `quadcopter.glb`, `sky.hdr`, `grass.jpg`, ağaç/ev modelleri — kaynak ve lisans hiçbir yerde belirtilmemiş |
| **O8** | `scripts/__pycache__/` repoda | Küçük ama hakem görür |
| **O9** | Mimari genel bakış yok | `docs/` kronolojik faz notlarından oluşuyor; sentez, veri akışı diyagramı, modül haritası yok → **makalenin Şekil 1'i burada olmalıydı** |

---

### 2.4 Düşük öncelik / cila

- R11 sanat geçişi tamamlanmalı ve commit edilmeli (şu an uçuşta)
- Erişilebilirlik: renk körü dostu palet, kısayol özelleştirme, i18n
- GCS komut katmanında undo yok (editörde 50 adımlık undo var)
- Replay'de battery/health yok (protocol-v1 sınırı, UI'da "unavailable" olarak doğru işaretli) → protokol v2 düşünülmeli

---

## 3. LİSTE 2 — MDPI Drones 2026 gereksinimleri

> **Not:** Etkinliğin tam çağrı metni, sayfa limiti, şablon ve son tarih **resmî CfP'den doğrulanmalıdır**. Aşağıdakiler hem *Drones* dergisi hem konferans bildirisi için geçerli genel bilimsel gerekliliklerdir.

### 3.1 Bilimsel çerçeve

#### M1 — Bir katkı cümlesi yazın ve ona sadık kalın

Üç savunulabilir konumlandırma, dürüstlük/uygulanabilirlik sırasına göre:

| Yol | İddia | Ön koşul | Değerlendirme |
|---|---|---|---|
| **(a) Sistem/altyapı** | "Bit-exact yeniden üretilebilir, operatör-döngüde, GPU-hızlandırılmış 10⁴ ölçekli sürü simülasyon ve kontrol platformu" | **K1 + K8** çözülmeli | En dürüst, mevcut kodla en uyumlu; ama K1 olmadan kurulamaz |
| **(b) HMI / insan faktörleri** | "Büyük ölçekli sürüler için GCS tasarımı ve operatör değerlendirmesi" | **M11** (kullanıcı çalışması + etik onay) | **Özgünlüğü en yüksek**; R8–R10 olgunluğunun hak ettiği yol; Barselona sunumunda en çarpıcı |
| **(c) Yeniden üretilebilirlik / metodoloji** | Golden-trace determinizmi + sıfır-tahsis + faz-kapılı kabul çerçevesi | Kesişim #3, #11 | Dar ama literatürde gerçekten boş alan |

**İkisini karıştırmayın.** "Hem hızlı hem güzel hem kullanışlı" bir makale, hakem gözünde katkısız bir makaledir.

---

#### M2 — Literatür taraması (sıfırdan kurulacak)

Repoda tek atıf yok. Hedef: **50–70 referans, ~%60'ı son 5 yıl.** Zorunlu eksenler:

- **Simülatörler:** Gazebo/Ignition, PX4 SITL, AirSim/Colosseum, Flightmare, RotorS, CoppeliaSim, Crazyswarm2, OmniDrones, Aerial Gym (Isaac Sim), ArduPilot SITL
- **Sürü kontrolü:** Khatib (APF, 1986), Olfati-Saber (flocking/konsensüs), Reynolds (boids), van den Berg (ORCA/RVO), Ames (CBF), dağıtık MPC
- **GPU hızlandırma:** çok-ajanlı GPU simülasyonu, uzamsal hash (Green/NVIDIA), CUB/Thrust tabanlı komşuluk arama
- **Quadrotor dinamiği/aerodinamiği:** Mahony–Hamel, Mellinger–Kumar, **Cheeseman–Bennett** (kodunuzdaki ground effect formülü — Y3), downwash çalışmaları
- **GCS/HMI:** çoklu-İHA denetimli otonomi, operatör iş yükü, span-of-control

---

#### M3 — Karşılaştırma tablosu (Bölüm 2 sonu)

Eksenler: maksimum ajan sayısı · ölçülmüş RTF · fizik sadakati · GPU kullanımı · kapalı-döngü kontrol · engel kaçınma · operatör arayüzü · bit-exact belirlenimcilik · lisans.

**Sizin sütununuzun her hücresi dolu olmalı — bugün en az dördü boş.**

---

#### M4 — Doğrulama (validation) — şu an hiç yok

Kritik ayrım: mevcut parity testleri kendi emekli Python oracle'ınıza karşıdır (`86527bb8e6ab3185ac7fe30a4d0958eef569f313`). Bu **port doğruluğudur**, doğrulama değildir. Hakem bu farkı bilir.

Gereken:

1. Tek drone basamak yanıtının PX4 SITL veya analitik çözümle karşılaştırılması (RMSE ile)
2. Ground effect modelinin yayınlanmış deneysel veriyle karşılaştırılması
3. Mümkünse 2–5 gerçek platformla (Crazyflie 2.x + Crazyswarm2 en ucuz yol) küçük ölçekli sim-to-real karşılaştırması

> **Tek bir gerçek uçuş verisi grafiği, makalenin kabul olasılığını kabaca ikiye katlar.**

---

### 3.2 Deney tasarımı

| ID | Gereksinim | Detay |
|---|---|---|
| **M5** | Ölçeklenebilirlik çalışması | N ∈ {10², 10³, 10⁴, 5×10⁴, 10⁵} × {CPU-seri, CPU-OpenMP, GPU} × {uniform grid, all-pairs}, **≥3 farklı GPU**. Crossover N=1250 tek makinede ölçüldü; donanım bağımlılığı gösterilmeli |
| **M6** | İstatistiksel titizlik | ≥10 bağımsız tekrar, ortalama ± %95 GA, kutu grafikleri, tüm donanım/sürücü/derleyici sürümleri |
| **M7** | Monte Carlo görev deneyleri | **≥30 seed** (şu an her şey seed=42, tek koşu) |
| **M8** | Ablation çalışmaları | grid vs all-pairs · float3 vs float4 · substep sayısı (5→1/3/10) · hücre boyutu · LOD eşikleri · MSAA (R7 verisi kısmen var) · APF terimlerinin tek tek kapatılması (lookahead, tanjant, kapanma-hızı ağırlığı) |
| **M9** | Bellek ve enerji | Drone başına bayt, GPU tepe bellek, NVML ile güç → adım başına Joule, ajan başına Joule |
| **M10** | Anlamlı senaryolar | Mevcut `demo/patrol/survey/orbit/showcase/arrow_dance` gösterim amaçlı ve ölçülemez. Gereken: arama-kurtarma alan taraması (kapsama %/süre), kentsel teslimat (teslim/saat), tarımsal tarama (kapsama/enerji), çoklu grup eşzamanlı görev (girişim oranı). **Her senaryonun tanımlı bir başarı metriği olmalı** |
| **M11** | *(Yol (b) seçilirse)* Operatör çalışması | 12–20 katılımcı, NASA-TLX iş yükü, SUS kullanılabilirlik, görev tamamlama süresi, hata oranı, opsiyonel göz izleme. **Etik kurul onayı şart**, MDPI beyan ister |

#### M7 için raporlanacak metrikler

Hepsi `OperationsMonitor`'da zaten hesaplanıyor — yalnızca export gerekiyor (bkz. Y7):

- Çarpışma sayısı / oranı; minimum ayrılma dağılımı (histogram)
- Formasyon hatası RMS ve yerleşme süresi
- Görev tamamlama süresi ve başarı oranı
- Yol uzunluğu / optimal orana
- Engel yoğunluğuna göre lokal minimum takılma oranı
- (Enerji modeli eklenirse — Y2) batarya kaynaklı görev başarısızlığı

---

### 3.3 Yayın paketi

| ID | Gereksinim | Not |
|---|---|---|
| **M12** | **`LICENSE`** (MIT / Apache-2.0 / BSD-3) | MDPI açık erişim; lisanssız kodla Data Availability Statement kabul edilmez → **doğrudan editöryel red sebebi** |
| **M13** | **Zenodo DOI + `v1.0.0` git tag** | Kod ve **ham CSV verisi** için ayrı DOI'ler ile atıf |
| **M14** | **`CITATION.cff`** | — |
| **M15** | Ortam spesifikasyonu | Dockerfile veya Apptainer + tek dosyada CUDA 12.9 / sürücü / MSVC-GCC / GPU modeli (şu an faz notlarına dağılmış) |
| **M16** | Tek komutla figür üretimi | Ham CSV → figür betiği. `benchmark/plot_results.py` tek grafik üretiyor; **8–12 figür lazım**: mimari diyagram, veri akışı, ölçeklenebilirlik eğrileri, ablation, görev metrik dağılımları, GCS ekran görüntüleri, doğrulama karşılaştırması |
| **M17** | Yayın kalitesinde figürler | Vektörel (PDF/SVG), 300+ dpi, renk körü dostu palet, tutarlı tipografi. `docs/evidence/*.png` ham ekran görüntüsü — makale kalitesinde değil |
| **M18** | Dürüst "Limitations" bölümü | **K2–K7'yi siz yazın.** Hakem kendisi bulursa red; siz yazarsanız olgunluk göstergesi olur |
| **M19** | MDPI biçimsel gereklilikleri | LaTeX/Word şablonu, yapılandırılmış özet, ORCID, CRediT yazar katkı beyanı, fonlama, çıkar çatışması, Data Availability Statement, Informed Consent (M11 yapılırsa), İngilizce dil düzeltmesi |
| **M20** | EASA / U-space paragrafı | Barselona = AB bağlamı. Büyük ölçekli sürü operasyonlarının regülatif çerçevesi; aynı zamanda Y4 (failsafe/geofence) için doğal motivasyon |

**Önerilen anahtar kelimeler:** UAV swarm · GPU acceleration · artificial potential field · ground control station · real-time simulation · reproducibility · human-swarm interaction

---

## 4. KESİŞİM NOKTALARI — önce ve yalnızca bunlar

Hem mühendislik borcunu kapatır hem makaleyi mümkün kılar. Getiri sırasına göre:

| # | Kesişim | İlgili ID'ler | Mühendislik getirisi | Yayın getirisi | Efor |
|---|---|---|---|---|---|
| **1** | CUDA yolunda özellik paritesi | K1 | GCS'in 10k'da gerçekten kullanılabilir olması | Tek ana iddianın dayanağı; bu olmadan makale kurulamaz | Yüksek |
| **2** | Metrik export + headless toplu deney koşucusu | Y7, Y8 | R10'un doğal tamamlayıcısı, regresyon takibi | Bölüm 4'ün **tüm verisi**; M7/M8/M10'un ön koşulu | Orta — **en yüksek getiri/efor** |
| **3** | Benchmark metodolojisinin düzeltilmesi | Y5, Y6 | Doğru performans tablosu, CPU-only derleme | Ölçüm metodolojisi bölümü; "reproducible" iddiası | Düşük |
| **4** | LİSANS + CITATION + tag + Zenodo DOI + asset provenansı | O7, M12–M14 | Repo hijyeni, katkı alabilirlik | **Editöryel red engelini kaldırır** | Çok düşük — bugün yapılabilir |
| **5** | Sensör gürültüsü + kestirim, yaw, health, enerji modeli | K3, K4, K5, Y2 | Sahte/ölü alanların temizlenmesi | Fizik sadakati; hakemin ilk itirazı; M9'un ön koşulu | Yüksek |
| **6** | `collision_radius` çelişkisinin kapatılması | Y1 | Faz 0'dan beri açık borç | Tüm çarpışma istatistikleri buna bağlı | Çok düşük |
| **7** | En az bir güçlü baseline: ORCA veya CBF-QP | K8 | Mimarinin çok-algoritmalı hale gelmesi | "Algoritmik katkı" iddiasının **tek yolu**; M3'ün kilit sütunu | Yüksek |
| **8** | MAVLink veya ROS 2 köprüsü | K6 | Gerçek uçuş yığınına açılım | Hakemin ilk sorusu; M4'ün kapısı | Orta-yüksek |
| **9** | Haberleşme gecikme/kayıp enjeksiyon katmanı | K7 | Dayanıklılık testi imkânı | "Swarm" kelimesini meşrulaştırır | Orta |
| **10** | Failsafe / geofence / no-fly zone | Y4 | Operatör konsolunun gerçek eksiği | M20 EASA paragrafının teknik dayanağı | Orta |
| **11** | CI'a CUDA + Linux renderer + statik analiz | O1, O2 | Regresyon koruması | "Yeniden üretilebilir" iddiasının **kanıtı** | Düşük |
| **12** | Mimari genel bakış dokümanı + diyagram | O9 | Yeni katkıcı için giriş | Makalenin Şekil 1'i | Düşük |
| **13** | Belirlenimcilik + golden-trace çerçevesinin öne çıkarılması | — | Zaten mevcut ve güçlü | Literatürde **nadir**; en kolay savunulabilir özgün katkı | Sıfır — sadece yazmak |

---

## 5. Takip listesi

### Hemen (bu hafta) — kesişim #4, #6

- [ ] `LICENSE` ekle (MIT / Apache-2.0 / BSD-3 seç)
- [ ] `CITATION.cff` ekle
- [ ] `v1.0.0` git tag oluştur
- [ ] Asset provenans/lisans tablosu (`docs/asset-licenses.md`)
- [ ] `scripts/__pycache__/` temizle
- [ ] `collision_radius` 0.3 m ↔ 1.0 m çelişkisini karara bağla ve `docs/cpp-port-notes.md`'de kapat
- [ ] R11'i bitir, kabul betiği + kanıt ile commit et

### Kısa vade (2–4 hafta) — kesişim #2, #3, #11

- [ ] `OperationsMonitor` metrikleri için CSV/JSONL export
- [ ] Headless toplu deney koşucusu (seed × N × senaryo)
- [ ] Benchmark'ı CPU-only derlenebilir yap (`#ifdef DRONE_HAS_CUDA`)
- [ ] Benchmark'ı üretim tick'ine hizala (5 × 0.004 s substep)
- [ ] Ortalama + std + %95 GA ekle, ≥10 tekrar
- [ ] RTF metriği ekle
- [ ] CI'a CUDA + Linux renderer + clang-tidy ekle

### Karar anı — makale yönü

- [ ] M1'de (a) / (b) / (c) yollarından birini seç ve yaz
- [ ] Seçime göre: kesişim #1 (CUDA paritesi) **veya** M11 (operatör çalışması + etik onay)

### Uzun vade

- [ ] Sensör + kestirim katmanı (K5), yaw (K3), health (K4), enerji modeli (Y2)
- [ ] ORCA veya CBF-QP baseline (K8)
- [ ] MAVLink / ROS 2 köprüsü (K6)
- [ ] Haberleşme gecikme/kayıp katmanı (K7)
- [ ] Failsafe / geofence (Y4)
- [ ] Mimari diyagram (O9)

---

## 6. Ekler

### 6.1 Doğrulama yöntemi

Bu dokümandaki tespitler şu yöntemlerle doğrulanmıştır:

- ROS / PX4 / MAVLink / Gazebo / AirSim / Crazyflie / DDS / uORB için repo geneli grep → `src/` ve `docs/` içinde **sıfır eşleşme** (yalnızca build bağımlılıklarında ve `.superpowers/` scaffolding'inde geçiyor)
- `doi.org|arxiv|bibtex|@article|et al.` için `docs/` + `README.md` grep → **sıfır gerçek atıf**
- `yaw[` ve `health[` atamaları için `src/sim`, `src/cpu`, `src/cuda`, `src/control` grep → **sıfır atama**
- `gps_noise_std`, `imu_noise_std`, `gps_update_rate`, `enable_sensors` için repo geneli grep → yalnızca `config.hpp` tanımı, **sıfır okuma**
- `LICENSE`, `CITATION.cff`, `CONTRIBUTING`, `git tag` → **hiçbiri yok**

### 6.2 Terim notu

**Parity ≠ Validation.**

- *Parity* = C++ portunun Python oracle ile bit/sayısal uyumu.
- *Validation* = modelin gerçek dünya verisi veya kabul görmüş bir referans ile uyumu.

Makalede bu ikisi **asla** birbirinin yerine kullanılmamalıdır.
