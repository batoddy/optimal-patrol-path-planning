# plan_patrol — Optimal Devriye Rotalaması

**BLM6191 Robotlar — Ödev 4**  
Yıldız Teknik Üniversitesi, Bilgisayar Mühendisliği

Bu ROS 2 paketi, önceden çıkarılmış bir 2B doluluk ızgarası (*Occupancy Grid*) haritası üzerinde TurtleBot3 Burger için en kısa sürede ve en yüksek alan örtmesiyle gezilebilecek devriye rotasını otomatik olarak hesaplar, rotayı Nav2 `NavigateToPose` aksiyon istemcisiyle yürütür ve devriye boyunca lidarın gördüğü gezilebilir alan oranını zaman ve mesafeye bağlı olarak ölçüp grafikleştirir.

---

## 1. Teorik Altyapı

Bir ortamın tamamını (veya belirli bir hedef oranını) en kısa yoldan gözlemleme problemi literatürde **Sanat Galerisi Problemi (Art Gallery Problem)** ve **Bekçi Rotası Problemi (Watchman Route Problem)** olarak bilinir. Sürekli uzayda NP-zor olan bu problem, harita üzerinde ayrıklaştırılarak dört ardışık aşamada çözülmüştür:

### 1.1. Gezilebilir Alanın Belirlenmesi (Flood Fill / BFS)
Harita dosyasındaki (`map.pgm`, `map.yaml`) boş hücrelerin tamamı robot için ulaşılabilir olmayabilir (kapalı oda dışları, gürültülü boşluklar vb.). Robotun başlangıç konumu olan harita orijininden `(0, 0)` başlayarak 4-komşuluklu **genişlik öncelikli arama (BFS / Flood Fill)** çalıştırılır ve yalnızca robotun fiziksel olarak ulaşabildiği serbest hücreler (`free_area`) belirlenir. Kapsama oranının paydasını bu alan oluşturur.

### 1.2. Aday Gözlem Noktaları ve Güvenlik Filtresi
Gezilebilir alan, başlangıç hücresine hizalı ve `point_spacing` (varsayılan `0.5 m`) aralıklı düzenli bir ızgarayla örneklenir. Ardından robotun duvarlara ve engellere sürtmemesi için çevresindeki `wall_margin` (varsayılan `0.2 m`) yarıçaplı dairenin tamamı boş olmayan noktalar elenir.

### 1.3. Görünürlük Modeli ve Açgözlü Küme Örtme (Greedy Set Cover)
Her güvenli aday nokta için lidarın `lidar_range` (varsayılan `3.5 m`) menzili boyunca 360° ışın taraması (*raycasting*) yapılarak o noktadan görülebilen gezilebilir hücreler bir kez önceden hesaplanır.

- Başlangıçta robotun `(0, 0)` konumundan gördüğü hücreler "görüldü" olarak işaretlenir.
- Her adımda **henüz görülmemiş en fazla hücreyi gören** güvenli aday nokta seçilir ve onun gördüğü hücreler kapsanan alana eklenir.
- Bu işlem, toplam görülme oranı `target_coverage` (varsayılan `%99`) eşiğine ulaşana veya yeni alan katan nokta kalmayana kadar tekrarlanır.

### 1.4. En Kısa Rota Sıralaması (Harita Mesafesi + TSP)
Seçilen gözlem noktaları arasındaki mesafe Öklid uzaklığıyla hesaplanırsa duvarların arkasından geçen gerçek dışı kısa yollar oluşur. Bunun yerine:
1. Güvenli (`wall_margin`) hücreler üzerinde 8-komşuluklu (düz adım $1$, çapraz adım $\sqrt{2}$ hücre) en kısa yol yayılımı ile tüm seçilen noktalar arası gerçek yürüme mesafesi matrisi çıkarılır.
2. Başlangıç noktası sabit kalacak şekilde kalan noktaların tüm permütasyonları değerlendirilerek toplam yol uzunluğunu en küçükleyen **açık Gezgin Satıcı Problemi (Open TSP)** çözümü bulunur. Başlangıca geri dönülmediği için gereksiz mesafe ve süre artışı önlenir.

### 1.5. Otonom Gezinim ve Kapsama Ölçümü
- **Gezinim (`patrol_node`):** Planlanan noktalar `NavigateToPose` aksiyon istemcisi üzerinden sırayla Nav2'ye gönderilir. Her noktada hedef yönelim (`yaw`), bir sonraki noktaya bakacak şekilde ayarlanır. Nav2 kontrolcüsü olarak `config/burger.yaml` içinde DWB yerine dar kapı dönüşlerinde daha kararlı çalışan `RegulatedPurePursuitController` yapılandırılmıştır.
- **Ölçüm (`coverage_node`):** Robot hareket halindeyken `tf2` üzerinden her `/scan` taramasının `map` çerçevesindeki anlık konum ve yönü alınır, lidar ışınlarının geçtiği gezilebilir hücreler işaretlenir. `/odom` verisinden kat edilen mesafe biriktirilerek saniyede bir `zaman_s, mesafe_m, oran` kaydı CSV dosyasına yazılır.

---

## 2. Depo ve Paket Yapısı

```text
robotlar_ws/
├── README.md
└── src/plan_patrol/
    ├── config/
    │   └── burger.yaml           # Nav2 + AMCL + Regulated Pure Pursuit parametreleri
    ├── maps/
    │   ├── map.pgm               # Ortam haritası
    │   └── map.yaml              # Harita meta verileri (çözünürlük: 0.05 m)
    ├── include/plan_patrol/
    │   ├── map_utils.hpp         # Harita okuma, koordinat dönüşümü, flood_fill
    │   ├── candidates.hpp        # Aday nokta üretimi ve duvar güvenliği
    │   ├── art_gallery.hpp       # Raycasting ve Greedy Set Cover nokta seçimi
    │   ├── tsp.hpp               # Harita mesafe matrisi ve TSP rota sıralaması
    │   ├── drawing.hpp           # Harita ve plan görselleştirme (OpenCV)
    │   └── points_file.hpp       # CSV okuma/yazma
    ├── src/
    │   ├── plan_patrol_node.cpp  # 1) Devriye noktalarını planlar (CSV + PNG)
    │   ├── patrol_node.cpp       # 2) Noktaları NavigateToPose ile gezdirir
    │   ├── coverage_node.cpp     # 3) Süre, mesafe ve görülme oranını ölçer
    │   └── ...                   # Ortak kütüphane kaynak dosyaları
    ├── scripts/
    │   └── plot_coverage.py      # CSV çıktılarından zaman ve mesafe grafiği çizer
    └── results/                  # Örnek deney çıktıları (CSV ve PNG)
```

---

## 3. Paketin Yüklenmesi

### Gereksinimler
- ROS 2 Jazzy
- TurtleBot3 Navigation2 ve Gazebo ortamı (`low_level_autonomy` paketi)
- OpenCV (`libopencv-dev`) ve Matplotlib (`python3-matplotlib`)

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-turtlebot3-navigation2 \
  ros-jazzy-nav2-route \
  libopencv-dev \
  python3-matplotlib
```

### Derleme
Depoyu çalışma alanı olarak klonlayıp `plan_patrol` paketini derleyin:

```bash
git clone https://github.com/batoddy/optimal-patrol-path-planning.git ~/robotlar_ws
cd ~/robotlar_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select plan_patrol
source install/setup.bash
```

---

## 4. Çalıştırma

### Adım 1 — Devriye Rotasını Planlama
Öncelikle haritadan devriye noktalarını hesaplayıp `noktalar.csv` ve `rota.png` dosyalarını üretin:

```bash
ros2 run plan_patrol plan_patrol_node
```

İsteğe bağlı olarak planlama parametreleri komut satırından değiştirilebilir:

| Parametre | Varsayılan | Açıklama |
| :--- | :--- | :--- |
| `map_yaml` | `<pkg>/maps/map.yaml` | Harita YAML dosya yolu |
| `points` | `noktalar.csv` | Çıktı devriye noktaları CSV dosyası |
| `image` | `rota.png` | Plan görseli çıktı dosyası |
| `point_spacing` | `0.5` | Aday noktalar arası ızgara aralığı (m) |
| `wall_margin` | `0.2` | Duvarlara minimum güvenlik mesafesi (m) |
| `lidar_range` | `3.5` | Görünürlük hesabı için lidar menzili (m) |
| `target_coverage` | `0.99` | Hedeflenen alan görülme oranı (`0.0` – `1.0`) |

### Adım 2 — Gazebo, AMCL ve Nav2'yi Başlatma
Ayrı terminallerde simülasyonu ve navigasyon yığınını başlatın:

```bash
# Terminal 1: Gazebo house.world ortamı
ros2 launch low_level_autonomy house.launch.py
```

```bash
# Terminal 2: AMCL + Nav2 (paket içindeki harita ve burger.yaml ile)
PKG_SHARE=$(ros2 pkg prefix plan_patrol)/share/plan_patrol
ros2 launch turtlebot3_navigation2 navigation2.launch.py \
  use_sim_time:=true \
  map:=$PKG_SHARE/maps/map.yaml \
  params_file:=$PKG_SHARE/config/burger.yaml
```

RViz açıldığında **2D Pose Estimate** aracıyla robotun başlangıç konum ve yönelimini işaretleyin.

### Adım 3 — Kapsama Ölçümünü Başlatma
```bash
# Terminal 3: Süre, mesafe ve görülme oranı kaydı (last.csv ve last.png üretir)
ros2 run plan_patrol coverage_node --ros-args -p name:=last
```

### Adım 4 — Devriyeyi Yürütme
```bash
# Terminal 4: Planlanan noktaları NavigateToPose ile sırayla gez
ros2 run plan_patrol patrol_node --ros-args -p points:=noktalar.csv
```

Devriye tamamlandığında Terminal 3'te `Ctrl+C` ile `coverage_node` durdurulur; özet istatistikler terminale yazdırılır ve `last.csv` ile `last.png` kaydedilir.

### Adım 5 — Grafikleri Oluşturma
```bash
ros2 run plan_patrol plot_coverage.py last.csv
```

Bu komut, zamana ve kat edilen mesafeye göre görülme oranı grafiklerini `grafik.png` olarak kaydeder (birden fazla CSV verilerek farklı rotalar yan yana karşılaştırılabilir).

---

## 5. Örnek Çıktılar

Varsayılan parametrelerle (`point_spacing=0.5`, `wall_margin=0.2`, `lidar_range=3.5`, `target_coverage=0.99`) `house.world` haritası üzerinde yapılan deney sonuçları `src/plan_patrol/results/` dizininde yer almaktadır.

### 5.1. Planlanan Devriye Noktaları ve Rota
Algoritma, başlangıç konumu `(0, 0)` haricinde **9 devriye noktası** seçmiş ve TSP ile en kısa gezme sırasına dizmiştir (`src/plan_patrol/results/noktalar.csv`):

| Sıra | `x` (m) | `y` (m) |
| :---: | :---: | :---: |
| 1 | `3.52` | `1.49` |
| 2 | `4.02` | `-0.01` |
| 3 | `6.02` | `-6.01` |
| 4 | `4.52` | `-4.51` |
| 5 | `-1.48` | `-1.51` |
| 6 | `-3.48` | `0.99` |
| 7 | `-4.98` | `0.99` |
| 8 | `-7.98` | `0.49` |
| 9 | `-7.98` | `-3.01` |

![Planlanan Devriye Rotası](src/plan_patrol/results/rota.png)

*Yeşil `0` dairesi robotun başlangıç konumunu, kırmızı numaralı daireler TSP ile sıralanmış devriye noktalarını, yeşil noktalar güvenli aday ızgarasını, kırmızı noktalar duvar payı nedeniyle elenen adayları göstermektedir.*

### 5.2. Devriye Performans Metrikleri

| Metrik | Sonuç |
| :--- | :--- |
| **Devriye nokta sayısı** | 9 |
| **Toplam devriye süresi** | **192.9 s** (~3 dk 13 sn) |
| **Toplam kat edilen mesafe** | **38.37 m** |
| **Toplam gezilebilir alan görülme oranı** | **%99.69** |

### 5.3. Zamana ve Mesafeye Göre Görülme Oranı Grafikleri

![Zamana ve Mesafeye Göre Görülme Oranı Grafikleri](src/plan_patrol/results/grafik.png)

*Grafikte `60–100 s` (`12–21 m`) aralığındaki yatay seyir, robotun sağ alt odadan (`4` numaralı nokta) çıkıp daha önce taranmış olan orta koridordan sol bölgeye (`5` numaralı nokta) geçişini yansıtmaktadır; sol odaya girilmesiyle birlikte kapsama oranı hızla yükselerek `%99.69` seviyesine ulaşmaktadır.*

### 5.4. Devriye Sonunda Görülen Gezilebilir Alan

![Devriye Sonunda Görülen Alan](src/plan_patrol/results/last.png)

*Açık mavi alanlar devriye boyunca lidar tarafından görülen gezilebilir hücreleri, beyaz kalan çok küçük bölgeler ise mobilya/duvar arkası kör noktaları (`%0.31`) göstermektedir.*
