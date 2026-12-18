# Multi-UAV Çoklu Waypoint Navigasyon Geliştirme ve Doğrulama Raporu

- **Tarih:** 18.12.2026
- **Dal (Branch):** `navigationAndMissionPlanner`
- **Kapsam:** Çoklu İHA Waypoint Navigasyonu MVP (`multi_uav_interfaces`, `multi_uav_control`, `multi_uav_navigation`, `multi_uav_bringup`)
- **Durum:** ✅ Tekil İHA ve 3 İHA paralel 3B waypoint uçuşu Gazebo + ArduPilot SITL + MAVROS2 üzerinde doğrulandı; 9/9 birim testi geçti.

---

## 1. Doğrulama Özeti

### 1.1. 3 İHA Paralel 3B Waypoint Test Sonucu (Gazebo + SITL + MAVROS2)
Üç İHA aynı anda havalandırılıp birbirinden bağımsız 3B yerel ENU hedeflerine paralel `NavigateToWaypoint` Action çağrılarıyla gönderildi:

| İHA | Hedef Konum (Local ENU) | Sonuç | Final Mesafe Hatası |
| :--- | :--- | :---: | :---: |
| `uav1` | `(10.0, 0.0, 5.0)` | `SUCCEEDED` | `0.262 m` |
| `uav2` | `(10.0, 4.0, 6.0)` | `SUCCEEDED` | `0.270 m` |
| `uav3` | `(10.0, 8.0, 7.0)` | `SUCCEEDED` | `0.306 m` |

*(Kabul yarıçapı varsayılanı: `0.50 m` — tüm İHA'lar tolerans içine girerek görevi başarıyla tamamladı.)*

### 1.2. Birim Testleri (`pytest`)
- `src/multi_uav_control/test/test_uav_controller.py`: **4/4 geçti** (`ERROR` korunumu, `LANDED` korunumu, setpoint hakemi + acil RTL kesmesi, `ERROR`'dan otomatik retry).
- `src/multi_uav_navigation/test/test_navigation_core.py`: **5/5 geçti** (3B mesafe/tolerans, waypoint doğrulama, WGS84↔ENU dönüşüm roundtrip, origin zorunluluğu, executor hedefe ulaşma ve timeout).

---

## 2. Mimari Açıklama ve Temel Tasarım Kararları

### 2.1. 11 Paketlik Hedef Mimari ve Mevcut Konum
Proje, sorumlulukların birbirine karışmaması için modüler ROS 2 paket sınırları üzerine kurulmuştur:

| Paket | Rol | Durum |
| :--- | :--- | :--- |
| `multi_uav_interfaces` | Ortak `.msg`, `.srv`, `.action` sözleşmeleri | Aktif (`UAVState.msg`, `NavigateToWaypoint.action`) |
| `multi_uav_config` | İHA kimlik, SYSID ve port konfigürasyon fabrikası | Aktif |
| `multi_uav_bringup` | Dinamik SDF dünya üretici, SITL yöneticisi, launch ve `.parm`/`.yaml` ayarları | Aktif |
| `multi_uav_control` | **FCU/MAVROS tek çıkış kapısı**, uçuş FSM'si, acil durum önceliği ve otopilot backend | Aktif |
| `multi_uav_navigation` | Per-UAV `NavigateToWaypoint` Action Server, Local ENU, GPS adaptörü ve koordinat dönüşümü | Aktif (yeni eklendi) |
| `multi_uav_mission` | Çoklu waypoint ve üst düzey görev yaşam döngüsü (`MissionManager`, `BaseMission`) | Sıradaki aşama |
| `multi_uav_simulation` | GUI ve Mission için üst seviye simülasyon yaşam döngüsü API'si | Planlandı |
| `multi_uav_swarm` | Sürü algoritmaları (Lider-Takipçi, ABC, RL/CTDE) | İskelet |
| `multi_uav_communication` | İHA'lar arası haberleşme arayüzü / ağ kısıt modeli (menzil, gecikme, paket kaybı) | Planlandı |
| `multi_uav_state` | İhtiyaç halinde merkezi filo durum toplayıcısı | İskelet |
| `multi_uav_gui` | PyQt tabanlı kullanıcı arayüzü | Planlandı |

### 2.2. Tek Çıkış Kapısı (Single Point of Actuation) ve Acil Durum Önceliği
Navigasyon katmanı **hiçbir zaman doğrudan MAVROS'a setpoint yayınlamaz**. Tüm hareket hedefleri `multi_uav_control` içindeki komut hakeminden (Command Arbitration) geçer:

```text
Action Client (CLI / Mission / GUI)
        │  /uavX/navigate_to_waypoint (NavigateToWaypoint.action)
        ▼
multi_uav_navigation (navigation_node)
        │  /uavX/control/position_setpoint (PoseStamped, 2 Hz)
        ▼
multi_uav_control (uav_node → UAVController) ◄── Acil Durum (/uavX/rtl, /uavX/emergency_land)
        │  (Sadece FLYING + GUIDED + acil durum yokken geçirir)
        ▼
ArduPilotBackend (ControlBackend)
        │  /uavX/setpoint_position/local (PoseStamped)
        ▼
MAVROS2 ──(İzole TCP: 5760 + 10*(i-1))──► ArduPilot SITL ──(FDM UDP: 9002/9003 + 10*(i-1))──► Gazebo
```

**Öncelik Hiyerarşisi:**
1. **Emergency RTL / Emergency LAND** (0 ms gecikme ile aktif navigasyonu keser, setpoint kapısını kapatır)
2. **Normal Uçuş Yaşam Döngüsü** (`ARM`, `DISARM`, `TAKEOFF`, `LAND`)
3. **Aktif Navigasyon Setpoint'leri** (yalnızca `FLYING` + `GUIDED` + `emergency_active == false`)

### 2.3. İzole Çoklu İHA Haberleşme Topolojisi
Her İHA (`i = 1..N`) tamamen ayrıştırılmış kaynaklarla çalışır:

| İHA | Namespace | SITL Instance | MAVLink SYSID | Doğrudan SITL TCP | Gazebo FDM In / SITL In | Gimbal Topic Ön Eki |
| :--- | :--- | :---: | :---: | :---: | :---: | :--- |
| UAV 1 | `/uav1` | `0` | `1` | `127.0.0.1:5760` | `9002 / 9003` | `/uav1/gimbal/*` |
| UAV 2 | `/uav2` | `1` | `2` | `127.0.0.1:5770` | `9012 / 9013` | `/uav2/gimbal/*` |
| UAV 3 | `/uav3` | `2` | `3` | `127.0.0.1:5780` | `9022 / 9023` | `/uav3/gimbal/*` |

- `sim_vehicle.py` **`--no-mavproxy -w`** ile çalıştırılarak tekil MAVProxy darboğazı ve İHA'lar arası `COMMAND_ACK` karışması ortadan kaldırılmıştır.
- Her `uav_node`, FCU'ya bağlandığı anda MAVROS `/uavX/set_stream_rate` servisini otomatik çağırarak 10 Hz telemetri akışını başlatır.

### 2.4. Koordinat Sistemi ve GPS Hazırlığı
- İlk aşamada yerel **ENU** (`x=Doğu`, `y=Kuzey`, `z=Yukarı`, metre) kullanılır.
- `NavigateToWaypoint.action` içinde `FRAME_LOCAL_ENU=0` ve `FRAME_GLOBAL_WGS84=1` şimdiden tanımlıdır.
- `GPSAdapter`, MAVROS'un `global_position/global`, `rel_alt`, `compass_hdg` ve `home_position/home` topic'lerini arka planda okuyarak `CoordinateTransformer` için home referansını hazırlar (`relative_altitude` ile AMSL/WGS84 yükseklik referansı bilinçli olarak ayrı tutulmuştur).

---

## 3. Yapılan Kod Değişiklikleri

### 3.1. `multi_uav_interfaces`
- **Güncellendi — `src/multi_uav_interfaces/msg/UAVState.msg`:** `connected`, `status`, `emergency_active` ve `geometry_msgs/Point position` alanları eklendi.
- **Eklendi — `src/multi_uav_interfaces/action/NavigateToWaypoint.action`:** Local ENU / Global WGS84 hedefi, kabul yarıçapı, timeout, canlı feedback (`current_position`, `distance_remaining`, `elapsed_time`) ve sonuç (`success`, `message`, `final_distance`).
- **Güncellendi — `CMakeLists.txt` ve `package.xml`:** `geometry_msgs` ve `action_msgs` bağımlılıkları ile yeni action üretimi eklendi.

### 3.2. `multi_uav_control`
- **Güncellendi — `autopilot/control_backend.py`:** `send_position_setpoint(...)` soyut metodu ve `configure_stream_rate(rate_hz=10)` metodu eklendi; kullanılmayan `Future` import'u kaldırıldı.
- **Güncellendi — `autopilot/ardupilot_backend.py`:** `setpoint_position/local` publisher'ı ve `set_stream_rate` (`mavros_msgs/srv/StreamRate`) istemcisi eklendi.
- **Güncellendi — `uav_controller.py`:**
  - `UAVStatus.RTL`, `emergency_active`, `last_error_message`, `request_rtl()`, `request_land(emergency=...)`, `reset_error()` ve `send_navigation_setpoint()` (Command Arbitration) eklendi.
  - Pasif telemetrinin `ERROR` ve `LANDED` durumlarını sessizce ezmesi düzeltildi.
  - Kullanıcının `arm` / `takeoff` / `land` / `rtl` komutunu yeniden denediğinde `ERROR` durumundan otomatik çıkması (`_recover_from_error_for_retry`) sağlandı.
  - Gecikmiş/çakışan ACK durumuna rağmen telemetri `armed=True` doğruluyorsa `ARMED` kabul edilmesi eklendi.
- **Güncellendi — `uav_node.py`:**
  - `control/position_setpoint` abonesi, 5 Hz zenginleştirilmiş `uav_state` yayını ve `rtl`, `emergency_land`, `reset_error` servisleri eklendi.
  - FCU `connected` olduğunda otomatik `configure_stream_rate(10)` tetiklenmesi eklendi.
- **Eklendi — `test/test_uav_controller.py`:** 4 adet FSM ve acil durum birim testi.

### 3.3. `multi_uav_navigation` (Yeni Paket)
- **`local_navigation.py`:** `LocalPoint`, `LocalWaypoint`, 3B Öklid mesafesi ve tolerans kontrolü.
- **`coordinate_transformer.py`:** `GlobalPoint` ve home referanslı WGS84 ↔ Local ENU dönüşümü.
- **`gps_adapter.py`:** MAVROS global pozisyon ve home topic abonelikleri.
- **`waypoint_executor.py`:** ROS'tan bağımsız hedef/mesafe/timeout değerlendiricisi.
- **`navigation_node.py`:** Her İHA namespace'inde çalışan `navigate_to_waypoint` Action Server (`MultiThreadedExecutor` + `ReentrantCallbackGroup`), 2 Hz setpoint yayını (`control/position_setpoint` üzerinden), 5 sn geçici bağlantı toleransı, acil durumda 0 ms anlık iptal.
- **`test/test_navigation_core.py`:** 5 adet çekirdek navigasyon birim testi.

### 3.4. `multi_uav_bringup`
- **Güncellendi — `config/frame.parm`:** `FRAME_CLASS 1`, `FRAME_TYPE 1`, `ARMING_CHECK 0`, `DISARM_DELAY 30` ve `SR0/1/2` MAVLink akış hızları eklendi.
- **Güncellendi — `multi_uav_bringup/sitl_manager.py`:** `--no-mavproxy` ve `-w` (`--wipe-eeprom`) eklendi; `-P ARMING_CHECK=0` kaldırıldı; `config/frame.parm` öncelikli okunuyor.
- **Güncellendi — `multi_uav_bringup/simulation_generator.py`:** `<pose degrees="true">` düzeltildi ve gimbal topic'leri `/uavX/gimbal/cmd_*` şeklinde izole edildi.
- **Güncellendi — `launch/multi_uav.launch.py`:** Varsayılan doğrudan izole TCP (`tcp://127.0.0.1:5760 + 10*(i-1)`), `gcs_url: ''`, `respawn=True` ve her İHA için `navigation_node` eklendi.
- **Güncellendi — `launch/simulation.launch.py`:** Başlatma sırası Gazebo (`0s`) → SITL (`4s`) → MAVROS + Kontrol + Navigasyon (`10s`) şeklinde kademelendirildi.
- **Güncellendi — `package.xml` & `setup.py`:** `multi_uav_navigation` bağımlılığı ve `config/*.parm` kurulumu eklendi.

---

## 4. Başlatma ve Kontrol Komutları Rehberi

*(Tüm komutlar terminalde satır bölünmesi yaşamamak için kısa satırlar halinde hazırlanmıştır.)*

### 4.1. Derleme ve Birim Testleri
```bash
cd ~/Desktop/MultiUAV
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

```bash
python3 -m pytest \
  src/multi_uav_control/test/test_uav_controller.py \
  src/multi_uav_navigation/test/test_navigation_core.py -v
```

### 4.2. Terminal 1 — Simülasyonu Başlatma (3 İHA)
```bash
cd ~/Desktop/MultiUAV
source /opt/ros/humble/setup.bash
source install/setup.bash
PKG=multi_uav_bringup
ros2 launch $PKG simulation.launch.py uav_count:=3
```
*(Gazebo + SITL + MAVROS'un açılıp bağlanması için ~20–25 saniye bekle.)*

### 4.3. Terminal 2 — Ortamı Hazırlama ve Durum Kontrolü
```bash
cd ~/Desktop/MultiUAV
source /opt/ros/humble/setup.bash
source install/setup.bash
for id in 1 2 3; do
  echo "=== uav$id ==="
  ros2 topic echo /uav$id/uav_state --once
done
```
*(Üç İHA'da da `connected: true` ve `position.z` ≈ `0.19` görününce uçuşa hazırsın.)*

### 4.4. Tek İHA (`uav1`) Arm → Takeoff → Waypoint
```bash
# 1) Arm et (3-5 sn bekle)
ros2 service call /uav1/arm std_srvs/srv/SetBool "{data: true}"

# 2) Kalkış yap (~10 sn bekle, status: FLYING olmalı)
ros2 service call /uav1/takeoff std_srvs/srv/Trigger "{}"

# 3) Waypoint gönder (canlı feedback ile)
ACT=/uav1/navigate_to_waypoint
TYPE=multi_uav_interfaces/action/NavigateToWaypoint
GOAL="{target_position: {x: 10.0, y: 5.0, z: 5.0}}"
ros2 action send_goal $ACT $TYPE "$GOAL" --feedback
```

### 4.5. 3 İHA Paralel Arm → Takeoff → Waypoint
```bash
# 1) Hepsini Arm et
for id in 1 2 3; do
  ros2 service call /uav$id/arm std_srvs/srv/SetBool "{data: true}"
done
```
*(5 saniye bekle)*
```bash
# 2) Hepsini Takeoff yaptır
for id in 1 2 3; do
  ros2 service call /uav$id/takeoff std_srvs/srv/Trigger "{}"
done
```
*(~10–12 saniye bekle; 3 İHA da 5m'de `status: FLYING` olsun)*
```bash
# 3) 3 İHA'yı aynı anda farklı 3B hedeflere gönder
T=multi_uav_interfaces/action/NavigateToWaypoint
G1="{target_position: {x: 10.0, y: 0.0, z: 5.0}}"
G2="{target_position: {x: 10.0, y: 4.0, z: 6.0}}"
G3="{target_position: {x: 10.0, y: 8.0, z: 7.0}}"
ros2 action send_goal /uav1/navigate_to_waypoint $T "$G1" &
ros2 action send_goal /uav2/navigate_to_waypoint $T "$G2" &
ros2 action send_goal /uav3/navigate_to_waypoint $T "$G3" &
wait
```

### 4.6. İniş, Acil Durum, Hata Temizleme ve Teşhis
```bash
# Normal iniş
ros2 service call /uav1/land std_srvs/srv/Trigger "{}"

# Acil RTL (aktif waypoint'i anında keser ve eve döner)
ros2 service call /uav1/rtl std_srvs/srv/Trigger "{}"

# Acil İniş (aktif waypoint'i anında keser)
ros2 service call /uav1/emergency_land std_srvs/srv/Trigger "{}"

# ERROR durumunu manuel temizleme
ros2 service call /uav1/reset_error std_srvs/srv/Trigger "{}"

# ArduPilot uyarı/PreArm mesajlarını dinleme
ros2 topic echo /uav1/statustext/recv

# Yerel pozisyon yayın hızını ölçme
ros2 topic hz /uav1/local_position/pose
```

---

## 5. Karşılaşılan Hatalar, Kök Sebepleri ve Çözümleri

Gelecekte benzer belirtiler görüldüğünde hızlı çözüm için bu oturumda karşılaşılan tüm hatalar kayıt altına alınmıştır:

### Hata 1: `ARM request rejected. Result: 4` + 4 sn donmalar + `FCU is not connected`
- **Belirti:** 3 İHA çalışırken `ARM` komutu `Result: 4` döndürüyor, `local_position/pose` yayın aralığı 4 saniyeye kadar çıkıyor ve uçuş sırasında `FCU is not connected` ile navigasyon kesiliyordu.
- **Kök Sebep:** `sim_vehicle.py -n 3` tek bir `mavproxy.py` başlatıp 3 İHA'nın tüm MAVLink paketlerini ve `COMMAND_ACK` yanıtlarını 3 UDP portuna (`14550/14560/14570`) birden çoğaltıyordu (hem tek iş parçacıklı darboğaz hem de İHA'lar arası ACK çapraz karışması).
- **Kalıcı Çözüm:** `sitl_manager.py`'ye `--no-mavproxy` eklendi; her MAVROS düğümü doğrudan kendi izole SITL TCP portuna (`tcp://127.0.0.1:5760`, `5770`, `5780`) bağlandı.

### Hata 2: `sim_vehicle.py -P ARMING_CHECK=0` çalışmaması ve eski `eeprom.bin` kalıntıları
- **Belirti:** `frame.parm` veya `-P ARMING_CHECK=0` güncellense bile ArduPilot eski parametrelerle açılıp pre-arm reddi veriyordu.
- **Kök Sebep:** (a) ArduPilot'un `sim_vehicle.py` (satır 1000) dosyasındaki `sp.replace("=", " ")` satırı sonucu geri atamadığı için `-P ARMING_CHECK=0` bozuk yazılıyordu. (b) Diskteki eski `eeprom.bin` dosyaları `--defaults` parametrelerinin üzerine yazılmasını engelliyordu.
- **Kalıcı Çözüm:** `ARMING_CHECK 0` doğrudan `config/frame.parm` içine yazıldı ve `sitl_manager.py` komutuna `-w` (`--wipe-eeprom`) eklendi.

### Hata 3: 3 İHA kalktığı halde `position.z: 0.0` kalması ve `TAKEOFF` timeout → `ERROR`
- **Belirti:** `--no-mavproxy` geçişinden sonra İHA'lar Gazebo'da 5 metreye çıkıyordu ama `uav_state` içinde `position: (0, 0, 0)` kalıyor, 60 sn sonra `TAKEOFF` zaman aşımına uğrayıp `ERROR` oluyordu.
- **Kök Sebep:** MAVProxy devreden çıkınca ArduPilot'a `REQUEST_DATA_STREAM` gönderen bir bileşen kalmadığı için MAVROS `/uavX/local_position/pose` akışı başlamıyordu.
- **Kalıcı Çözüm:** `ArduPilotBackend.configure_stream_rate(10)` eklendi; `UAVNode` FCU'ya bağlandığı anda (`/uavX/set_stream_rate` üzerinden) 10 Hz telemetri akışını otomatik başlatıyor.

### Hata 4: `Arm: Main loop slow (333Hz < 400Hz)` ve `Arm: Gyros inconsistent`
- **Belirti:** Gazebo CPU yükünü azaltmak için `max_step_size` değeri `0.001`'den `0.002`'ye çıkarıldığında ArduCopter `statustext/recv` üzerinden bu iki hatayı verip `ARM`'ı reddetti.
- **Kök Sebep:** ArduCopter'ın 400 Hz (`2.5 ms`) ana döngüsü, `2 ms` lockstep fizik adımıyla tam bölünemediği için `333 Hz`'e düştü.
- **Kalıcı Çözüm:** `templates/world/multi_uav.sdf` içinde `<max_step_size>0.001</max_step_size>` (1 ms) korunmalıdır.

### Hata 5: `Controller is in ERROR state` kilidinde takılı kalma ve `ARM` sırasında `GUIDED` zorlaması
- **Belirti:** Simülasyon açılışında erken `arm` çağrıldığında kontrolcü `ERROR` durumuna kilitlenip sonraki denemeleri engelliyordu; ayrıca `GUIDED` modda `ARM` denemesi EKF3 henüz hazır değilken reddediliyordu.
- **Kök Sebep:** `ERROR` durumu yeni kullanıcı komutlarıyla otomatik temizlenmiyordu ve `GUIDED` mod EKF pozisyon kilidi olmadan `ARM` kabul etmiyordu.
- **Kalıcı Çözüm:** `ARM` mevcut modda (`STABILIZE`) doğrudan gönderilir (`GUIDED` geçişini `takeoff` yapar), `DISARM_DELAY 30` ile yerde erken disarm önlenir ve yeni bir `arm`/`takeoff`/`land`/`rtl` çağrısı `ERROR` durumunu otomatik sıfırlar.

### Hata 6: SDF `<pose>` açısı radyan yorumu ve Gimbal topic çakışması
- **Belirti:** `simulation.yaml` içindeki `yaw: 90.0` değeri `<pose degrees="true">` olmadan yazıldığı için 90 radyan yorumlanıyordu; tüm İHA'lar aynı `/gimbal/cmd_*` topic'lerini paylaşıyordu.
- **Kök Sebep:** `simulation_generator.py` `<pose>` niteliğini ve gimbal topic ön ekini üretmiyordu.
- **Kalıcı Çözüm:** `simulation_generator.py` `<pose degrees="true">` ve `/uavX/gimbal/cmd_*` üretecek şekilde düzeltildi.

### Hata 7: `The passed action type is invalid` / `UAVState is invalid` ve satır bölünmesi
- **Belirti:** Yeni terminalde `ros2 action send_goal` veya `ros2 topic echo` arayüz hatası veriyordu; uzun komutlar kopyalanırken alt satıra bölünüp `No such file or directory` veriyordu.
- **Kök Sebep:** Terminal yanlış klasörde (`~/Desktop/UAVSimulation`) kalmış veya `colcon build` sonrası `source ~/Desktop/MultiUAV/install/setup.bash` yapılmamıştı; uzun komutlar satır sonu `\` olmadan yapıştırılmıştı.
- **Kalıcı Çözüm:** Her yeni terminalde `cd ~/Desktop/MultiUAV && source /opt/ros/humble/setup.bash && source install/setup.bash` çalıştırılmalı ve uzun komutlar kısa değişkenlerle verilmelidir.

---

## 6. Bir Sonraki Aşama: `multi_uav_mission` (Çoklu Waypoint Görev Yöneticisi)

Waypoint navigasyon katmanı doğrulandığına göre sıradaki adım:
1. `multi_uav_interfaces` içine `ExecuteMission.action` (ve `MissionStatus.msg`) tanımlamak,
2. `multi_uav_mission` paketini (`BaseMission`, `NavigationMission`, `MissionManager`) oluşturmak,
3. Tek veya çoklu İHA için **sıralı çoklu waypoint rotası** (ör. kare/devriye/grid tarama), ilerleme takibi, iptal ve acil RTL/LAND kesmesini doğrulamak.
