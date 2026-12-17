# Multi-UAV Autonomous Simulation Framework

> **Bitirme Projesi / Tasarım Projesi (Capstones Research Project)**  
> Geliştiren: Yusuf  
> Danışmanlık ve Akademik Altyapı: Erciyes Üniversitesi Bilgisayar Mühendisliği  

---

## 📌 Proje Hakkında
Bu depo, çoklu İHA (Multi-UAV) sistemlerinin otonom uçuş koordinasyonu, simülasyonu ve kontrolü için geliştirilmiş uçtan uca bir araştırma ve geliştirme projesidir. **ROS 2 (Humble)** ve **ArduPilot SITL (Software In The Loop)** altyapısını kullanarak gerçekçi fizik simülasyonları gerçekleştirir; ilerleyen aşamalarda **Çok Ajanlı Pekiştirmeli Öğrenme (Multi-Agent Reinforcement Learning - MARL / MAPPO)** algoritmalarıyla tehdit kaçınma ve kol uçuşu senaryolarını simüle etmeyi amaçlar.

### 🚀 Temel Özellikler
* **ROS 2 Humble Entegrasyonu:** Dağıtık düğüm mimarisi ile gerçek zamanlı veri akışı ve kontrolü.
* **ArduPilot SITL & Gazebo:** Gerçekçi aerodinamik, sensör gürültüsü ve 3 boyutlu ortam simülasyonu.
* **Modüler Mimari:** Kolayca genişletilebilir ROS 2 paket yapısı (`multi_uav_bringup`, `multi_uav_config`, `multi_uav_control`, `multi_uav_interfaces`, `multi_uav_state`, `multi_uav_swarm`).
* **Genişletilebilir Altyapı:** İleride eklenecek pekiştirmeli öğrenme (RL) ve hedef takibi/kaçınma modülleri için uygun iskelet.

---

## 🛠️ Sistem Gereksinimleri
Projenin sorunsuz çalışabilmesi için hedef sistemde aşağıdaki bileşenlerin kurulu olması önerilir:
* **İşletim Sistemi:** Ubuntu 22.04 LTS
* **Middleware / Framework:** ROS 2 Humble Hawksbill
* **Simülatör:** Gazebo (`gz sim`) + `ardupilot_gazebo` eklentisi ve modelleri
* **Otopilot / Simülasyon Araçları:** ArduPilot (ArduCopter SITL), MAVROS, MAVProxy, MAVLink

---

## 📂 Depo Mimarisi

```text
MultiUAV/
├── README.md                          # Proje dokümantasyonu ve güncelleme geçmişi
├── .gitignore                         # Git dışarıda bırakma kuralları
├── docs/                              # Sistem geri yükleme ve teknik dokümanlar
└── src/                               # ROS 2 Workspace kaynak kodları
    ├── multi_uav_bringup/             # Dinamik Gazebo SDF üretimi, SITL yöneticisi, launch ve config (.yaml, .parm)
    ├── multi_uav_config/              # Statik İHA kimlik, SYSID ve port konfigürasyon fabrikası
    ├── multi_uav_control/             # İHA düğümü, FSM kontrolcü ve otopilot backend katmanı
    ├── multi_uav_interfaces/          # Özel ROS 2 mesaj tanımları (UAVState.msg)
    ├── multi_uav_state/               # Merkezi çoklu İHA durum/telemetri katmanı (geliştirme aşamasında)
    └── multi_uav_swarm/               # Eklenti dostu sürü/RL algoritma katmanı (geliştirme aşamasında)
```

---

## ⚙️ Kurulum ve Başlangıç Rehberi
Yeni bir bilgisayara geçtiğinde projeyi ayağa kaldırmak için şu adımları takip edebilirsin:

### 1. Sistem Bağımlılıkları ve ROS 2 Kurulumu
Eğer sisteminde ROS 2 Humble kurulu değilse, resmi ROS 2 Humble Dokümantasyonu üzerinden masaüstü kurulumunu ve `mavros` paketlerini tamamla.

### 2. ArduPilot SITL ve `ardupilot_gazebo` Kurulumu
ArduPilot kaynak kodunu sistemine klonla ve SITL ortamını hazırla:

```bash
git clone https://github.com/ArduPilot/ardupilot.git ~/ardupilot
cd ~/ardupilot
git submodule update --init --recursive
Tools/environment_install/install-prereqs-ubuntu.sh -y
. ~/.profile
```

Gazebo simülasyon modelleri (`iris_with_standoffs`, `gimbal_small_3d`, `runway`) ve `ArduPilotPlugin` için `ardupilot_gazebo` kurulu olmalı ve ortam değişkenleri tanımlanmalıdır:

```bash
export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ardupilot_gazebo/build:${GZ_SIM_SYSTEM_PLUGIN_PATH}
export GZ_SIM_RESOURCE_PATH=$HOME/ardupilot_gazebo/models:$HOME/ardupilot_gazebo/worlds:${GZ_SIM_RESOURCE_PATH}
```

> **Not:** `frame.parm` dosyası proje içinde `src/multi_uav_bringup/config/frame.parm` yolunda tutulduğu için `~/ardupilot` dizininde ek bir değişiklik yapmana gerek yoktur.

### 3. Projeyi Klonlama ve Derleme (Colcon Build)
Depoyu klonla ve workspace kök dizininde paketleri derle:

```bash
git clone <REPO_URL> MultiUAV
cd MultiUAV
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
```

### 4. Ortamın Aktifleştirilmesi
Derleme sonrasında ROS 2 ortamını terminale tanıt:

```bash
source install/setup.bash
```

---

## 🔬 Çalıştırma (Simülasyonu Başlatma)
Gazebo, ArduPilot SITL, MAVROS ve `uav_node` düğümlerini tek komutla başlatmak için:

```bash
ros2 launch multi_uav_bringup simulation.launch.py uav_count:=3
```

`uav_count` parametresi verilmezse `src/multi_uav_bringup/config/simulation.yaml` içindeki değer kullanılır.

---

## 📝 Güncelleme Geçmişi

### 17.12.2026
* **Taşınabilirlik ve `.gitignore` düzenlemeleri:**
  * `.gitignore` içindeki geniş `*.parm` kuralı, yalnızca çalışma anında oluşan `mav.parm` dosyasını dışlayacak şekilde daraltıldı (proje içindeki parametre dosyalarının git ile takip edilebilmesi için).
  * `*.csv` kuralı `logs/*.csv` ve `telemetry/*.csv` şeklinde log dizinlerine sınırlandı.
  * Otomatik üretilen dünya dosyalarını barındıran `/generated/` dizini `.gitignore` içine eklendi.
* **ArduPilot `frame.parm` paket içine alındı:**
  * `~/ardupilot` dizinine dokunulmadan `frame.parm` dosyasının bir kopyası `src/multi_uav_bringup/config/frame.parm` altına eklendi.
  * `src/multi_uav_bringup/setup.py` `config/*.parm` dosyalarını da paket kurulumuna dahil edecek şekilde güncellendi.
  * `src/multi_uav_bringup/multi_uav_bringup/sitl_manager.py`, öncelikle paket config dizinindeki `frame.parm` dosyasını okuyacak (bulunamazsa `~/ardupilot/frame.parm` yoluna geri düşecek) şekilde güncellendi.
* **Dokümantasyon güncellendi:**
  * `README.md` içindeki depo mimarisi, `ardupilot_gazebo` ortam değişkenleri ve `simulation.launch.py` çalıştırma komutu güncel proje yapısına göre düzenlendi.

---

## 📄 Lisans
Bu proje MIT Lisansı altında lisanslanmıştır.
