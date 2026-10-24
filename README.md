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
* **Modüler Mimari:** Kolayca genişletilebilir ROS 2 paket yapısı (`src/uav_control`, `src/uav_simulation`).
* **Genişletilebilir Altyapı:** İleride eklenecek pekiştirmeli öğrenme (RL) ve hedef takibi/kaçınma modülleri için uygun iskelet.

---

## 🛠️ Sistem Gereksinimleri
Projenin sorunsuz çalışabilmesi için hedef sistemde aşağıdaki bileşenlerin kurulu olması önerilir:
* **İşletim Sistemi:** Ubuntu 22.04 LTS
* **Middleware / Framework:** ROS 2 Humble Hawksbill
* **Simülatör:** Gazebo (Classic veya Fortress, sürüme göre)
* **Otopilot / Simülasyon Araçları:** ArduPilot (ArduPlane / ArduCopter SITL), MAVProxy, MAVLink

---

## 📂 Depo Mimarisi

```text
multi_uav_project/
├── README.md               # Proje dokümantasyonu
├── .gitignore              # Git dışarıda bırakma kuralları
├── src/                    # ROS 2 Workspace kaynak kodları
│   ├── uav_control/        # Navigasyon, kontrol ve otonomi düğümleri
│   ├── uav_simulation/     # Gazebo dünya, model (SDF/URDF) ve launch dosyaları
│   └── uav_interfaces/     # Özel ROS 2 mesaj ve servis tanımları
├── scripts/                # Otomasyon ve yardımcı Python/Bash betikleri
└── configs/                # ArduPilot parametre dosyaları (.param) ve MAVProxy ayarları
⚙️ Kurulum ve Başlangıç Rehberi
Yeni bir bilgisayara geçtiğinde projeyi ayağa kaldırmak için şu adımları takip edebilirsin:

1. Sistem Bağımlılıkları ve ROS 2 Kurulumu
Eğer sisteminde ROS 2 Humble kurulu değilse, resmi ROS 2 Humble Dokümantasyonu üzerinden masaüstü kurulumunu tamamla.

2. ArduPilot ve SITL Kurulumu
ArduPilot kaynak kodunu sistemine klonla ve SITL ortamını hazırla:

Bash
git clone [https://github.com/ArduPilot/ardupilot.git](https://github.com/ArduPilot/ardupilot.git) ~/ardupilot
cd ~/ardupilot
git submodule update --init --recursive
Tools/environment_install/install-prereqs-ubuntu.sh -y
. ~/.profile
3. Projeyi Klonlama ve Workspace Yapılandırması
Depoyu kendi çalışma alanına klonla:

Bash
mkdir -p ~/multi_uav_ws/src
cd ~/multi_uav_ws/src
# Kendi GitHub repozdan klonlayın:
git clone [https://github.com/KULLANICI_ADIN/multi_uav_project.git](https://github.com/KULLANICI_ADIN/multi_uav_project.git) .
4. Bağımlılıkların Derlenmesi (Colcon Build)
Workspace kök dizinine dönerek paketleri derle:

Bash
cd ~/multi_uav_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
5. Ortamın Aktifleştirilmesi
Derleme sonrasında ROS 2 ortamını terminale tanıt:

Bash
source install/setup.bash
🔬 Çalıştırma (Simülasyonu Başlatma)
(Simülasyon launch dosyaları eklendikten sonra bu kısım güncellenecektir)
Örnek olarak ArduPilot SITL and Gazebo ortamını başlatmak için ilgili launch betikleri kullanılabilir:

Bash
ros2 launch uav_simulation multi_uav_spawn.launch.py
📄 Lisans
Bu proje MIT Lisansı altında lisanslanmıştır.
