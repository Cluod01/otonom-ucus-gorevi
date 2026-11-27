



https://github.com/user-attachments/assets/f25f4cb8-5507-4805-b1dd-489fd50183f2







# PX4 SITL + Gazebo Harmonic + ROS 2 Humble İHA Offboard Kontrolü

Ubuntu 22.04 üzerinde **Gazebo Harmonic**, **PX4 Autopilot (SITL)**, **Micro XRCE-DDS Agent** ve **ROS 2 Humble (Python)** kullanarak otonom İHA simülasyonu kurma, haberleşme köprüsü oluşturma ve durum makinesi (state machine) tabanlı görev yürütme rehberi.

## Sistem Mimarisi

Gazebo, PX4 ve Python kontrol kodu ayrı süreçler olarak çalışır ve ağ soketleri üzerinden haberleşir:

```text
[ Python Kodu (iha_kontrol.py) ]
               ↕  (ROS 2 Topic'leri — px4_msgs)
   [ Micro XRCE-DDS Agent ]   (UDP 8888 Köprüsü)
               ↕  (uORB Mesajları)
     [ PX4 SITL Otopilot ]    (Uçuş Kontrolcüsü)
               ↕  (gz_bridge — Fizik/Sensör Verisi)
    [ Gazebo Harmonic Sim ]   (3D Dünya ve Fizik Motoru)
```

| Bileşen | Görevi |
| :--- | :--- |
| **Gazebo Sim (`gz sim`)** | Yerçekimi, aerodinamik, motor itkisi ve sensörleri (IMU, GPS, barometre) simüle eder. |
| **PX4 SITL** | Sanal uçuş kontrolcüsü olarak EKF/PID dengesini ve güvenlik kontrollerini (arming checks) yürütür. |
| **Micro XRCE-DDS Agent** | PX4 içindeki uORB mesajlarını ROS 2 DDS topic'lerine çeviren UDP köprüsüdür. |
| **`px4_msgs`** | Python kodunun PX4 komutlarını ve telemetri verilerini anlayabilmesi için gerekli mesaj tanımlarıdır. |
| **`iha_kontrol.py`** | `rclpy` tabanlı üst seviye otonomi düğümüdür. |

---

## Gereksinimler

* **İşletim Sistemi:** Ubuntu 22.04 LTS
* **ROS Sürümü:** ROS 2 Humble Hawksbill
* **Simülatör:** Gazebo Harmonic (PX4 `ubuntu.sh` betiği ile kurulur)
* **Otopilot:** PX4-Autopilot (`v1.18.0-beta1` veya güncel `main` dalı)

---

## Kurulum (Tek Seferlik)

### 1. ROS 2 Humble
```bash
sudo apt update && sudo apt install -y locales curl gnupg lsb-release
sudo curl -sSL [https://raw.githubusercontent.com/ros/rosdistro/master/ros.key](https://raw.githubusercontent.com/ros/rosdistro/master/ros.key) -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] [http://packages.ros.org/ros2/ubuntu](http://packages.ros.org/ros2/ubuntu) $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update && sudo apt install -y ros-humble-desktop python3-colcon-common-extensions
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

### 2. PX4-Autopilot ve Gazebo Bağımlılıkları
```bash
cd ~
git clone [https://github.com/PX4/PX4-Autopilot.git](https://github.com/PX4/PX4-Autopilot.git) --recursive
bash ~/PX4-Autopilot/Tools/setup/ubuntu.sh
```
> Kurulum tamamlandıktan sonra bilgisayarı yeniden başlatın ve `gz sim --version` ile Gazebo'nun kurulduğunu doğrulayın.

### 3. Micro XRCE-DDS Agent
```bash
cd ~
git clone [https://github.com/eProsima/Micro-XRCE-DDS-Agent.git](https://github.com/eProsima/Micro-XRCE-DDS-Agent.git)
cd Micro-XRCE-DDS-Agent
mkdir build && cd build
cmake ..
make -j$(nproc)
sudo make install
sudo ldconfig /usr/local/lib/
```

### 4. `px4_msgs` Paketinin Derlenmesi
```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone [https://github.com/PX4/px4_msgs.git](https://github.com/PX4/px4_msgs.git)
cd ~/ros2_ws
colcon build --packages-select px4_msgs
echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

---

## Çalıştırma Akışı

Simülasyonu her başlattığınızda **3 ayrı terminal** kullanın:

### 0. Temizlik (Gerekirse)
Önceki oturumdan kalan süreç ve kilit dosyalarını temizlemek için:
```bash
pkill -9 -f px4; pkill -9 -f "gz sim"; pkill -9 -f MicroXRCEAgent; rm -f /tmp/px4_lock-* /tmp/px4-sock-*
```

### 1. Terminal — Gazebo + PX4 SITL
`baylands` haritası ve `gz_standard_vtol` modeli ile başlatma:
```bash
cd ~/PX4-Autopilot && PX4_GZ_WORLD=baylands make px4_sitl gz_standard_vtol
```
> Terminalde `INFO [commander] Ready for takeoff!` mesajını görene kadar bekleyin.
> İlk çalıştırmada GCS bağlantısı olmadan arm edebilmek için `pxh>` konsoluna bir kez şu komutları girin:
> ```bash
> param set NAV_DLL_ACT 0
> param save
> ```

### 2. Terminal — Micro XRCE-DDS Köprüsü
```bash
MicroXRCEAgent udp4 -p 8888
```
> 1. terminalde `synchronized with time offset...` satırları aktığında köprü hazırdır.

### 3. Terminal — Python Kontrol Kodu
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
python3 iha_kontrol.py
```

---

## Görev Akışı (`iha_kontrol.py`)

Kod, zamanlayıcı yerine `/fmu/out/vehicle_local_position_v1` konum geri bildirimini kullanan bir **durum makinesi (state machine)** ile çalışır:

1. **INIT:** 1 saniye boyunca (10 Hz) `OffboardControlMode` ve `TrajectorySetpoint` akışı sağlar, ardından Offboard moduna geçip motorları Arm eder.
2. **TAKEOFF:** 5 metre irtifaya (`z = -5.0`, NED koordinat sistemi) yükselir.
3. **FORWARD:** Kuzey yönünde 10 metre (`x = 10.0`) ilerler.
4. **TURN_LEFT:** Olduğu yerde 90° sola (`yaw = -π/2`) döner.
5. **MOVE_LEFT:** Döndüğü yönde 5 metre (`y = -5.0`) ilerler.
6. **LAND:** `VEHICLE_CMD_NAV_LAND` komutu ile iniş yapar.

### Teknik Notlar
* **Koordinat Sistemi (NED):** `+X` Kuzey (ileri), `+Y` Doğu (sağ), `-Y` Batı (sol), `-Z` Yukarı (irtifa).
* **QoS Profili:** PX4 ile uyumlu çalışması için `BEST_EFFORT` ve `TRANSIENT_LOCAL` kullanılır.
* **Heartbeat Kuralı:** PX4 güvenlik gereği Offboard modunda en az `2 Hz` setpoint akışı ister (kodda `10 Hz` kullanılmıştır).
* **Hedef Toleransı:** Mevcut konum ile hedef arasındaki Öklid mesafesi `0.6 m` altına indiğinde sonraki aşamaya geçilir.

---







## Sık Karşılaşılan Hatalar ve Çözümleri

| Hata / Uyarı | Sebep | Çözüm |
| :--- | :--- | :--- |
| `Preflight Fail: No connection to the GCS` | `standard_vtol` profilinde varsayılan olarak GCS bağlantısı zorunludur. | `pxh>` konsolunda `param set NAV_DLL_ACT 0` ve `param save` çalıştırın (veya QGroundControl açın). |
| `previous session found on the agent` → `Segmentation fault` | PX4 kapatılıp açılırken eski `MicroXRCEAgent` açık kalmıştır. | Her yeniden başlatmada önce Agent'ı kapatın; önce PX4+Gazebo'yu, ardından Agent'ı açın. |
| `PX4 server already running for instance 0` | Arka planda PX4 süreci veya `/tmp/px4_lock-*` dosyası kalmıştır. | `pkill -9` ve `rm -f /tmp/px4_lock-* /tmp/px4-sock-*` ile temizleyin. |
| Topic'ler görünüyor ama komut gitmiyor | PX4 `v1.18` topic isimlerinde `_v1` sürüm eki kullanır. | `ros2 topic list \| grep fmu` ile aktif isimleri kontrol edin (`/fmu/in/vehicle_command_v1`). |
| `Ctrl + C` sonrası `RCLError: rcl_shutdown already called` | ROS 2 Humble kapanışı otomatik tetiklediğinde `shutdown()` ikinci kez çağrılır. | `if rclpy.ok(): rclpy.shutdown()` kontrolünü kullanın. |
