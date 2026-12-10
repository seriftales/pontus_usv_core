# Pontus USV Core Simulation

Pontus , WAM-V 4.9m katamaran platformu üzerinde çalışan harici insan müdahalesi olmadan üç aşamalı deniz parkurunu 

1. **Nokta Takibi**
2. **Engelli Koridor Parkuru**
3. **Kamikaze Angajmanı** 

uçtan uca tamamlayabilen modüler bir İnsansız Deniz Aracı yazılım yığınıdır.

<img width="800" height="400" alt="pontus0" src="https://github.com/user-attachments/assets/b3c395e3-7f0e-4607-bb17-58cf106f163d" />
<img width="800" height="400" alt="pontus1" src="https://github.com/user-attachments/assets/083c7088-d7a4-48b8-a119-6564a6271b00" />
<img width="800" height="400" alt="pontus5" src="https://github.com/user-attachments/assets/56ce48c2-3f1f-4e0c-b5b2-cf86c012ac23" />
<img width="800" height="400" alt="pontus4" src="https://github.com/user-attachments/assets/06247734-f0a4-4823-96dc-a52e9359c3ac" />
<img width="800" height="400" alt="pontus3" src="https://github.com/user-attachments/assets/3599e882-16cd-4521-8554-6670e73546f5" />
<img width="800" height="400" alt="pontus2" src="https://github.com/user-attachments/assets/21c7af53-0453-46f0-9135-af7954664c13" />





**Bu proje Creatiny İnsansız Deniz Araçları yazılım ekibi bünyesinde çalışırken TEKNOFEST İnsansız Deniz Araçları yarışması için tasarladığımız sistemin simülasyon ortamına uyarlanmış halidir**


## Temel Özellikler

**Modüler Mimari:** pontus_interfaces (veri kontratları), pontus_simulation (fizik, sensörler ve parkur), pontus_perception (RGB-D görüntü işleme) ve pontus_control (C++17 çok iş parçacıklı görev yöneticisi) birbirine yalnızca ROS 2 topic ve servis arayüzleri üzerinden bağlanır.

**Konfigürasyon Odaklı Yönetim:** Waypoint koordinatları, kontrolcü kazançları, güvenlik sınırları, watchdog zaman aşımları ve hedef duba rengi koda gömülü değildir; paket bazlı YAML dosyalarından derleme gerektirmeden yönetilir.

**Multi-Threaded C++ Çekirdeği:** 4 iş parçacıklı MultiThreadedExecutor, kilit çekişmesini azaltan shared_state anlık kopya modeli ve disk G/Ç maliyetini kontrol döngüsünden ayıran async_logger arka plan iş parçacığı içerir.

**Çevresel Dayanıklılık ve Failsafe Watchdog:** Rüzgar ve dalga dikliği altında doğrulama yapıldı. MAVROS bağlantısı veya algılama akışı kesildiğinde aracı güvenli duruşa alan watchdog mekanizması oluşturuldu.

## Sistem Mimarisi 

### 1. pontus_simulation — Sanal Deniz ve Tekne Ortamı

**Araç ve Sensörler (urdf/):** WAM-V katamaran gövdesi üzerinde yalnızca görev kritik sensörler aktiftir: ZED RGB-D kamera (640x360, 15 Hz, ~110° FOV, 0.4–30 m derinlik), 100 Hz ENU IMU ve GPS.

**ArduPilot Köprüsü (pontus_sitl.parm):** libArduPilotPlugin.so üzerinden UDP 9002 ile JSON FDM haberleşmesi kurulur. SERVO1 (Function 73, sol) ve SERVO3 (Function 74, sağ) kanalları [-600 N, +600] itki üretir.

**Parkur ve Bozucu Etkenler (worlds/pontus.sdf):** DART fizik motoru (4 ms), rüzgar ve diklikli dalga alanı altında 3 aşamalı parkur

### 2. pontus_interfaces — Düğümler Arası Dil

**Mesajlar:** Görev 2 için turuncu/sarı duba mesafe ve yön bilgisini; Görev 3 için hedef bulundu mu, ne kadar uzakta ve ekranda ne kadar sağda/solda bilgisini taşır.

**Servisler:** Görev modunu değiştirmek (0..4) ve Görev 3'te aranacak rengi ayarlamak için kullanılır.

### 3. pontus_perception — Kamera ile Duba Bulma

**İşleyiş (Sadece Görev 2 ve 3'te):** Görüntünün sadece su hattı kısmı kırpılır, renk ve boyut/şekil filtreleriyle su yansımaları elenir.Bulunan dubanın derinlik haritasından medyan mesafesi ve ekrandaki yatay konumu hesaplanıp yayınlanır.Kamera görüntüsü HUD yazılarıyla .avi olarak kaydedilir; görevler bitince kayıt kapatılıp düğüm kapanır.

### 4. pontus_control — Tekneyi Süren Beyin

**Görev 1:**  YAML'dan okunan P1–P5 noktalarına Öklid mesafesi ile sırayla position komutu gönderir.

**Görev 2:** Çift katmanlı güvenlik ve üstel yumuşatmalı dinamik ağırlıklı ceza kontrolcüsü kullanır.Sarı engele yaklaştıkça hız 1.4 m/s taban hızından 0.7 m/s kaçış hızına orantılı düşürülür. 0.5 s duba görülmediğinde koridor çıkışı onaylanır.

**Görev 3:** Hedef yoksa yerinde dönüp arar; bulunca ortalayıp üzerine gider, yaklaşınca görevi bitirir.

**Watchdog:** MAVROS veya kamera/algılama verisi belli süre gelmezse tekneyi durdurup IDLE moduna alır.


## Kullanılan Teknolojiler ve Kurulumları 

![C++](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white)
![Python](https://img.shields.io/badge/Python-3-3776AB?logo=python&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-cv2-5C3EE8?logo=opencv&logoColor=white)
![NumPy](https://img.shields.io/badge/NumPy-Array-013243?logo=numpy&logoColor=white)

### ROS 2 Jazzy: 

Asenkron haberleşme , Sensor QoS, özel .msg/.srv kontratları ve YAML parametre yönetimi

[ROS 2 Jazzy](https://docs.ros.org/en/jazzy/index.html)

**1.Locale Ayarlarını Doğrulayın:**

UTF-8 desteği ROS 2 için zorunludur.Eğer sisteminiz UTF-8 kullanmıyorsa loglamalar ve string parsing işlemleri yapılamaz. Bunu garanti altına almak zorundayız.

```bash

sudo apt update && sudo apt install locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

```

**2.Ubuntu Universe Reposunu Aktif Edin:**

Gerekli paketlerin çekilebilmesi için şarttır.

```bash

sudo apt install software-properties-common
sudo add-apt-repository universe

```

**3.GPG Anahtarını ve ROS 2 Deposunu Ekleyin:**

Yanlış key ile kurulum yaparsanız güncellemeleri alamazsınız.Sisteminin paket yöneticisine ROS 2 paketlerinin güvenilir olduğunu bildirmelisiniz.

```bash 

sudo apt update && sudo apt install curl -y
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg

```

Depoyu 'sources.list.d' altına ekleyin:

``` bash
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

```

**4.Sistemi Güncelleyin ve ROS 2'yi Kurun:**

Desktop sürümü simülasyon ve görselleştirme araçlarını içerir.Ana paketleri kurmadan önce sistemin güncel olduğundan emin olun.

```bash
sudo apt update
sudo apt upgrade -y
sudo apt install ros-jazzy-desktop -y

```

**5.Geliştirici Araçlarını Kurun:**

Workspace derlemek için mecburidir.Sadece ROS 2'yi kurmak yetmez, kendi paketlerinizi derleyebilmeniz için colcon ve temel geliştirici araçlarına ihtiyacınız vardır.

```bash

sudo apt install ros-dev-tools -y

```

**6.Ortam Değişkenlerini Ayarlayın:**

Bunu yapmazsanız 'ros2 command not found' hatası alırsınız.Her yeni terminal açtığında ROS 2 komutlarının tanınması için setup dosyasını '~/.bashrc' içerisine eklemelisiniz.

```bash
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
source ~/.bashrc

```

**7.Kurulumu Doğrulayın:**

Terminale 'ros2' yazın.'command not found' hatası almadıysanız kurulum tamamlanmıştır.

### ArduPilot (ArduRover SITL)

Diferansiyel itişli  motor mikseri, EKF3 sensör füzyonu ve GUIDED modda konum/hız takibi

[Ardupilot](https://ardupilot.org/)


**1.ArduPilot Kaynak Kodunu Klonlayın:**

Bağımlılıkları tek seferde indirmelisiniz.ArduPilot repo'su, içinde MAVLink, ChibiOS gibi birçok alt modül barındırır. Sadece projeyi klonlamak yetmez, submodule'lerin de çekilmesi gerekir. Dökümantasyonda önerilen standart yapı şöyledir:

```bash

cd ~
git clone --recurse-submodules https://github.com/ArduPilot/ardupilot.git
cd ardupilot

```

**2.Kurulum Betiğini Çalıştırın:**

Sistem araçlarını ve kütüphaneleri yükler.ArduPilot geliştiricilerinin hazırladığı bu script, çapraz derleyicileri, MAVProxy gibi Python kütüphanelerini ve simülasyon için gereken Waf derleme araçlarını sisteme kurar.Dikkat!Bu adım uzun sürebilir işlemi durdurmayın.

```bash

Tools/environment_install/install-prereqs-ubuntu.sh -y

```

**3.Profili Yeniden Yükleyin:**

Ortam değişkenlerinin aktif olması için şarttır.Script, ~/.profile ve ~/.bashrc dosyalarına yeni PATH değişkenleri ekler. Bu komutların (örneğin sim_vehicle.py) terminalde doğrudan tanınması için terminali kapatıp açmak veya profili güncellemek gerekir.

```bash

~/.profile

```

**4.SITL Rover İlk Başlatma:**

Sanal EEPROM temizliği ve ilk derleme.Kurulumun başarılı olup olmadığını doğrulamak ve aracı derlemek için Rover klasörüne gidip başlatın. -w (wipe) parametresi sanal hafızayı temizler ve varsayılan  araç parametrelerini yükler. Bu parametreyi sadece ilk kurulumda veya parametreleri sıfırlamak istediğinde kullanmalısınız.İşlem tamamlandığında terminalde MAVProxy komut satırı arayüzü belirecektir. Konsolu kapatmak için Ctrl+C yapabilirsiniz.

```bash

cd ~/ardupilot/Rover
sim_vehicle.py -w

```

### MAVROS 

ROS 2 hız/konum komutlarını ve ARM/SetMode isteklerini MAVLink protokolüne çevirme

[MAVROS](https://github.com/mavlink/mavros)

**1.MAVROS ve Ek Paketleri Kurun:** 

ROS 2 ile ArduPilot (MAVLink) arasındaki haberleşme köprüsünü ve ek eklentileri kurar.

```bash

sudo apt update
sudo apt install ros-jazzy-mavros ros-jazzy-mavros-extras -y

```

**2.GeographicLib Veri Setlerini Yükleyin:**

GPS/ENU koordinat dönüşümleri için zorunludur. Bu adım atlanırsa MAVROS başlatılırken GeographicLib exception hatası vererek kapanır.

```bash

wget https://raw.githubusercontent.com/mavlink/mavros/ros2/mavros/scripts/install_geographiclib_datasets.sh
chmod +x install_geographiclib_datasets.sh
sudo ./install_geographiclib_datasets.sh
rm install_geographiclib_datasets.sh

```

**3.Bağlantı Testi:** 

ArduPilot SITL (udp:127.0.0.1:14551 çıkışıyla) çalışırken MAVROS'u başlatıp bağlantıyı doğrulayın.

```bash

ros2 launch mavros apm.launch fcu_url:=udp://:14551@

```

### Gazebo Harmonic 

Open Robotics tarafından geliştirilen açık kaynaklı bir 3B robotik simülatörü olan Gazebo'nun sekizinci sürümü.

[Gazebo](https://gazebosim.org/docs/latest/getstarted/)

**1.Gerekli Paketler ve OSRF Anahtarını Ekleyin:**

Sistem paket yöneticisine Gazebo'nun güvenilir olduğunu bildirmelisiniz.

```bash

sudo apt-get update
sudo apt-get install curl lsb-release gnupg -y
sudo curl https://packages.osrfoundation.org/gazebo.gpg --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg

```

**2.Resmi Gazebo Deposunu Sisteme Tanıtın:**

Ubuntu'nun default repolarında güncel sürüm bulunmayabilir.

```bash

echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null

```

**3.Gazebo Harmonic Kurulumu:**

Tüm fizik motoru, GUI ve pluginler bu paketin içindedir.

```bash

sudo apt-get update
sudo apt-get install gz-harmonic -y

```

**4.ROS 2 ve Gazebo Köprüsünü Kurun:**

Bu paket olmadan ROS komutları Gazebo'ya etki etmez.Gazebo'nun kendi mesajlaşma altyapısı ile ROS 2'nin DDS altyapısını birbirine bağlayan aracı pakettir.

```bash

sudo apt-get install ros-jazzy-ros-gz -y

```

**5.Kurulumu Doğrulayın:**

Kurulum bittikten sonra terminale 'gz sim' yazarak boş bir simülasyon dünyasının açılıp açılmadığını kontrol edin.

### VRX Simulation 

Deniz ortamlarında insansız yüzey araçlarının simülasyonu

[VRX Sim](https://github.com/osrf/vrx)

**1.Çalışma Alanı Oluşturun ve Depoyu Klonlayın:**

Jazzy sürümüne ait dalı hedefleyerek workspace oluşturun.Adlandırma standartlarına (küçük harf) uyarak bir ROS 2 çalışma alanı dizini yaratıp kaynak kodu çekin.

```bash

mkdir -p ~/vrx_ws/src
cd ~/vrx_ws/src
git clone -b jazzy https://github.com/osrf/vrx.git

```

**2.Bağımlılıkları Çözümleyin:**

Sistemdeki eksik ROS 2 kütüphanelerini otomatik indirir.Derleme işlemine geçmeden önce VRX'in ihtiyaç duyduğu diğer ROS 2 paketlerinin sistemde olduğundan emin olun. Eksik bir paketle derlemeye başlamak sürecin yarısında CMake Error fırlatmasına neden olur.

```bash

sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src -r -y

```

**3.RAM Korumalı Derleme:**

İşletim sisteminin kilitlenmesini engelleyecek izolasyon adımı.Burası kritik nokta. MAKEFLAGS="-j2" ile C++ derleyicisine aynı anda maksimum 2 iş parçacığı kullanma yetkisi verin. --executor sequential argümanı ise colcon'un paketleri paralel değil, sırayla  derlemesini zorunlu kılar.

```bash

cd ~/vrx_ws
export MAKEFLAGS="-j2"
colcon build --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release

```

**4.Çalışma Alanını Sisteme Tanıtın:**

Derlenen paketlerin bash üzerinde çalıştırılabilmesi için şarttır.Derleme bittikten sonra VRX komutlarının terminal tarafından algılanması için workspace'in setup.bash dosyasını sistemin ana profiline işlemelisiniz.

```bash

echo "source ~/vrx_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc

```
Kurulum tamamlandığında

```bash

ros2 launch vrx_gz competition.launch.py 

```

komutunu çalıştırarak VRX simülasyon dünyasının  Gazebo Harmonic üzerinde açılıp açılmadığını test edebilirsiniz. İlk açılışta modellerin internetten indirilmesi birkaç dakika sürecektir.

**NOT:Gemi gelmezse eğer şu adımları uygulayın.**

1.Tüm Çalışma Alanını Sıralı Derleyin:Bağımlı tüm açıklama paketlerini derleyerek dosyaları install klasörüne aktarın.

```bash

cd ~/vrx_ws
colcon build --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release

```


2.Model Yollarını Sisteme Tanıtın :Gazebo Harmonic için URI çözümleme  adreslerini belirleyin.Setup.bash dosyasının ötesinde, Gazebo'nun model:// komutunu gördüğünde nereye bakacağını ortam değişkeni olarak açıkça belirtilir.

```bash

echo "export GZ_SIM_RESOURCE_PATH=\$GZ_SIM_RESOURCE_PATH:~/vrx_ws/install/wamv_description/share:~/vrx_ws/install/wamv_gazebo/share:~/vrx_ws/install/vrx_gazebo/share" >> ~/.bashrc
source ~/.bashrc
source ~/vrx_ws/install/setup.bash

```

3.Sistemi Temizleyin ve Simülasyonu Başlatın:Arkada asılı kalan hatalı işlemleri temizleyip temiz başlatın.

```bash

killall -9 ruby gz ros2
ros2 launch vrx_gz competition.launch.py

``` 

### QGroundControl

[QGC](https://qgroundcontrol.com/)

**1.ModemManager'ı Silin ve Kullanıcı Yetkilerini Ayarlayın:**

Seri port kilitlenmelerini engellemek için zorunludur.Ağ yöneticisinin seri portlara el koymasını engelliyor ve kendi kullanıcımıza USB üzerinden okuma/yazma yetkisi veriyoruz.

```bash

sudo apt-get remove modemmanager -y
sudo usermod -a -G dialout $USER

```

**2.FUSE Kütüphanesini Kurun:**

Ubuntu 24.04 üzerinde AppImage çalıştırabilmek için kütüphane desteği.AppImage paketlerinin sanal bir dosya sistemi olarak RAM'e açılmasını sağlayan kütüphaneleri indiriyoruz.

```bash

sudo apt-get update
sudo apt-get install fuse libfuse2 -y

```

**3.AppImage Dosyasını İndirin:**

Eski isimlendirme yerine, x86_64 mimarisine özel olarak derlenmiş güncel sürüm dosyasını indiriyoruz.

```bash

cd ~
wget https://github.com/mavlink/qgroundcontrol/releases/latest/download/QGroundControl-x86_64.AppImage

```

**4.Çalıştırma İzni Verin:**

İndirdiğimiz yeni isimli dosyaya yetki tanımlıyoruz.

```bash

chmod +x ./QGroundControl-x86_64.AppImage

```

**5.QGroundControl'ü Başlatın:**

Uygulamayı terminal üzerinden çalıştırarak arayüzün geldiğini doğrulayın.

```bash

./QGroundControl-x86_64.AppImage

```

## Derleme Adımları

```bash 

cd ~/vrx_ws
MAKEFLAGS="-j2" colcon build --executor sequential --symlink-install --packages-select pontus_control --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/setup.bash

```
## Çalıştırma Adımları 

### Terminal 1 : 

Simülasyonu Başlatın 

```bash 

cd vrx_ws
ros2 launch pontus_simulation simulation.launch.py

``` 

### Terminal 2 : 

Ardupilot SITL Başlatın 

```bash

$HOME/ardupilot/Tools/autotest/sim_vehicle.py \
  -v Rover \
  -f rover-skid \
  --model JSON \
  -w \
  --no-rebuild \
  --custom-location=-33.724223,150.679736,0,0 \
  --add-param-file="$HOME/vrx_ws/src/pontus/pontus_simulation/config/pontus_sitl.parm" \
  --out=udp:127.0.0.1:14550 \
  --out=udp:127.0.0.1:14551 \
  --mavproxy-args="--daemon" > "$LOG_DIR/sitl_$STAMP.log" 2>&1 &

```

### Terminal 3 : 

MAVROS'u Başlatın

```bash

ros2 launch mavros apm.launch fcu_url:=udp://:14551@

```

### Terminal 4 : 

Algılama Düğümünü Başlatın 

```bash

ros2 run pontus_perception perception_node --ros-args \
  --params-file "$HOME/vrx_ws/src/pontus/pontus_perception/config/perception_params.yaml"

```
### Terminal 5 : 

Kontrol Düğümünü Başlatın 

```bash 

ros2 run pontus_control control_node --ros-args \
  --params-file "$HOME/vrx_ws/src/pontus/pontus_control/config/control_params.yaml" \
  -p log_dir:="$HOME/vrx_ws/src/pontus/logs"

```

### Terminal 6 : 

Operasyonu Tetikleyin 

```bash 

ros2 service call /pontus/control/set_mode pontus_interfaces/srv/SetMode "{mode: 1}"

```

### Script Olarak Başlatma :

Tüm operasyonu tek bir script ile başlatabilirsiniz

```bash

~/vrx_ws/src/pontus/scripts/start_pontus.sh

```
## Teknik Borçlar ve Gerçek Saha Operasyonları 

**1.YKİ Üzerinden Dinamik Waypoint Tanımlama:** Mevcut simülasyon yapısında Görev 1 ara noktaları YAML dosyasından okunmaktadır. Gerçek yarışma ve saha operasyonlarında bu koordinatlar QGroundControl veya Mission Planner (YKİ) üzerinden canlı olarak araca yüklenmektedir.

**2.İHA Destekli Hedef Renk Aktarımı:** Görev 3 hedef rengi simülasyonda YAML veya ROS 2 servisi üzerinden verilmektedir. Gerçek operasyon senaryosunda renk bilgisi, gemiden uzak bölgede keşif yapan ayrı bir İHA tarafından tespit edilip haberleşme linki üzerinden gemiye aktarılmaktadır.

**3.HSV Segmentasyonunun Işık Hassasiyeti:** Klasik HSV ve geometrik filtreleme simülasyonda yüksek performans sunar; ancak gerçek deniz ortamında güneş parlaması ve değişen ışık koşullarında derin öğrenme tabanlı bir tespit modeline geçiş planlanmalıdır.


## Ekip Arkadaşlarım 

* **Miraç Çelik** — [@mcelik23](https://github.com/mcelik23)
* **Erkan Sert** — [@erkansrt](https://github.com/erkansrt)
* **Muhammet Ali Civelek** — [@muhammetalicivelek](https://github.com/muhammetalicivelek)
* **Rümeysa Bodur** — [@rumeysabdr](https://https://github.com/rumeysabdr)
* **Yaren Topçu** — [@yarentopcu](https://github.com/yarentopcu)
