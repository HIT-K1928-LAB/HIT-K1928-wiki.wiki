查看是否开启了wifi省电：
```bash
iw dev wlan0 get power_save
```

关闭wifi省电：
``` bash
cd /etc/NetworkManager/conf.d/
ls -la
# 这时应该看到wifi-powersave之类的文件
sudo vi ./default-wifi-powersave-on.conf
# 改为wifi.powersave = 2即可

# 改完要重启NetworkManager
sudo systemctl restart NetworkManager
```

|wifi.powersave值|含义|延迟|稳定性|是否推荐| 
|:---:|:---:|:---:|:---:|:---:|
|0|用默认（通常 = 3）|波动大|差|❌| 
|1|不修改当前状态|不确定|差|❌|
|2|完全关闭省电|15–25ms 稳|极好|✅|
|3|开启省电（默认）|18–400ms 跳变|差|❌|


|改前|改后|
|---|---|
|![ping_wifi_powersave_on](https://github.com/MikeBrownse/FAST-LIVO2-HandHold/blob/main/readme_img/ping_wifi_powersave_on.png)|![ping_wifi_powersave_off](https://github.com/MikeBrownse/FAST-LIVO2-HandHold/blob/main/readme_img/ping_wifi_powersave_off.png)|
可见，延迟大幅降低。