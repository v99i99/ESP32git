# SmartKey ESP-IDF 固件

这是配合当前微信小程序的 ESP32 BLE 固件骨架，入口项目在 `ESP32git`。

## BLE 协议

小程序写入可写特征值：

```text
凭证|指令
```

凭证可以是管理员密码，也可以是小程序生成的短临时授权码，例如：

```text
T1V2ABC3D4EF
```

管理员密码通过后可执行所有车辆指令，也可发送管理指令：

```text
管理员密码|TIME_SYNC:1760000000000
管理员密码|DEBUG_AP_ON
管理员密码|DEBUG_AP_OFF
管理员密码|RESET_ACTIONS
```

`RESET_ACTIONS` 只恢复 GPIO 动作配置，不会重置管理员密码。

## 离线时间方案

ESP32 不联网时没有可信当前时间，所以不能自己判断临时授权码是否过期。

当前方案是：管理员连接成功后，小程序自动发送 `TIME_SYNC:<epoch_ms>`，ESP32 用手机时间作为基准，再用 `esp_timer_get_time()` 在本机递增时间。这样 ESP32 不需要联网，也能校验临时授权码的过期时间。

如果 ESP32 重启过，并且还没有管理员连接同步过时间，临时授权码会被拒绝。这是刻意设计的，不让设备在无时间基准时放行临时码。

## 默认 GPIO 动作

- GPIO16：车钥匙供电，执行动作前拉高，默认保持开启。
- GPIO17：`UNLOCK`，高电平 650ms。
- GPIO17：`WINDOW_OPEN` / `WIDOW_OPEN`，高电平 8000ms。
- GPIO26：`WINDOW_CLOSE`，高电平 8000ms。
- GPIO25：`TRUNK_OPEN`，高电平 650ms，重复 2 次，间隔 700ms。
- GPIO26：`LOCK`，高电平 650ms。
- GPIO26：`FIND_CAR`，高电平 350ms，重复 2 次。
- GPIO17：`ENGINE_START`，高电平 1200ms。
- GPIO26：`HORN`，高电平 250ms。
- GPIO17：`TEST`，高电平 300ms。

## Debug AP

管理员发送 `DEBUG_AP_ON` 后，ESP32 打开 Wi-Fi AP：

- SSID: `SmartKey-Config`
- Password: `12345678`
- 地址: `http://192.168.4.1/`

页面可配置管理员密码、每个指令对应的 GPIO、脉冲时长、重复次数和间隔。

## 构建

```bash
cd ESP32git
idf.py set-target esp32
idf.py menuconfig
idf.py build
idf.py flash monitor
```

第一次用于真实车辆前，建议在 `idf.py menuconfig` 里修改默认管理员密码，或者刷机后通过管理员 `DEBUG_AP_ON` 打开配置页修改。
