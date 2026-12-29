# 可视化：ros2 run rqt_image_view rqt_image_view

# 自启动：
```
tools/vision_mode.sh disable
```
它会关闭开机自启，同时停止当前正在跑的服务。运行完后用 tools/vision_mode.sh status 确认，看到 开机自启: disabled、inactive 就对了。
以后想恢复开机自启，运行 
```
tools/vision_mode.sh enable
```
# 硬件排查：
先插拔相机、换线、换主板上的 USB3 口，等 lsusb | grep 2bdf 能看到相机了再启动。

# 视觉控制云台
python3 tools/serial_link_check.py -p /dev/ttyUSB0 --aim-test 5 -t 10
这条命令会以当前 yaw 为基准，让云台向一侧转 5°，持续发送 10 秒。运行前把遥控器拨到自瞄档位（S3=1）。
如果还想同时测 pitch，在后面加上 --aim-pitch 3。