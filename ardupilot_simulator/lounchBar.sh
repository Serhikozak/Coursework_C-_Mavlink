#!/bin/bash

BUSID=$(/mnt/c/Windows/System32/cmd.exe /c "usbipd list" | grep -E "CP210|USB Serial" | awk '{print $1}' | head -n 1)
WT="/mnt/c/Users/Docker/AppData/Local/Microsoft/WindowsApps/wt.exe"

cd /mnt/c
/mnt/c/Windows/System32/cmd.exe /c "usbipd attach --wsl --busid $BUSID"
sleep 1
# 1. Створюємо нове вікно (з іменем "mavlink") і першу вкладку Docker_containers
"$WT" -w mavlink new-tab --title "Docker_containers" wsl.exe -d Ubuntu-24.04 --cd /home/docker/MavLink_Autopilot/ardupilot_simulator bash -ic "export TAB_TITLE=Docker_containers && docker-compose up -d && exec bash"
sleep 1
# 2. Додаємо другу вкладку ContainerLOGS у те саме вікно "mavlink"
"$WT" -w mavlink new-tab --title "ContainerLOGS" wsl.exe -d Ubuntu-24.04 --cd /home/docker/MavLink_Autopilot/ardupilot_simulator bash -ic "export TAB_TITLE=ContainerLOGS &&  dclogs && exec bash"
sleep 3
# 3. Додаємо третю вкладку SOCAT у те саме вікно "mavlink"
"$WT" -w mavlink new-tab --title "SOCAT" wsl.exe -d Ubuntu-24.04 --cd /home/docker/MavLink_Autopilot bash -ic "export TAB_TITLE=SOCAT &&  sudo socat TCP:127.0.0.1:5763 /dev/ttyUSB0,b115200,raw,echo=0 && exec bash"
sleep 2
/mnt/c/Windows/System32/cmd.exe /c start "" /d "C:\Program Files\QGroundControl\bin" "QGroundControl.exe"
#/mnt/c/Windows/System32/cmd.exe /c start "" cmd.exe /k "C:/PROGRA~1/WSL/wsl.exe -d Ubuntu-24.04 --cd /home/docker/MavLink_Autopilot/ardupilot_simulator bash -ic 'python3 BridgeGaz.py; exec bash'"
#sleep 1
#/mnt/c/Windows/System32/cmd.exe /c start "" cmd.exe /k "C:/PROGRA~1/WSL/wsl.exe -d Ubuntu-24.04 --cd /home/docker/MavLink_Autopilot bash -ic 'gz sim -s -v4 -r iris_runway.sdf; exec bash'"
#sleep 1
#/mnt/c/Windows/System32/cmd.exe /c start "" cmd.exe /k "C:/PROGRA~1/WSL/wsl.exe -d Ubuntu-24.04 --cd /home/docker/MavLink_Autopilot bash -ic 'gz topic -t "/world/iris_runway/model/iris_with_gimbal/model/gimbal/link/pitch_link/sensor/camera/image/enable_streaming" -m gz.msgs.Boolean -p "data: 1";exec bash'"



