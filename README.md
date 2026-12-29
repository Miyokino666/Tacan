# Tacan
塔康项目以及RF射频

## 实时测角联调

发送电脑双击 [tx_lab/Start.cmd](tx_lab/Start.cmd)，或解压 [实时工具包](tx_lab.zip)。请先读[屏蔽台架连接与操作说明](tx_lab/README.md)。可在线修改目标，到点保持，直接推送 IIO，不依赖下方旧录制文件。

## LibreSDR 交接

下载并解压 [Tacan 联调交接包](output/cloud_handoff/Tacan_联调交接包.zip)。包内包含 3 秒播放文件 `tx_iq_3s.bin`、6 秒基带 `baseband.f32` 和 MATLAB 对比脚本。解压时保留目录结构，在解压目录中打开 MATLAB。

右板实测 IQ 录制完成后，按 [交接说明](output/cloud_handoff/Tacan_交接.txt) 放到对应目录。
