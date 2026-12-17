演示用双击脚本
================
这些 .bat 都假设自己位于 <工程根>\demo\ 下（脚本里 cd 到上一级）。
右键"编辑"可以直接改端口（现在是 COM3）。

01_查状态.bat     发送 ? 并打印状态行
02/03/04_设定*.bat 发送 S=40/50/60.0 并打印回复
05/06/07_阶跃*.bat 启动 2 s + 60 s 的阶跃实测；终端每秒打印一行遥测，
                   结束后给出超调/稳态/调节时间并打印 CSV 路径
                   各自的 CSV：results\board_step_40.csv / _50.csv / _60.csv

遥测行（每 10 帧≈1 s 一行，格式同 scripts\capture.bat）：
  帧 120  T= 50.04℃  Tset=50.0  TEXT=24.83  RH=45.0%  duty=230  SE=40.0  Hduty= 456  gear=2  f=75.0MHz  P=380mW  state=0
  T=结温  Tset=结温设定  TEXT=AM2302 环境  RH=湿度  duty=风扇占空比
  SE=环境设定  Hduty=加热占空比  gear=档位  f=系统频率  P=遥测功率字段  state=告警态

只写 CSV 不打印遥测：在命令行加 -NoPrint，例如
  scripts\board_step.bat -Port COM3 -StepTo 50.0 -PreSeconds 2 -PostSeconds 60 -NoPrint
