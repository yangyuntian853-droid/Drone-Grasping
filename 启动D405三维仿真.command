#!/bin/zsh
cd "${0:A:h}"
if [[ ! -x .venv/bin/mjpython ]]; then
  print "请先按 README.md 创建 .venv 并安装依赖。"
  read "?按回车退出"
  exit 1
fi
exec .venv/bin/mjpython -m capture_sim viewer --workspace spatial --camera-profile d405_wrist --controller compensated --duration 30 --output outputs/d405-viewer
