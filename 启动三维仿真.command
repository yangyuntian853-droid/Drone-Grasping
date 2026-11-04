#!/bin/zsh
cd "${0:A:h}"
if [[ ! -x .venv/bin/mjpython ]]; then
  print "请先按 README.md 安装 MuJoCo。"
  read "?按回车退出"
  exit 1
fi
.venv/bin/mjpython -m capture_sim viewer --duration 30 --output outputs/viewer
