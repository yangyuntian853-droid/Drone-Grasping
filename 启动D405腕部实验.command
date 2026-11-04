#!/bin/zsh
cd "${0:A:h}"
if [[ ! -x .venv/bin/python ]]; then
  print "请先按 README.md 创建 .venv 并安装依赖。"
  read "?按回车退出"
  exit 1
fi
exec .venv/bin/python -m capture_sim serve --camera-profile d405_wrist --controller window --port 8766 --open-browser
