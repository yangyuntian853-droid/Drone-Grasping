#!/bin/zsh
cd "${0:A:h}"
if [[ ! -x .venv/bin/python ]]; then
  print "请先按 README.md 创建 .venv 并安装依赖。"
  read "?按回车退出"
  exit 1
fi

# Reload this project's server when launched again after a code update.
project_dir="$PWD"
for server_pid in $(/usr/sbin/lsof -nP -t -iTCP:8766 -sTCP:LISTEN 2>/dev/null); do
  server_command=$(/bin/ps -p "$server_pid" -o command=)
  server_dir=$(/usr/sbin/lsof -a -p "$server_pid" -d cwd -Fn 2>/dev/null | /usr/bin/sed -n 's/^n//p')
  if [[ "$server_dir" != "$project_dir" || "$server_command" != *"-m capture_sim serve"* ]]; then
    print "8766 端口被其他程序占用，请关闭该程序后重新启动。"
    read "?按回车退出"
    exit 1
  fi
  print "正在关闭本项目的旧服务，加载最新三维页面……"
  /bin/kill -INT "$server_pid" || exit 1
done

for attempt in {1..50}; do
  if ! /usr/sbin/lsof -nP -t -iTCP:8766 -sTCP:LISTEN >/dev/null 2>&1; then
    break
  fi
  /bin/sleep 0.1
done
if /usr/sbin/lsof -nP -t -iTCP:8766 -sTCP:LISTEN >/dev/null 2>&1; then
  print "旧服务仍在退出，请稍后重新双击启动。"
  read "?按回车退出"
  exit 1
fi
print "启动三维腕部实验：http://127.0.0.1:8766/"
exec .venv/bin/python -m capture_sim serve --workspace spatial --camera-profile d405_wrist --controller compensated --port 8766 --open-browser
