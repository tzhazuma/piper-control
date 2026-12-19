#!/bin/bash
# Copy this optional shortcut to the Mac. It only starts simulation mode.
set -eu
target="${1:-}"
if [ -z "$target" ]; then
  read -r -p "5090 的 SSH 目标（例如 fourdvlab@主机地址）: " target
fi
if [[ ! "$target" =~ ^[a-zA-Z0-9_][a-zA-Z0-9_.@-]*$ ]]; then
  echo "请输入 SSH 主机别名或 用户名@主机地址" >&2
  exit 2
fi
echo "请在浏览器打开下方终端输出的完整链接。按 Ctrl+C 停止预览。"
exec ssh -t -o ExitOnForwardFailure=yes -L 127.0.0.1:8080:127.0.0.1:8080 "$target" \
  'cd /home/fourdvlab/projects/piper_control && exec ./run.sh --mode sim --arm both --cameras'
