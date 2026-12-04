#!/bin/bash
# Keil 三工程编译（R7-D 的验证基线）。
#
# Keil 在本机是 D:\Tools\keil5（不是 C:\Keil），MDK-ARM Lite 未授权，
# 链接器对镜像大小有 32768 字节的硬上限 ⇒ 三个工程都会在链接阶段
# 报 L6050U，但**编译阶段是有效的**（0 error 才算数）。
# 日志写成 _build_<TAG>.log，正好被 .gitignore 的 `_build*.log` 命中。
#
# 用法：bash build_all.sh
ROOT="D:/Work/UWB_project/UWB_V0.0.1"
UV4="D:/Tools/keil5/UV4/UV4.exe"
cd "$ROOT" || exit 1
for p in gateway:GW anchor:AN tag:TG; do
  name="${p%%:*}"; tag="${p##*:}"
  case "$name" in
    gateway) prj="$ROOT/uwb_gateway/DWS3000_Gateway.uvprojx" ;;
    anchor)  prj="$ROOT/uwb_anchor/DWS3000_Anchor.uvprojx" ;;
    tag)     prj="$ROOT/uwb_tag/DWS3000_Tag.uvprojx" ;;
  esac
  log="$ROOT/_build_${tag}.log"
  rm -f "$log"
  echo "=== BUILD $name ==="
  "$UV4" -b "$prj" -o "$log"
  echo "exit=$?"
  [ -f "$log" ] && cat "$log" || echo "(no log produced)"
  echo "=== END $name ==="
done
echo "ALL_BUILDS_DONE"
